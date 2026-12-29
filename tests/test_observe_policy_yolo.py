import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from tools import observe_policy_yolo as yolo


class ObserverTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)/'session'
        self.near = self.root/'gripper-02/capture-0001'
        self.near.mkdir(parents=True)
        identity = dict(deviceUniqueId='camera', viewConfigurationId='view')
        self.plan = dict(external=dict(**identity, configurationSha256='configuration'),
                         gripperBootId='boot', maxAge=.69, maxSkew=.69)
        (self.root/'plan.json').write_text(json.dumps(self.plan))
        self.f = dict(frameId='session:0', frameIndex=0, pixelSha256='pixels', sourceEarliest=1.,
                      sourceLatest=1.05, stdoutReadAt=1.1)
        self.reader = Mock(identity=dict(**identity, sessionId='session'),
                           files=[self.f], config='configuration')
        record = dict(frame=dict(frameId='boot:10'), hostClockId='session', sourceEarliest=1.,
                      sourceLatest=1.06, persistedAt=1.12)
        (self.near/'source-binding.json').write_text(json.dumps(dict(record=record)))
        self.vote = dict(frameId='session:0', nearFrameId='boot:10', action='hold', reason='mismatch', previousPair=None,
                         features=dict(sideBox=[20, 10, 50, 30]), decidedAt=1.15,
                         extClock=dict(sourceEarliest=1., sourceLatest=1.05, availableAt=1.1),
                         nearClock=dict(sourceEarliest=1., sourceLatest=1.06, availableAt=1.12))
        self.log = self.root/'decisions.jsonl'
        self.pred = dict(frameId='session:0', index=0, mode='follow', controlEligible=False,
                         sourceEarliest=1., stdoutReadAt=1.1, status='processed',
                         boxes=[dict(label='pink_pillar', x=2, y=4, w=6, h=8)], readToDetectionMs=51.)

    def compare(self, count=1):
        raw = (json.dumps(self.vote)+'\n').encode()*count
        self.log.write_bytes(raw)
        result = yolo.compare(self.root, self.reader, json.dumps(self.pred).encode(), self.pred['mode'])
        self.assertEqual(self.log.read_bytes(), raw)
        self.assertFalse(result['controlEligible'])
        return result['pairs'][0]

    def test_late_result_is_not_a_decision_and_replay_has_no_live_clock(self):
        self.vote['yoloAdvice'] = dict(status='excluded', reason='not_available')
        pair = self.compare()
        self.assertEqual(pair['yoloAdvice'], self.vote['yoloAdvice'])
        self.assertEqual(pair['recordedAction'], 'hold')
        self.assertEqual(pair['policySideBox'], [20, 10, 50, 30])
        self.assertEqual(pair['externalBoxes'], [dict(label='pink_pillar', x=423, y=96, w=9, h=12)])
        self.assertTrue(pair['pairFreshAtDecision'])
        self.assertFalse(pair['completedByDecision'])
        self.assertFalse(pair['controlEligible'])
        self.pred['readToDetectionMs'] = 30.
        self.assertTrue(self.compare()['completedByDecision'])
        self.pred['mode'] = 'replay'
        self.assertNotIn('completedByDecision', self.compare())
        self.assertNotIn('yoloAdvice', self.compare())

    def test_expired_pair_and_skipped_frames_stay_visible_without_fallback(self):
        self.vote.update(decidedAt=1.7, features=None)
        del self.pred['boxes']
        for status in ('staleBefore', 'staleAfter', 'superseded'):
            self.pred.update(status=status)
            pair = self.compare()
            self.assertEqual(pair['status'], status)
            self.assertFalse(pair['pairFreshAtDecision'])
            self.assertNotIn('externalBoxes', pair)
        self.pred['boxes'] = []
        with self.assertRaises(ValueError):
            self.compare()

    def test_reject_mixed_sessions_changed_clocks_and_duplicate_frames(self):
        for target, key, value in ((self.reader.identity, 'sessionId', 'other'),
                                   (self.vote['extClock'], 'availableAt', 1.11),
                                   (self.vote['nearClock'], 'availableAt', 1.11),
                                   (self.pred, 'controlEligible', True),
                                   (self.pred, 'frameId', 'session:1'),
                                   (self.vote, 'nearFrameId', 'boot:11')):
            with self.subTest(key=key), patch.dict(target, {key: value}), self.assertRaises(ValueError):
                self.compare()
        for n in (0, 2):
            with self.assertRaises(ValueError):
                self.compare(n)
        self.reader.config = 'other'
        with self.assertRaises(ValueError):
            self.compare()

    def test_missing_middle_vote_is_distinct_from_skipped_external_frame(self):
        folder = self.near.parent/'capture-0002'
        folder.mkdir()
        source = json.loads((self.near/'source-binding.json').read_bytes())
        source['record']['frame']['frameId'] = 'boot:11'
        (folder/'source-binding.json').write_text(json.dumps(source))
        rows = [self.pred]
        for i in (1, 2):
            self.reader.files.append(dict(self.f, frameId=f'session:{i}', frameIndex=i))
            rows.append(dict(self.pred, frameId=f'session:{i}', index=i))
        predictions = b'\n'.join(json.dumps(r).encode() for r in rows)
        link = self.vote.copy()
        last = dict(self.vote, nearFrameId='boot:11', frameId='session:2', previousPair=link)
        for missing in (False, True):
            if missing:
                link['frameId'] = 'session:1'
            self.log.write_text(json.dumps(self.vote)+'\n'+json.dumps(last)+'\n')
            if missing:
                with self.assertRaisesRegex(ValueError, 'broken decision history'):
                    yolo.compare(self.root, self.reader, predictions, 'follow')
            else:
                self.assertEqual(len(yolo.compare(self.root, self.reader, predictions, 'follow')['pairs']), 2)

    def test_prepare_failure_and_hung_worker_do_not_report_success(self):
        ctx = Mock()
        job = ctx.Process.return_value
        ready, finished = Mock(), Mock()
        ready.wait.return_value = False
        job.is_alive.return_value = False
        with self.assertRaisesRegex(RuntimeError, 'preparation'):
            with yolo.observer(ctx, self.root, 'config', ready=ready, finished=finished):
                self.fail()
        ready.wait.return_value = True
        job.is_alive.return_value = True
        job.exitcode = None
        with yolo.observer(ctx, self.root, 'config', ready=ready, finished=finished) as finish:
            self.assertFalse(finish())
        finished.set.assert_called_once()
        ctx.Event.assert_not_called()
        job.terminate.assert_called_once()
        job.kill.assert_called_once()

    def test_follow_waits_for_capture_success_before_publishing_comparison(self):
        config = self.root/'config.json'
        config.write_text(json.dumps(dict(model='model', verifierTraining='train',
                                          gripperTemplates=['a'], engine='ort-cpu')))
        self.log.write_text(json.dumps(self.vote)+'\n')
        ingress = self.root/'external-stream/host-ingress'
        ingress.mkdir(parents=True)
        (ingress/'0000.json').touch()
        ready, finished = Mock(), Mock()
        output = self.root/'yolo-observer'
        detector = Mock()
        detector.verifier.info = dict(positive=480)

        def prepare(args, directory):
            directory.mkdir()
            return detector, 'digest'

        def consume(reader, model, log, *, follow):
            self.assertIs(reader, self.reader)
            self.assertTrue(follow)
            ready.set.assert_called_once()
            print(json.dumps(self.pred), file=log)
            return dict(mode='follow')

        with patch.object(yolo, 'Recorder', return_value=self.reader), \
                patch.object(yolo, 'consume', side_effect=consume), patch.object(yolo.stream, 'cv2'), \
                patch.object(yolo.stream, 'prepare', side_effect=prepare), patch.object(yolo.stream, 'complete') as done:
            with self.assertRaises(ValueError):
                yolo.run(self.root, config, output)
            finished.wait.return_value = False
            with self.assertRaisesRegex(ValueError, 'not confirmed'):
                yolo.run(self.root, config, output, ready=ready, finished=finished)
            self.assertFalse((output/'comparison.json').exists())
            done.assert_not_called()
            output.rename(self.root/'failed')
            finished.wait.return_value = True
            ready.reset_mock()
            yolo.run(self.root, config, output, ready=ready, finished=finished)
            result = (output/'comparison.json').read_bytes()
            self.assertEqual(done.call_args.args[-1]['comparisonSha256'], yolo.data.sha(result))
            self.assertFalse(json.loads(result)['pairs'][0]['controlEligible'])
