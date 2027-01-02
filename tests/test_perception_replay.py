"""공개할 수 있는 모의 영상과 원장으로 오프라인 분석의 경계를 검사한다."""
import json
from pathlib import Path
import tempfile
import unittest
from contextlib import nullcontext
from unittest.mock import patch

import numpy as np
from PIL import Image

from learning.perception_geometry import near_geometry, score
from learning.perception_replay import (_labels, bind_action, candidates, comparison, endpoint_comparison,
                                        endpoints, images, interval)
from learning.table_grip import CLOSE
from tests.test_table_grip import opened, plan, policy
from tools.replay_table_perception import labels_from, metrics, overlay, run


def sample():
    im = Image.new('RGB', (320, 240), 'white')
    for x in (60, 225):
        im.paste('black', (x, 20, x+20, 120))
    im.paste((255, 0, 96), (135, 90, 185, 153))
    return im


def vote(i):
    clock = dict(sourceEarliest=i, sourceLatest=i+.02, availableAt=i+.03)
    return dict(frameId=f's:{i}', nearFrameId=f'boot:{i}', decidedAt=i+.05, extClock=clock,
                nearClock=clock, candidateVerifiedOffAt=.1, action=CLOSE, reason='table_close_trial',
                eligibleActions=[CLOSE])


def snapshot(at):
    state = dict(schemaVersion='collection.v1', state='IDLE', motorEnabled=False,
                 motors={f'M{i}': dict(enabled=False, speed=0) for i in range(1, 6)},
                 outputProof=dict(schemaVersion='driver_cursor.v1', bootId='b', stable=True,
                                  sequenceBefore=0, sequenceAfter=0),
                 shoulderAngle=dict(available=True, sensorConnected=True, sensorFresh=True,
                                    sensorReady=True, angleDeg=214.))
    return dict(at=at, state=state, cursor=0, boot='b',
                ring=dict(bootId='b', dropped=0, entries=[], evidence='driver_write'))


class GeometryTests(unittest.TestCase):
    def test_future_binding_or_jpeg_is_rejected_before_pixel_read(self):
        selected = dict(vote(1), nearFrameId='boot:8')
        external = dict(frameId='s:1', metadataFile='frame-0001.json', imageFile='frame-0001.bgra.lzbitmap',
                        sourceEarliest=1., sourceLatest=1.02, stdoutReadAt=1.03)
        plan = dict(gripperBootId='boot', scene={})
        jpeg = dict(sessionId='s', hostClockId='s', requestStartedAt=8., receivedAt=8.02, persistedAt=8.03)
        for when, reason in [(8, 'clock_mismatch'), (1, 'jpeg_binding_changed')]:
            record = dict(hostClockId='s', frame=dict(frameId='boot:8'), context={},
                          sourceEarliest=when, sourceLatest=when+.02, persistedAt=when+.03)
            binding = dict(record=record, metadataSha256='meta', imageSha256='raw')
            with self.subTest(when=when), patch('learning.perception_replay.read', return_value=external), \
                    patch('learning.perception_replay.verified', return_value=json.dumps(jpeg).encode()) as read, \
                    patch('learning.perception_replay._validate_frame') as decode:
                with self.assertRaisesRegex(ValueError, reason):
                    images(Path('s'), plan, {'boot:8': (Path('near'), binding)}, selected)
                decode.assert_not_called()
                self.assertFalse(any(call.args[1] == 'raw' for call in read.call_args_list))

    def test_components_and_visible_mask(self):
        im = sample()
        g, mask = near_geometry(im)
        self.assertEqual(g['left'], [69.5, 115.5])
        self.assertEqual(g['inner'], [79, 225])
        self.assertEqual((g['gap'], g['innerGap']), (165, 146))
        np.testing.assert_allclose(g['axisDeg'], [0, 0], atol=1e-6)
        label = dict(visibility='visible', left=g['left'], right=None, inner=[79, 224],
                     polygon=[[135, 90], [184, 90], [184, 152], [135, 152]])
        errors = score(g, mask, label, 'near')['metrics']
        self.assertEqual(errors, dict(leftPx=0., innerMaxPx=1, nearMaskIoU=1))
        im.paste('white', (135, 101, 185, 108))
        g, mask = near_geometry(im)
        self.assertEqual((g['fragments'], g['objectPixels']), (2, 2800))
        self.assertFalse(mask[101:108].any())
        self.assertLess(score(g, mask, label, 'near')['metrics']['nearMaskIoU'], 1)
        self.assertEqual(score(g, mask, dict(label, visibility='unknown'), 'near')['metrics'], {})
        for change in (dict(left=[320, 0]), dict(inner=[70, 69]), dict(polygon=[[0, 0]])):
            with self.assertRaises(ValueError):
                score(g, mask, dict(label, **change), 'near')

    def test_missing_is_counted_and_overlay_does_not_modify_original(self):
        label = dict(visibility='partial', tip=[100, 98], box=[100, 100, 50, 60])
        g = dict(sideTip=[103, 102], sideBox=label['box'])
        self.assertEqual(score(g, None, label, 'side')['metrics'], dict(sideTipPx=5, sideBoxIoU=1))
        self.assertIsNone(score({}, None, label, 'side')['metrics']['sideTipPx'])
        m = metrics(dict(sideTipPx=[5, None], nearMaskIoU=[.7, .9], leftPx=[None]))
        self.assertEqual((m['sideTipPx']['labeled'], m['sideTipPx']['measured']), (2, 1))
        self.assertEqual(m['nearMaskIoU']['worst'], .7)
        self.assertIsNone(m['leftPx']['median'])
        im = sample()
        near, mask = near_geometry(im)
        side = Image.new('RGB', (1920, 1080), 'white')
        a, b = overlay(dict(geometry=dict(g, **near), features=opened()), side, im, mask)
        self.assertFalse(np.array_equal(b, np.asarray(im)))
        self.assertFalse(np.array_equal(a, np.asarray(side)))
        self.assertEqual(im.tobytes(), sample().tobytes())

    def test_both_anchors_required(self):
        rng = np.random.default_rng(5)
        near = sample()
        g, mask = near_geometry(near)
        view = dict(nearGray=np.asarray(near.convert('L')), nearMask=mask,
                    sideGray=rng.integers(256, size=(1080, 1920), dtype=np.uint8),
                    sideTip=[920, 608], sideBox=[889, 570, 58, 178], **g)
        for other, state in ((view, 'stable'), (dict(view, left=None), 'unknown'),
                             (dict(view, sideTip=[920, 612]), 'changed')):
            result = comparison([view, other], view)
            self.assertEqual(result['geometry']['state'], state)
            self.assertEqual(len(result['geometry']['anchors']), 2)
            self.assertTrue(result['fixed']['passed'])
        with self.assertRaisesRegex(ValueError, 'two_anchors'):
            comparison([view], view)
        near.paste('white', (136, 109, 184, 135))
        g2, mask2 = near_geometry(near)
        self.assertEqual((g2['fragments'], g2['nearBox']), (1, g['nearBox']))
        obscured = dict(view, nearGray=np.asarray(near.convert('L')), nearMask=mask2, **g2)
        res = comparison([view, view], obscured)['geometry']
        self.assertEqual(res['state'], 'unknown')
        self.assertIn('mask_unverified', res['anchors'][0]['reasons'])

    def test_endpoint_labels_do_not_imply_continuous_motion(self):
        vs = [vote(i) for i in (1, 2, 3)]
        last = dict(geometry=dict(anchors=[dict(state='stable'), dict(state='changed')]),
                    fixed=dict(passed=False))
        labels = {}
        for i in (1, 3):
            labels['side', f's:{i}'] = dict(visibility='partial', tip=[960, 670], box=[890, 650, 59, 185])
            labels['near', f'boot:{i}'] = dict(visibility='visible', left=[80, 92], right=[200, 92],
                                                inner=[85, 195], polygon=[[120, 90], [175, 90], [140, 130]])
        result = endpoint_comparison(labels, vs, last)
        self.assertEqual((result['labelRelation'], result['geometry']), ('same', 'stable'))
        for y, expected in ((671, 'uncertain'), (686, 'different')):
            labels['side', 's:3']['tip'][1] = y
            self.assertEqual(endpoint_comparison(labels, vs, last)['labelRelation'], expected)
        labels['side', 's:1']['visibility'] = 'unknown'
        self.assertIsNone(endpoint_comparison(labels, vs, last))


class EvidenceTests(unittest.TestCase):
    def setUp(self):
        request = dict(bootId='b', commandId='c', motor=1, pwm=-153)
        act = dict(request=request, record=dict(commandId='c', outputOff=True, elapsedMs=200, reason='done'),
                   startHostBounds=dict(earliest=3, latest=3.1, clockId='clock'),
                   outputOffHostBounds=dict(earliest=3.2, latest=4, clockId='clock'))
        result = dict(commandId='c', executionState='known_terminal', dispatchAttempted=True, action=act,
                      transitionOffSequence=0)
        self.journal = dict(c=dict(request=dict(action=request, createdMonotonic=2.01),
                                   phase='known_terminal', result=result))
        self.action = dict(result, actionLabel=CLOSE, admissionPairs=[['s:1', 'boot:1'], ['s:2', 'boot:2']])
        validator = patch('learning.perception_replay.validate_row', return_value=request)
        validator.start()
        self.addCleanup(validator.stop)
        drive = patch('learning.perception_replay.transition_output')
        self.drive = drive.start()
        self.addCleanup(drive.stop)

    def bind(self, **fields):
        return bind_action(dict(self.action, **fields), self.journal, [vote(1), vote(2)], 'b')

    def test_both_views_must_be_after_output_off(self):
        action = self.bind()
        self.drive.assert_called_once()
        self.assertEqual(interval(vote(2), action), 'before')
        self.assertEqual(interval(vote(5), action), 'after_off')
        for view in ('nearClock', 'extClock'):
            for i in (3, 4):
                self.assertEqual(interval(dict(vote(5), **{view: vote(i)[view]}), action), 'motion_or_boundary')
        self.assertEqual(interval(vote(1), None), 'no_action_record')

    def test_journal_and_admissions(self):
        for change in (dict(actionLabel='gripper/open'), dict(dispatchAttempted=False),
                       dict(admissionPairs=self.action['admissionPairs'][::-1]), dict(admissionPairs=[])):
            with self.assertRaises(ValueError):
                self.bind(**change)
        with self.assertRaisesRegex(ValueError, 'journal_mismatch'):
            bind_action(self.action, self.journal, [vote(1), vote(2)], 'different')
        del self.action['action']
        result = dict(commandId='c', executionState='not_sent', dispatchAttempted=False)
        self.journal['c'].update(phase='not_sent', result=result)
        self.assertEqual(interval(vote(9), self.bind(**result)), 'no_dispatch')
        self.journal['c']['request']['createdMonotonic'] = 4
        with self.assertRaisesRegex(ValueError, 'outside_capture'):
            self.bind(**result, admissionPairs=[])
        self.journal['c']['request']['createdMonotonic'] = 2
        self.journal['c'].update(phase='unknown', result={})
        with self.assertRaisesRegex(ValueError, 'unresolved'):
            self.bind(executionState='unknown')

    def test_boundaries_must_match_output_history(self):
        after = snapshot(4)
        votes = [vote(1), vote(2)]
        self.assertEqual(endpoints(snapshot(0), after, 'b', votes, None)['outputWrites'], 0)
        with self.assertRaisesRegex(ValueError, 'outside_boundaries'):
            endpoints(snapshot(1), after, 'b', votes, None)
        after['ring']['entries'] = [dict(sequence=1)]
        after['cursor'] = 1
        after['state']['outputProof'].update(sequenceBefore=1, sequenceAfter=1)
        with self.assertRaisesRegex(ValueError, 'output_history_mismatch'):
            endpoints(snapshot(0), after, 'b', votes, None)
        after['state']['shoulderAngle']['sensorFresh'] = False
        with self.assertRaisesRegex(ValueError, 'missing_m4'):
            endpoints(snapshot(0), after, 'b', votes, None)

    def test_proposal_separate_from_geometry(self):
        p = policy(plan())
        v = dict(vote(1), eligibleActions=[], action='hold', reason='no_menu')
        d = candidates(p, opened(), v)
        self.assertTrue(d['close']['geometryMatch'])
        self.assertFalse(d['close']['inMenu'])
        self.assertTrue(d['hold']['recorded'])
        self.assertFalse(candidates(p, dict(opened(), nx=7), vote(1))['close']['geometryMatch'])
        self.assertTrue(candidates(p, None, v)['unmeasured'])

    def test_identity_and_annotation_hash(self):
        with self.assertRaisesRegex(ValueError, 'different_capture'):
            images(Path('other'), {}, {}, vote(1))
        with self.assertRaisesRegex(ValueError, 'wrong_annotation_image'):
            _labels({('side', 's:1'): dict(sha256='old')}, vote(1), dict(side='new'), {}, None)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'labels.json'
            path.write_text(json.dumps([dict(frameId='s:1')]*2))
            with self.assertRaisesRegex(ValueError, 'duplicate_label'):
                labels_from(dict(side=path))


class PipelineTests(unittest.TestCase):
    def test_synthetic_capture_cli(self):
        p = policy(plan())
        side, near = Image.new('RGB', (1920, 1080), 'white'), sample()
        with tempfile.TemporaryDirectory() as tmp, patch(
                'tools.replay_table_perception.journal_snapshot', side_effect=lambda _: nullcontext(([], 0, True))
        ), patch('learning.perception_replay.load_policy', return_value=p), patch(
                'learning.perception_replay.images', return_value=(side, near, dict(side='a', near='b'))
        ), patch.object(p, 'observe', return_value=opened()):
            root = Path(tmp)
            (root/'plan.json').write_text(json.dumps(dict(maxSkew=.5, maxAge=.5, external={}, controllerBootId='b')))
            for name, at in (('before', 0), ('after', 5)):
                (root/name).write_text(json.dumps(snapshot(at)))
            data = root/'decisions.jsonl'
            pairs = [dict(vote(i), previousPair=dict(vote(i-1), features=None) if i > 1 else None)
                     for i in (1, 2, 3, 4)]
            data.write_text(''.join(json.dumps(v)+'\n' for v in pairs[:3]))
            c = root/'cohort.json'
            entry = dict(name='first', directory=str(root), before=str(root/'before'), after=str(root/'after'))
            c.write_text(json.dumps([entry]))
            result = run(c, None, root/'out')
            self.assertFalse(result['controlEligible'] or result['trainingEligible'])
            self.assertEqual(result['pairs'], 3)
            self.assertEqual(result['sessions']['first']['counts']['within_unknown'], 1)
            records = [json.loads(line) for line in (root/'out'/'pairs.jsonl').read_text().splitlines()]
            self.assertEqual(['within' in r for r in records], [False, False, True])
            self.assertNotIn('comparisonGroups', result)
            decisions = run(c, None, root/'stage2', compare_actions=True)
            self.assertEqual(decisions['comparisonGroups']['first']['pre'], 3)
            self.assertEqual(decisions['comparisonGroups']['first']['choice_hold'], 3)
            for line in (root/'stage2'/'pairs.jsonl').read_text().splitlines():
                item = json.loads(line)
                self.assertFalse(item['comparison']['controlEligible'])
                self.assertNotIn('postObservation', item)
            with self.assertRaises(FileExistsError):
                run(c, None, root/'out')
            c.write_text(json.dumps([entry, dict(entry, name='later', reference='first')]))
            with self.assertRaisesRegex(ValueError, 'reference_time_overlap'):
                run(c, None, root/'overlap')
            self.assertFalse((root/'overlap'/'summary.json').exists())
            c.write_text(json.dumps([entry, dict(entry, name='again')]))
            with self.assertRaisesRegex(ValueError, 'reused_frame'):
                run(c, None, root/'repeat')
            data.write_text(''.join(json.dumps(pairs[i])+'\n' for i in (0, 2, 3)))
            with self.assertRaisesRegex(ValueError, 'pair_discontinuity'):
                run(c, None, root/'missing')
            data.write_text(''.join(json.dumps(vote(i))+'\n' for i in (2, 1, 3)))
            with self.assertRaisesRegex(ValueError, 'insufficient_or_unordered'):
                run(c, None, root/'order')
