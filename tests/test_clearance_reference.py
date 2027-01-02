"""V10의 기록 연결과 재판독 시한을 실제 구동 없이 확인한다."""
import hashlib
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from learning import approach_references as references
from learning import clearance_reference as ref
from learning.perception_replay import key
from tests.test_dual_view_policy import pair
from tests import test_sequence_approach as sequence


class ReferenceTest(unittest.TestCase):
    def setUp(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.plan = dict(scene='scene', external={}, gripperBootId='camera', responsePolicy=dict(sha256='model'),
                         profiles={ref.UP: {}, ref.DOWN: {}})
        source = dict(self.plan, jointTiming=ref.SIDE_PROFILE)
        hashes = {}
        for name, record in [('plan.json', source), ('before', dict(state=220.)), ('after', dict(state=220.))]:
            raw = json.dumps(record).encode()
            (root/name).write_bytes(raw)
            hashes[name] = hashlib.sha256(raw).hexdigest()
        self.plan['preemptiveReferences'] = [dict(folder=root, journal=root/'journal', before=root/'before',
                                                 after=root/'after', hashes=hashes)]
        scene = sequence.VisualSequenceTest.boundary_scene
        self.rows = [dict(frameId=str(i), nearFrameId='n'+str(i), features=f,
                          action='hold', reason='test', eligibleActions=[]) for i, f in enumerate(
            [scene(31, 29, 30)]*2 + [scene(13, 17, 24)]*3 + [scene(17, 29, 30)]*2)]
        hashes['images'] = {r['frameId']: dict(side=r['frameId'], near=r['nearFrameId']) for r in self.rows}
        self.actions = [dict(commandId=label, actionLabel=label, plannedStopConfirmed=True,
                             action=dict(record=dict(state='completed', reason='planned_stop')),
                             startPoseChecks=[dict(shoulderDeg=220.), dict(shoulderDeg=220.)],
                             admissionPairs=[list(key(row)) for row in self.rows[i:i+2]])
                        for i, label in [(0, ref.UP), (3, ref.DOWN)]]
        self.windows = {0: (self.rows[2:4], 2.), 1: (self.rows[5:], 4.)}
        self.policy = SimpleNamespace(observe=lambda side, near: side)

        def images(folder, plan, bindings, row):
            return row['features'], None, dict(side=row.get('duplicate', row['frameId']), near=row['nearFrameId'])

        original = SimpleNamespace(predict=lambda side, near, eligible: dict(features=side, action='hold', reason='test'))
        self.enterContext(patch.multiple(ref, images=images, idle_angle=lambda state: state,
            _capture=lambda *a, **kw: (source, original, self.rows, self.actions, {}, False),
            _settled_windows=lambda *a, **kw: self.windows, _check_feedback=lambda *a: None,
            replay_feedback=lambda *a: dict(matchingPairs=2, observedPairs=2)))

    def test_shared_endpoint_is_counted_once(self):
        trials, angles = ref.load_trials(self.plan, self.policy)
        self.assertEqual([len(frames) for frames in trials[0]], [2, 3, 2])
        self.assertEqual(angles, [220.]*6)
        self.plan['preemptiveReferences'] *= 2
        with self.assertRaisesRegex(ValueError, 'duplicate_clearance_command'):
            ref.load_trials(self.plan, self.policy)

    def test_reject_mixed_or_incomplete_capture(self):
        for change, reason in [(dict(scene='other'), 'context_changed'),
                               (dict(gripperBootId='other'), 'context_changed')]:
            with self.assertRaisesRegex(ValueError, reason):
                ref.load_trials(dict(self.plan, **change), self.policy)
        self.actions[0]['startPoseChecks'][0]['shoulderDeg'] = 225.
        with self.assertRaisesRegex(ValueError, 'pose_changed'):
            ref.load_trials(self.plan, self.policy)
        self.actions[0]['startPoseChecks'][0]['shoulderDeg'] = 220.
        self.rows[-1]['duplicate'] = '0'
        with self.assertRaisesRegex(ValueError, 'clearance_image_changed'):
            ref.load_trials(self.plan, self.policy)
        self.plan['preemptiveReferences'][0]['hashes']['images']['6']['side'] = '0'
        with self.assertRaisesRegex(ValueError, 'duplicate_clearance_image'):
            ref.load_trials(self.plan, self.policy)
        del self.windows[1]
        with self.assertRaisesRegex(ValueError, 'missing_clearance_settlement'):
            ref.load_trials(self.plan, self.policy)
        self.actions[1]['plannedStopConfirmed'] = False
        with self.assertRaisesRegex(ValueError, 'round_trip_required'):
            ref.load_trials(self.plan, self.policy)
        self.plan['preemptiveReferences'][0]['hashes']['plan.json'] = '0'*64
        with self.assertRaisesRegex(ValueError, 'digest_changed'):
            ref.load_trials(self.plan, self.policy)


class VerifiedRoundTripTest(unittest.TestCase):
    """합성 V4 왕복. 공통 원장 해시·각도·파일 검사는 유지하고 영상과 실행 기록만 대역으로 둔다."""

    def setUp(self):
        from tests.test_approach_contracts import TIMINGS, profiles, edge
        from tests.test_approach_prediction import pair as frame
        from tests.test_v2_execution import PLAN

        root = Path(self.enterContext(tempfile.TemporaryDirectory())).resolve()
        self.enterContext(patch.object(references, '_PRIVATE', root))
        self.folder = root/('1'*32)
        self.folder.mkdir()
        self.item = dict(folder=str(self.folder), hashes=dict(images={}))
        for name in ('journal', 'before', 'after', 'model'):
            self.item[name] = str(root/name)
            self.write(name, json.dumps(dict(state=220.)))
        (root/'journal.lock').touch()
        self.source = dict(PLAN, scene={}, external={}, gripperBootId='camera', controllerBootId='b'*32,
                           profiles=profiles(4), jointTiming=TIMINGS[4], maxActions=2, captureStorage='local',
                           responsePolicy=dict(artifact=str(root/'model'), sha256=self.item['hashes']['model']),
                           overlapPoseWithCapture=True)
        self.plan = dict(self.source, profiles=profiles(10), jointTiming=TIMINGS[10], maxActions=1,
                         preemptiveReferences=[self.item], motionReferences=[])
        self.write('plan.json', json.dumps(self.source))
        self.policy = SimpleNamespace(observe=lambda side, near: dict(side, reobserved=True),
                                      timings=ref.check_joint_timing(self.plan, self.plan['profiles']))
        self.rows, self.actions = [], []
        for i, (label, scene, reason) in enumerate((
                (ref.UP, edge(31), 'clear_before_descent'), (ref.DOWN, edge(13, 17, 24), 'wrist_reentry'),
                ('hold', edge(17), 'preclose_ready'))):
            for j in range(2):
                row = frame(label, int(self.folder.name, 16), 1.+4*i+.1*j, 2*i+j, scene)
                row.update(nearFrameId='camera:'+str(2*i+j), eligibleActions=list(self.source['profiles']),
                           reason=reason, candidateVerifiedOffAt=.9+4*i)
                self.item['hashes']['images'][row['frameId']] = {
                    k: hashlib.sha256(v.encode()).hexdigest() for k, v in zip(('side', 'near'), key(row))}
                self.rows.append(row)
            if i < 2:
                cid = 'motion-'+str(i)
                evidence = dict(record=dict(state='completed', reason='planned_stop', outputOff=True),
                                request=dict(self.source['profiles'][label]['command'], bootId='b'*32, commandId=cid),
                                startHostBounds=dict(earliest=1.2+4*i, latest=1.3+4*i),
                                outputOffHostBounds=dict(latest=2.+4*i))
                self.actions.append(dict(commandId=cid, actionLabel=label, plannedStopConfirmed=True,
                                         action=evidence, earlyReviewMs=440 if label == ref.UP else 510,
                                         motionFeedback=[dict(postAckPair=True, decision='planned_stop')],
                                         startPoseChecks=[dict(shoulderDeg=220.)]*2,
                                         admissionPairs=[list(key(r)) for r in self.rows[-2:]]))
        self.actions[0]['clearanceReviewMs'] = 440
        self.write('settled-pairs.jsonl', ''.join(json.dumps(dict(commandId=a['commandId']))+'\n'
                                                  for a in self.actions))
        original = SimpleNamespace(timings=ref.check_joint_timing(self.source, self.source['profiles']),
                                   predict=lambda side, near, eligible: near)
        self.enterContext(patch.multiple(references,
            _capture=lambda *a, **kw: (self.source, original, self.rows, self.actions, {}, False),
            idle_angle=lambda state: state,
            _settled_windows=lambda *a, **kw: {0: (self.rows[2:4], 5.), 1: (self.rows[4:], 9.)},
            replay_feedback=lambda *a, admission_vote=None: dict(commandCount=2, matchingPairs=2, observedPairs=2)))
        self.enterContext(patch.multiple(ref, idle_angle=lambda state: state,
            images=lambda *a: (a[-1]['features'], a[-1], self.item['hashes']['images'][a[-1]['frameId']])))
        self.feedback = self.enterContext(patch.object(ref, '_check_feedback'))

    def write(self, name, text):
        path = Path(self.item.get(name, self.folder/name))
        path.write_text(text)
        self.item['hashes'][name] = hashlib.sha256(path.read_bytes()).hexdigest()

    def test_round_trip_has_only_clearance_support(self):
        trials, angles = ref.load_trials(self.plan, self.policy, verified=True)
        self.assertEqual((len(trials), self.feedback.call_count), (1, 2))
        self.assertEqual(angles, [220.] * 8)
        self.assertEqual([len(part) for part in trials[0]], [2, 2, 2])
        self.assertTrue(all(f['reobserved'] for part in trials[0] for f in part))
        self.assertEqual(self.plan['motionReferences'], [])
        self.assertEqual(self.policy.clearance_digest, ref.digest([self.item]))
        self.assertEqual(self.policy.clearance_commands, {'motion-0', 'motion-1'})
        self.assertEqual(self.policy.clearance_frames, {v for r in self.rows for v in key(r)})
        self.assertEqual(len(self.policy.clearance_images), 12)
        self.write('plan.json', json.dumps(dict(self.source, referenceCollection=True,
            approachSelection=dict(excluded=[], stopAtSideWindow=True))))
        for action in self.actions:
            action.update(approachPlanSha256=self.item['hashes']['plan.json'], candidateShoulderDeg=220.)
        for row in self.rows:
            row['candidateShoulderDeg'] = 220.
        for row in self.rows[-2:]:
            row['candidateShoulderDeg'] = 220.35
        self.write('settled-pairs.jsonl', ''.join(
            json.dumps(dict(commandId=a['commandId'], settledShoulderDeg=angle))+'\n'
            for a, angle in zip(self.actions, (220., 220.35))))
        verified_trials, measured = ref.load_trials(self.plan, self.policy, verified=True)
        self.assertEqual(verified_trials, trials)
        self.assertEqual(measured, angles+[220., 220., 220.35, 220.35])

    def test_duplicate_or_failed_replay_rejects_the_whole_set(self):
        with self.assertRaisesRegex(ValueError, 'duplicate_clearance_session'):
            ref.load_trials(dict(self.plan, preemptiveReferences=[self.item]*2), self.policy, verified=True)
        self.feedback.side_effect = ValueError('clearance_stop_changed')
        with self.assertRaisesRegex(ValueError, 'clearance_stop_changed'):
            ref.load_trials(self.plan, self.policy, verified=True)

    def test_different_lookup_braking_or_evidence_is_rejected(self):
        for change in (dict(v2ReadStream=True), dict(ackAlignedGripperCapture=False), dict(maxAge=.65),
                       dict(captureStorage='external'), dict(minDispatchVisualReserve=.5),
                       dict(motionReferences=[{'folder': 'must-not-open'}])):
            self.write('plan.json', json.dumps(dict(self.source, **change)))
            with self.subTest(change=change), self.assertRaises(ValueError):
                ref.load_trials(self.plan, self.policy, verified=True)
        self.write('plan.json', json.dumps(self.source))
        for obj, field, value in ((self.actions[0], 'earlyReviewMs', 450),
                                  (self.actions[1], 'earlyReviewMs', 999),
                                  (self.actions[1], 'clearanceReviewMs', 440),
                                  (self.policy.timings[ref.DOWN], 'nearReviewMs', 440),
                                  (self.actions[0]['action']['request'], 'pwm', -177),
                                  (self.actions[1]['startPoseChecks'][0], 'shoulderDeg', 220.41),
                                  (self.item['hashes'], 'journal', '0'*64)):
            with self.subTest(field=field), patch.dict(obj, {field: value}), self.assertRaises(ValueError):
                ref.load_trials(self.plan, self.policy, verified=True)
        (self.folder/'link').symlink_to(self.item['before'])
        with self.assertRaisesRegex(ValueError, 'private_motion_reference_required'):
            ref.load_trials(self.plan, self.policy, verified=True)


class DirectTransitionTest(unittest.TestCase):
    """V10 기준 시험의 정지·동작 투표와 검토 시각을 같은 정책으로 재생한다."""

    def setUp(self):
        from learning.sequence_approach import SequenceApproachPolicy
        from tests.test_approach_contracts import ApproachContracts, demonstration, profiles, edge
        from tests.test_approach_prediction import pair as frame
        from tests.test_v2_execution import PLAN

        self.plan = dict(PLAN, jointTiming=ref.PREEMPTIVE_PROFILE, profiles=profiles(10), maxActions=1,
                         preemptiveReferences=[dict(folder='verified-round-trip')], motionReferences=[],
                         approachSelection=dict(excluded=[], stopAtSideWindow=True))
        self.source = dict(self.plan, controllerBootId='a'*32, referenceCollection=True)
        del self.source['motionReferences']
        policy = self.policy = SequenceApproachPolicy(demonstration(), approach_evaluation='close_coordinates')
        policy.timings = ref.check_joint_timing(self.plan, self.plan['profiles'])
        policy.labels = list(self.plan['profiles'])
        ApproachContracts.add_reference(policy)
        self.enterContext(patch.object(policy, 'observe', side_effect=lambda f, near: f))
        self.raw, self.rows = {}, []
        for i, stamp in enumerate((1., 1.1, 1.5, 5., 5.1)):
            # 이득이 부족해도 판독 가능한 정착 관측을 성공 표본으로 바꿔치기하지 않는다.
            f = edge(30) if i < 2 else edge(30, 26, 30)
            row = frame('hold', 2, stamp, i, f)
            self.raw[key(row)] = f.copy()
            if i == 2:
                row.update(activeCommandId='cid', activeAcknowledgedAt=1.3, lastUnsafeHold=0.)
                vote = ref.feedback_vote(policy, (f, None), row, label=ref.UP, start=self.rows[1]['features'],
                                         cid='cid', ack=1.3)
            else:
                row.update(eligibleActions=policy.labels, candidateShoulderDeg=220.,
                           candidateVerifiedOffAt=.9 if i < 2 else 4.9)
                vote = policy.predict(f, None, eligible=policy.labels)
            row.update(vote, modelAction=vote['action'])
            self.rows.append(row)
        self.lookup = {key(r): r for r in self.rows}
        self.action = dict(actionLabel=ref.UP, commandId='cid', offConfirmedAt=.9, candidateShoulderDeg=220.,
                           admissionPairs=[list(key(r)) for r in self.rows[:2]], plannedStopConfirmed=True,
                           startPoseChecks=[dict(shoulderDeg=220.)]*2, earlyReviewMs=440, clearanceReviewMs=440,
                           action=dict(request=dict(self.source['profiles'][ref.UP]['command'],
                                                    bootId='a'*32, commandId='cid'),
                                       record=dict(reason='planned_stop'),
                                       startHostBounds=dict(earliest=1.2, latest=1.3)), motionFeedback=[])
        control = ref.VisualControl(lambda: self.rows[2], .69, .69, clock=lambda: 1.55)
        check = control.feedback(ref.UP, .9, self.action['motionFeedback'], admitted_pair=self.rows[1],
                                 sequence_v2=True, edge_review=True, near_review_ms=440)
        self.assertEqual(check(self.action['action']['request'], 1.3), 'planned_stop')

    def replay(self):
        decoded = []
        def decode(row):
            decoded.append(key(row))
            return self.raw[key(row)], None
        ref.verify_v10_transition(self.plan, self.policy, self.source, self.lookup, [self.action],
                                  [220.], {0: (self.rows[3:], 5.2)}, decode)
        self.assertCountEqual(decoded, self.raw)

    def test_replays_direct_transition_once_without_reading_nested_references(self):
        with patch('learning.dual_view_capture.load_policy', side_effect=AssertionError):
            self.replay()

    def test_v4_recursive_or_changed_trial_cannot_become_a_v10_transition(self):
        for obj, field, value in (
            (self.source, 'jointTiming', ref.SIDE_PROFILE), (self.source, 'referenceCollection', False),
            (self.source, 'motionReferences', []), (self.source, 'preemptiveReferences', []),
            (self.action, 'earlyReviewMs', 441), (self.action, 'plannedStopConfirmed', False),
            (self.action['motionFeedback'][0], 'visualDeadline', 2.6),
            (self.rows[0], 'candidateShoulderDeg', 220.1), (self.rows[3], 'candidateShoulderDeg', 220.41),
            (self.rows[2], 'features', dict(self.rows[2]['features'], sx=29)),
            (self.rows[2], 'unsafeMotionCommandId', 'cid'),
            (self.raw[key(self.rows[3])], 'sy', 25)):
            with self.subTest(field=field), patch.dict(obj, {field: value}), self.assertRaises(ValueError):
                self.replay()


class FeedbackTest(unittest.TestCase):
    def test_replay_first_pair_after_review_and_changed_v10_vote(self):
        admitted = pair(ref.UP, 10., 1)
        running = dict(pair(ref.UP, 10.3, 2), activeCommandId='cid', activeAcknowledgedAt=10.1,
                       motionDecision='continue', modelAction=ref.UP, reason='tracking',
                       lastUnsafeHold=0., decidedAt=10.32)
        poll = dict(frames=key(running), postAckPair=True, decision='continue', reason='visual_continue', at=10.4)
        action = dict(commandId='cid', actionLabel=ref.UP, admissionPairs=[key(admitted)], offConfirmedAt=9., motionFeedback=[poll],
                      action=dict(startHostBounds=dict(earliest=10.05, latest=10.1), request=dict(commandId='cid')))
        args = (dict(maxAge=.69, maxSkew=.69), SimpleNamespace(timings={ref.UP: dict(clearanceReviewMs=440)}),
                action, {key(r): r for r in (admitted, running)}, {}, lambda row: (None, None))
        with patch.object(ref, 'feedback_vote', return_value=running) as vote:
            ref._check_feedback(*args)
            poll.update(at=10.541, decision='planned_stop', reason='side_clearance_review')
            with self.assertRaisesRegex(ValueError, 'clearance_stop_changed'):
                ref._check_feedback(*args)
            skipped = dict(running, frameId='skipped', nearFrameId='other')
            args[3][key(skipped)] = skipped
            vote.side_effect = [running, dict(skipped, action='hold')]
            with self.assertRaisesRegex(ValueError, 'clearance_motion_changed'):
                ref._check_feedback(*args)
