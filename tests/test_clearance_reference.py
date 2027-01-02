"""V10의 기록 연결과 재판독 시한을 실제 구동 없이 확인한다."""
import hashlib
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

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
