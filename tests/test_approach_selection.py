"""서로 다른 축·장면의 정지 선택을 대조한다. 실물과 실원장을 쓰지 않는다."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from learning.action_execution import SCHEMA, SEQUENCE_V2
from learning.approach_selection import general_approach, interrupted_directions, verify_history
from learning.dual_view_capture import load_policy
from learning.dual_view_policy import PoseRejected
from learning.joint_timing import PREEMPTIVE_PROFILE, SIDE_PROFILE
from tests import test_joint_timing as timing, test_v2_execution as v2
from tests.test_autonomous_output import profile
from tests.test_dual_view_policy import pair
from tests.test_sequence_approach import scene
from tools import prepare_dual_view_approach as prepare
from tools.run_dual_view_policy import live_catalog


def attempt(label, phase='outcome_unknown', magnitude=170):
    command = dict(profile(label, magnitude)['command'], bootId='a'*32, commandId='seq-v2-'+'b'*32)
    return dict(commandId=command['commandId'], phase=phase, result=dict(dispatchAttempted=phase != 'not_sent'),
                fingerprint=hashlib.sha256(json.dumps(command, sort_keys=True).encode()).hexdigest(),
                request=dict(executorSchema=SCHEMA, action=command, sequenceProfile=SEQUENCE_V2))


class SelectionTests(unittest.TestCase):
    def setUp(self):
        fixture = timing.TimingTest()
        self.addCleanup(fixture.doCleanups)
        fixture.setUp()
        self.plan = dict(fixture.plan, jointTiming=SIDE_PROFILE, maxActions=2)
        self.history = [attempt('elbow/down')]
        self.source = load_policy(self.plan)
        self.candidate = general_approach(self.plan, self.history)
        self.model = load_policy(self.candidate)
        self.catalog = live_catalog(self.candidate, self.candidate['profiles'], policy=self.model)

    def test_all_directions_checked_again_at_proposal_and_validation(self):
        for label in self.plan['profiles']:
            rows = [attempt(label), attempt(label, 'not_sent')]
            p = general_approach(self.plan, rows)
            self.assertEqual(p['approachSelection']['excluded'], [label])
            verify_history(p, rows)
            with self.assertRaisesRegex(ValueError, 'exclusions_changed'):
                verify_history(p, [])
            with self.assertRaisesRegex(ValueError, 'exclusions_changed'):
                verify_history(self.plan, rows)
            menu = live_catalog(p, p['profiles'])
            self.assertNotIn(label, menu.eligible_at(220))
            command = dict(p['profiles'][label]['command'], bootId='f'*32, commandId='seq-v2-'+'d'*32)
            with self.assertRaisesRegex(PoseRejected, 'interrupted'):
                menu.request(label, 220., command['bootId'], command['commandId'])
            with self.assertRaisesRegex(PoseRejected, 'interrupted'):
                menu.validate(command)
        self.assertEqual(self.candidate['profiles'], self.plan['profiles'])
        self.assertNotIn('approachSelection', self.plan)

    def test_cannot_force_other_profile_or_override_remaining_candidates(self):
        for change in (dict(jointTiming=PREEMPTIVE_PROFILE), dict(approachSelection=dict(excluded=['unknown'], stopAtSideWindow=True)),
                       dict(approachSelection=dict(excluded=['base/left']*2, stopAtSideWindow=True)),
                       dict(approachSelection=None), dict(approachSelection=dict(excluded=[], stopAtSideWindow=False)),
                       dict(tableGrip={}), dict(m3Agreement=True)):
            with self.assertRaisesRegex(ValueError, 'invalid_approach_'):
                load_policy(dict(self.candidate, **change))
        with self.assertRaisesRegex(ValueError, 'recorded_exclusions_changed'):
            general_approach(self.candidate, [])
        for phase in ('pending', 'dispatching'):
            with self.assertRaisesRegex(ValueError, 'history_unverified'):
                interrupted_directions([attempt('elbow/down', phase)])
        bad = attempt('wrist/up')
        bad['request']['action']['pwm'] = -178
        with self.assertRaisesRegex(ValueError, 'journal_request_mismatch'):
            interrupted_directions([bad])

    def test_far_approach_reranks_before_admission_and_feedback_keeps_current_action(self):
        for sy in (-180, -130, -90):
            for nx in (-3, 0, 3):
                start = scene(sy=sy, nx=nx, ny=25)
                self.assertEqual(self.source.decide(start, eligible=self.source.labels)['action'], 'elbow/down')
                vote = self.model.decide(start, eligible=self.catalog.eligible_at(220))
                self.assertEqual(vote['action'], 'wrist/down')
                self.assertNotIn('elbow/down', vote['directionScores'])
                self.assertEqual(self.model.decide(start, eligible=['elbow/down'])['action'], 'hold')
                for label, decision in (('elbow/down', None), ('wrist/down', 'continue')):
                    ctx = dict(label=label, startFeatures=start)
                    self.assertEqual(self.model.decide(start, active_action=ctx).get('motionDecision'), decision)
                self.assertEqual(self.model.decide(dict(start, sy=sy-6), active_action=ctx)['reason'],
                                 'visual_motion_reversed')
                self.assertEqual(self.model.decide(dict(start, nx=14))['action'], 'base/right')
        self.model.responses['wrist/down']['progressChannels'] = []
        self.assertEqual(self.model.decide(start)['action'], 'hold')

    def test_entering_near_region_brakes_before_next_stopped_selection(self):
        start = dict(scene(sx=1, sy=-80, ny=17), objectHeight=56)
        end = dict(start, sx=5, sy=-59, distalDepth=[-38]*3)
        for label in ('wrist/down', 'elbow/down'):
            p = load_policy(general_approach(self.plan, []))
            active = dict(label=label, startFeatures=start)
            self.assertEqual(p.decide(start, active_action=active)['motionDecision'], 'continue')
            self.assertEqual(p.decide(end, active_action=active)['motionDecision'], 'planned_stop')
            self.assertNotIn('motionDecision', p.decide(dict(end, distalDepth=None), active_action=active))
            self.assertNotIn('motionDecision', p.decide(dict(end, ny=10), active_action=active))
            self.assertEqual(self.source.decide(end, active_action=active)['motionDecision'], 'continue')

    def test_specialized_holds_never_fall_through_to_direction_scores(self):
        p = self.model
        p.goals.append(dict(profile='observed_deep', point=[.53,.28,-.02,.30], source='demo'))
        p.responses['elbow/up'].update(delta=[-4,-17,-1.84,-3.72,.15], progressChannels=[1,3])
        p.responses['wrist/down'].update(delta=[6,30,0,12,0], progressChannels=[1,3])
        f = dict(scene(sx=25, sy=-40, ny=30), objectHeight=60, distalDepth=[-16]*3)
        with patch.object(p, '_rank_directions', side_effect=AssertionError):
            self.assertEqual(p.decide(f)['blockedBy'], 'already_above_withdrawal_window')
            self.assertEqual(p.decide(dict(f, distalDepth=None))['reason'], 'approach_depth_unverified')
            self.assertEqual(p.decide(dict(f, sx=1))['reason'], 'wrist_reentry')
            self.assertEqual(p.decide(dict(f, sx=1, ny=47))['action'], 'hold')
            self.assertEqual(p.decide(dict(f, sx=1), eligible=['elbow/down'])['action'], 'hold')
            self.assertEqual(p.decide(dict(f, distalDepthAmbiguous=True))['action'], 'hold')

    def test_replay_counts_all_windows_without_publishing_a_command(self):
        rows = []
        menu = self.source.labels
        for i in range(3):
            f = scene(ny=20)
            vote = self.source.decide(f, eligible=menu)
            rows.append(dict(pair(vote['action'], 10.1+i*.1, i), **vote,
                             eligibleActions=menu, candidateVerifiedOffAt=10., decidedAt=10.17+i*.1,
                             modelAction=vote['action']))
        with patch.object(prepare, '_capture', return_value=(self.plan,self.source,rows,[],{},False)), \
                patch.object(prepare, 'images', side_effect=lambda *a: (
                    a[-1]['features'], None, dict(side=a[-1]['frameId'],near=a[-1]['nearFrameId']))), \
                patch.object(type(self.source), 'observe', side_effect=lambda f, near: f):
            _, summary = prepare.compare(None, {}, self.history)
            self.assertEqual(summary['adjacentWindows'], {'wrist/down': 2})
            self.assertFalse(summary['controlEligible'] or summary['trainingEligible'])
            rows[-1]['action'] = 'hold'
            rows[-1]['decidedAt'] += .75
            _, late = prepare.compare(None, {}, self.history)
            self.assertEqual(late['recordedVotes'], {'elbow/down': 3})
            self.assertEqual(late['recordedActions'], {'elbow/down': 2, 'hold': 1})
            self.assertEqual(late['adjacentWindows']['unverified_observations'], 1)
            rows[-1]['action'] = 'elbow/down'
            rows[-1]['decidedAt'] -= .45
            self.assertEqual(prepare.compare(None, {}, self.history)[1]['adjacentWindows'],
                             {'wrist/down': 1, 'insufficient_reserve': 1})
            rows[1]['fault'] = True
            self.assertEqual(prepare.compare(None, {}, self.history)[1]['adjacentWindows'],
                             {'unverified_observations': 2})
            rows[1]['reason'] = 'changed'
            with self.assertRaisesRegex(ValueError, 'recorded_approach_changed'):
                prepare.compare(None, {}, self.history)
            rows[0]['eligibleActions'] = menu[1:]
            with self.assertRaisesRegex(ValueError, 'invalid_approach_menu'):
                prepare.compare(None, {}, self.history)

    def test_prepare_rejects_archived_links_and_external_references_before_decode(self):
        local = Path(self.enterContext(tempfile.TemporaryDirectory())).resolve()
        folder = local/'capture'
        folder.mkdir()
        with patch.object(prepare, 'ROOT') as root:
            root.stat.return_value.st_dev = folder.stat().st_dev + 1
            with self.assertRaisesRegex(ValueError, 'local_session_required'):
                prepare.local_inputs(folder, 'a'*64, local)
        link = folder/'gripper'
        link.symlink_to(local/'absent')
        with self.assertRaisesRegex(ValueError, 'linked_capture'):
            prepare.local_inputs(folder, 'a'*64, local)
        link.unlink()
        for extra, reason in ((dict(preemptiveReferences=[{}]), 'local_observation_required'),
                              ({}, 'local_response_required')):
            data = json.dumps(dict(self.plan, captureStorage='local', **extra)).encode()
            (folder/'plan.json').write_bytes(data)
            with self.assertRaisesRegex(ValueError, reason):
                prepare.local_inputs(folder, hashlib.sha256(data).hexdigest(), local)


class RealJournalTest(v2.SequenceFixture):
    def test_actual_cancel_record_not_cleared_by_an_unrelated_pulse(self):
        def cancel(req):
            self.port.last_record.update(state='cancelled', reason='cancelled', outputOff=True,
                                         elapsedMs=100, endedAtMs=100100)
            return dict(self.port.last_record, cancelApplied=True)
        self.port.cancel = cancel
        result = v2.SequenceTest.step(self, 1, 'cancel')
        self.assertTrue(result['cancelConfirmed'])
        rows = self.core.journal.records()
        self.assertEqual(interrupted_directions(rows), ['elbow/up'])
        self.assertEqual(interrupted_directions(rows+[attempt('base/left')]), ['base/left','elbow/up'])

    def test_planned_stop_not_a_cancellation(self):
        result = v2.SequenceTest.step(self, 1)
        self.assertTrue(result['plannedStopConfirmed'])
        self.assertEqual(interrupted_directions(self.core.journal.records()), [])
