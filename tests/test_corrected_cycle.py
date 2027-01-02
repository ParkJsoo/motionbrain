"""합성 양안 원본을 사용한 보정 한 번과 같은 원장의 집기 후반 연결."""
import hashlib
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from PIL import Image

from learning.action_execution import BoundedActionExecutor
from learning.dual_view_policy import ACTIONS, Catalog
from learning.postclose_cycle import LABELS, _jaw_binding
from learning.postclose_simulation import simulate_full_cycle
from learning.simulated_close_goal import SimulatedCloseGoal, _near_png, simulated_geometry
from tests.test_close_goal import ELBOW, WRIST, raised
from tests.test_close_observation import approach, images
from tests.test_dual_view_policy import command
from tests.test_full_cycle_simulation import FullCycleFixture
from tests.test_postclose_cycle import PROFILES, episode, set_jaws


def frames(shift, *, up=False, seed=0):
    pairs = []
    for i in range(2):
        side, near = raised(shift) if up else images(shift=shift)
        for image in (side, near):
            image.putpixel((0, 0), (seed+i, 0, 0))
        pairs.append((side, near))
    return pairs


def make_goal(winner=WRIST, count=2, partial_support=False):
    policy = approach()
    profiles, examples = {}, []
    for label in (WRIST, ELBOW):
        policy.responses[label].update(delta=[0, -4, 0, -3, 0], progressChannels=[1, 3])
        profiles[label] = dict(command=command(*ACTIONS[label]))
        for i in range(count):
            seed = 10+20*len(profiles)+i*4
            other = label != winner
            before, after = (11, 4) if other and partial_support else (9, 7 if other else 2)
            examples.append(dict(setup=str(i), label=label, command=profiles[label]['command'],
                                 before=frames(before+i, seed=seed), after=frames(after+i, up=True, seed=seed+2)))
    return SimulatedCloseGoal(policy, profiles, examples)


class CorrectionFixture(FullCycleFixture):
    def __init__(self, goal, aligned=False):
        super().__init__('shoulder/down')
        self.capacity = 7
        self.running_pair = frames(9, seed=80)[0]
        self.adjust = None if aligned else self.start
        if self.adjust:
            self.start, self.steps = episode(simulation=True, offset=3.)
            for row in self.adjust['pairs']:
                for key in ('action', 'policyAction', 'modelAction'):
                    del row[key]
                row.update(stage='correction', eligibleActions=list(goal.profiles))
            self.render(goal, self.adjust, frames(7))
        self.render(goal, self.start, frames(2, up=True, seed=4))
        for row in self.initial['pairs']:
            set_jaws(row, 132, top=80, dx=-2 if aligned else -7)
            row['jawEvidence'].update(sideOverlapDepthPx=None, sideDistalDepthPx=None)
        for window in [self.initial, *self.steps]:
            for row in window['pairs']:
                obj = row['external']['object']
                obj['bbox'][0], obj['bbox'][2], obj['center'][0] = 900, 54, 927
                row.update(lastUnsafeHold=0, tipX=944)
                row['jawBinding'] = _jaw_binding(row)

    def render(self, goal, window, pairs):
        window['imagePairs'] = pairs
        for row, pair in zip(window['pairs'], pairs):
            row.update(lastUnsafeHold=0)
            row.update(simulated_geometry(goal.policy, row, *pair))

    def latest(self):
        row = super().latest()
        if row['stage'] == 'correction' and row.get('activeCommandId'):
            for key in ('external', 'near', 'jawEvidence', 'jawBinding'):
                row.pop(key)
            side, near = self.running_pair
            return dict(row, imagePair=(side, near), sideSha256=hashlib.sha256(side.tobytes()).hexdigest(),
                        nearSha256=hashlib.sha256(_near_png(near)).hexdigest())
        return row

    def settle(self, stage, result):
        if stage not in ('approach', 'correction'):
            return super().settle(stage, result)
        window = self.adjust if stage == 'approach' and self.adjust else self.start
        for i, step in enumerate([window, *self.steps]):
            for k in ('off', 'endOff'):
                if k in step:
                    cursor = len(self.entries)+6*i
                    step[k]['state']['outputProof'].update(bootId=self.boot, sequenceBefore=cursor, sequenceAfter=cursor)
        for row in window['pairs']:
            row['previousCommandId'] = result['commandId']
        self.window = window
        self.world.now = window['pairs'][-1]['decidedAt']+.05
        window['endOff'] = self.off()
        return window


class CorrectedCycleTest(unittest.TestCase):
    def setup_cycle(self, *, aligned=False, winner=WRIST, count=2):
        self.goal = make_goal(winner, count)
        self.port = CorrectionFixture(self.goal, aligned)
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        catalog = Catalog({**PROFILES, **self.goal.profiles})
        self.executor = BoundedActionExecutor(Path(tmp.name)/'journal.db', self.port, catalog, clock=self.port)
        self.addCleanup(self.executor.close)

    def run_cycle(self):
        return simulate_full_cycle(PROFILES, self.port.initial, self.executor, self.port, goal=self.goal)

    def test_selected_correction_then_fresh_close_and_final_stability(self):
        for winner in (WRIST, ELBOW):
            with self.subTest(winner=winner):
                self.setup_cycle(winner=winner)
                report = self.run_cycle()
                self.assertTrue(report['sameEpisodeSimulationComplete'], (report['stage'], report['reason']))
                self.assertEqual([a['actionLabel'] for a in report['actions']], ['shoulder/down', winner, *LABELS])
                self.assertEqual([a['action']['record']['ordinal'] for a in report['actions']], list(range(1, 8)))
                self.assertEqual([c['state'] for c in report['goalChecks']], ['hold', 'geometry_only'])
                choices = [c['comparison']['nextChoice'] for c in report['goalChecks']]
                self.assertEqual([(v['action'], v['label']) for v in choices],
                                 [('correct', winner), ('review_close', None)])
                self.assertEqual(report['goalChecks'][0]['comparison']['selected'], winner)
                self.assertEqual(report['goalChecks'][0]['pairChoices'], [winner, winner])
                active = [r for r in report['actions'][1]['motionFeedback'] if r['postAckPair']]
                self.assertTrue(active and all(r['modelDecision'] == 'continue' and r['modelAction'] == winner
                                               and r['modelReason'] == 'visual_continue' for r in active))
                self.assertTrue(report['virtualSupportAssumed'])
                self.assertFalse(report['controlEligible'] or report['loadTransferVerified'])
                self.assertTrue(all(v == 0 for v in self.port.world.speeds.values()))
                self.assertEqual(self.port.submit_count, 7)

    def test_already_aligned_needs_no_extra_motion(self):
        self.setup_cycle(aligned=True)
        out = self.run_cycle()
        self.assertTrue(out['complete'], out['reason'])
        self.assertIsNone(out['correctionCommandId'])
        self.assertEqual(out['goalChecks'][0]['comparison']['nextChoice']['action'], 'review_close')
        self.assertEqual(self.port.submit_count, 6)

    def test_missing_projection_vetoes_both_alignment_and_predicted_correction(self):
        for aligned in (True, False):
            self.setup_cycle(aligned=aligned)
            with patch('learning.open_grasp._pixels', side_effect=ValueError):
                out = self.run_cycle()
            self.assertEqual((out['reason'], self.port.submit_count), ('correction_held', 1))
            comparison = out['goalChecks'][0]['comparison']
            self.assertEqual(comparison['selected'], 'hold' if aligned else WRIST)
            self.assertEqual(comparison['nextChoice']['action'], 'hold')

    def test_two_column_replay_proposal_cannot_bypass_simulation_scene_check(self):
        # 2열만으로도 변위는 비교할 수 있지만 모의 제출 경계는 접근의 3열 증거를 요구한다.
        self.setup_cycle()
        pairs = [images(offset=-52), images(offset=-52, shift=1)]
        self.port.render(self.goal, self.port.adjust, pairs)
        out = self.run_cycle()
        self.assertEqual((out['reason'], self.port.submit_count), ('approach_geometry_unverified', 1))
        self.assertNotIn('goalChecks', out)

    def test_no_reference_or_no_room_keeps_gripper_open(self):
        for count, capacity, reason, submitted in [(1, 7, 'correction_held', 1), (2, 6, 'return_path_unavailable', 0)]:
            self.setup_cycle(count=count)
            self.port.capacity = capacity
            out = self.run_cycle()
            self.assertEqual((out['reason'], self.port.submit_count), (reason, submitted))
            self.assertFalse(out['complete'])

    def test_reject_copied_reference_and_mismatched_command(self):
        policy = approach()
        profile = dict(command=command(*ACTIONS[WRIST]))
        sample = dict(label=WRIST, command=profile['command'], before=frames(9), after=frames(2, up=True, seed=4))
        with self.assertRaisesRegex(ValueError, 'duplicate_reference_image'):
            SimulatedCloseGoal(policy, {WRIST: profile}, [dict(sample, setup='a'), dict(sample, setup='b')])
        with self.assertRaisesRegex(ValueError, 'invalid_simulated_reference'):
            SimulatedCloseGoal(policy, {WRIST: profile}, [dict(sample, setup='a', command={})])

    def test_worst_case_winner_cannot_override_one_tied_pair(self):
        self.setup_cycle()
        self.goal = make_goal(partial_support=True)
        self.port.render(self.goal, self.port.adjust, [frames(7)[0], frames(8)[1]])
        out = self.run_cycle()
        self.assertEqual(out['goalChecks'][0]['pairChoices'], [WRIST, 'hold'])
        self.assertEqual(out['goalChecks'][0]['comparison']['nextChoice']['action'], 'hold')
        self.assertEqual((out['reason'], self.port.submit_count), ('correction_vote_disagreement', 1))

    def test_no_correction_vote_injection_stale_or_foreign_images(self):
        for case, reason in [('missing', 'missing_goal_images'), ('foreign', 'goal_image_mismatch'),
                             ('vote', 'unexpected_correction_vote'), ('dissent', 'correction_not_completed'),
                             ('bank', 'unbound_stationary_observation'), ('veto', 'stationary_motion_veto')]:
            with self.subTest(case=case):
                self.setup_cycle()
                w = self.port.adjust
                if case == 'missing':
                    del w['imagePairs']
                elif case == 'foreign':
                    w['imagePairs'].reverse()
                elif case == 'vote':
                    w['pairs'][0]['action'] = WRIST
                elif case == 'bank':
                    w['pairs'][0]['bankSha256'] = '0'*64
                elif case == 'veto':
                    w['pairs'][0]['motionDecision'] = 'cancel'
                else:
                    w['pairs'][0]['lastDissent'][WRIST] = 2.52
                out = self.run_cycle()
                self.assertEqual((out['reason'], self.port.submit_count), (reason, 1))

    def test_active_correction_cancel_or_intervention_prevents_close(self):
        for fault in [dict(motionDecision='cancel'), dict(supervisedMotor=2), dict(unsafeMotionCommandId='other'),
                      dict(activeCommandId='foreign'), dict(lastDissent={WRIST: float('nan')}),
                      dict(lastDissent={WRIST: -1}), dict(policyAction='hold')]:
            with self.subTest(fault=fault):
                self.setup_cycle()
                latest = self.port.latest

                def changed():
                    row = latest()
                    if row['stage'] == 'correction' and row.get('activeCommandId'):
                        return dict(row, **fault)
                    return row

                self.port.latest = changed
                out = self.run_cycle()
                self.assertEqual((out['reason'], self.port.submit_count, self.port.cancel_count),
                                 ('correction_not_completed', 2, 1))
                self.assertFalse(out['complete'])
                self.assertFalse(self.run_cycle()['complete'])
                self.assertEqual(self.port.submit_count, 2)

    def test_active_model_stop_and_controller_review_cancel_without_claiming_completion(self):
        for case, reason, decision in [('aligned', 'visual_preclose', 'planned_stop'),
                                       ('review', 'side_clearance_review', 'planned_stop'),
                                       ('lost', 'visual_dissent_latched', 'cancel')]:
            with self.subTest(case=case):
                self.setup_cycle(winner=ELBOW if case == 'review' else WRIST)
                if case == 'aligned':
                    self.port.running_pair = frames(3, up=True, seed=90)[0]
                elif case == 'review':
                    self.goal.policy.timings[ELBOW] = dict(clearanceReviewMs=310)
                else:
                    self.port.running_pair = (Image.new('RGB', (1920, 1080)), self.port.running_pair[1])
                out = self.run_cycle()
                result = out['actions'][-1]
                last = result['motionFeedback'][-1]
                self.assertEqual((out['reason'], self.port.submit_count), ('correction_not_completed', 2))
                self.assertEqual((last['decision'], last['requestedDecision'], last['reason']),
                                 ('cancel', decision, reason))
                self.assertEqual(last['modelAction'], ELBOW if case == 'review' else 'hold')
                self.assertEqual(result['action']['record']['state'], 'cancelled')
                self.assertTrue(result['cancelConfirmed'])
                if case == 'review':
                    self.assertEqual(result['action']['record']['elapsedMs'], 310)
                self.assertTrue(all(v == 0 for v in self.port.world.speeds.values()))

    def test_review_between_last_poll_and_timeout_and_malformed_limits(self):
        for limit in (475, float('nan'), '300', -1):
            with self.subTest(limit=limit):
                self.setup_cycle(winner=ELBOW)
                self.goal.policy.timings[ELBOW] = dict(clearanceReviewMs=490, alignmentEdgeReviewMs=limit)
                out = self.run_cycle()
                self.assertFalse(out['complete'])
                if limit == 475:
                    record = out['actions'][-1]['action']['record']
                    self.assertEqual((record['state'], record['elapsedMs'], self.port.submit_count), ('cancelled', 475, 2))
                else:
                    self.assertEqual((out['reason'], self.port.submit_count), ('invalid_correction_review', 1))

    def test_running_pair_requires_fresh_sources_even_if_repeated_poll_claims_continue(self):
        for case in ('missing', 'stale', 'forged_vote', 'wrong_hash', 'reused', 'rewritten'):
            with self.subTest(case=case):
                self.setup_cycle()
                if case == 'reused':
                    self.port.running_pair = self.port.adjust['imagePairs'][0]
                latest = self.port.latest
                polls = 0

                def changed():
                    nonlocal polls
                    row = latest()
                    if row['stage'] == 'correction' and row.get('activeCommandId'):
                        polls += 1
                        if case == 'missing':
                            del row['imagePair']
                        elif case == 'stale':
                            row['nearClock'] = dict(row['nearClock'], sourceEarliest=row['activeAcknowledgedAt'])
                        elif case == 'forged_vote':
                            row.update(action=WRIST, modelAction=WRIST, motionDecision='continue')
                        elif case == 'wrong_hash':
                            row['sideSha256'] = 'a'*64
                        elif case == 'rewritten' and polls > 1:
                            row['decidedAt'] += .001
                    return row

                self.port.latest = changed
                out = self.run_cycle()
                self.assertEqual((out['reason'], self.port.submit_count, self.port.cancel_count),
                                 ('correction_not_completed', 2, 1))

    def test_good_prediction_cannot_replace_fresh_settled_agreeing_observations(self):
        for case, reason in [('miss', 'correction_goal_not_met'), ('reused', 'reused_goal_image'),
                             ('missing', 'missing_goal_images'), ('no_progress', 'correction_motion_unverified'),
                             ('reversed', 'correction_feedback_rejected'), ('early', 'correction_not_settled'),
                             ('close_hold', 'fresh_agreeing_model_votes_required'), ('empty', 'invalid_simulated_image')]:
            with self.subTest(case=case):
                self.setup_cycle()
                w = self.port.start
                if case == 'miss':
                    self.port.render(self.goal, w, frames(7, up=True, seed=8))
                elif case == 'reused':
                    self.port.render(self.goal, w, self.port.adjust['imagePairs'])
                elif case == 'missing':
                    del w['imagePairs']
                elif case == 'empty':
                    w['imagePairs'][0] = (w['imagePairs'][0][0], Image.new('RGB', (0, 0)))
                elif case == 'no_progress':
                    self.port.render(self.goal, w, frames(2, seed=8))
                elif case == 'reversed':
                    pairs = frames(2, up=True, seed=8)
                    for _, near in pairs:
                        near.paste(near.crop((140, 94, 180, 160)), (140, 98))
                    self.port.render(self.goal, w, pairs)
                elif case == 'early':
                    row = w['pairs'][0]
                    for clock in ('extClock', 'nearClock'):
                        row[clock].update(sourceEarliest=3.85, sourceLatest=3.87)
                    row['jawBinding'] = _jaw_binding(row)
                else:
                    w['pairs'][0]['modelAction'] = 'hold'
                out = self.run_cycle()
                self.assertEqual((out['reason'], self.port.submit_count), (reason, 2))
                if case == 'miss':
                    choice = out['goalChecks'][-1]['comparison']['nextChoice']
                    self.assertEqual((choice['action'], choice['reason']), ('hold', 'correction_budget_spent'))
                self.assertFalse(out['sameEpisodeSimulationComplete'])

    def test_no_completion_with_foreign_parent_or_changed_output(self):
        for stage, fault, count in [('correction', 'parent', 2), ('correction', 'output', 2), ('retreat', 'output', 7)]:
            with self.subTest(stage=stage, fault=fault):
                self.setup_cycle()
                settle = self.port.settle

                def changed(name, result):
                    window = settle(name, result)
                    if name == stage:
                        if fault == 'parent':
                            window['pairs'][0]['previousCommandId'] = 'other'
                        else:
                            self.port.entries[-1]['pwm'] = 1
                    return window

                self.port.settle = changed
                out = self.run_cycle()
                self.assertFalse(out['complete'])
                self.assertEqual(self.port.submit_count, count)
                self.assertEqual(out['reason'], 'unbound_stationary_observation' if fault == 'parent'
                                 else 'unexpected_simulation_output')
