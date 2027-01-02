"""측면 한 열에서 시작해 모의 보정 한 번과 닫기 재심사를 같은 원장으로 연결한다."""
from pathlib import Path
import tempfile
import unittest

from PIL import Image

from learning.action_execution import BoundedActionExecutor
from learning.dual_view_policy import ACTIONS, Catalog
from learning.postclose_cycle import LABELS, _jaw_binding
from learning.postclose_simulation import simulate_full_cycle
from learning.simulated_close_goal import SimulatedCloseGoal
from tests.test_close_goal import ELBOW, WRIST
from tests.test_close_observation import approach, images
from tests.test_closed_gripper_perception import near_image
from tests.test_corrected_cycle import CorrectionFixture
from tests.test_dual_view_policy import command
from tests.test_postclose_cycle import PROFILES, set_jaws
from tests.test_side_visibility import recovered


def frames(seed, *, shift=0, offset=-53, raised=False, gap=144):
    build = recovered if raised else images
    near = near_image(left=160-gap//2+shift, right=160+gap//2+shift, end=112)
    pairs = [(build(offset=offset)[0], Image.fromarray(near[:, :, ::-1])) for _ in range(2)]
    for i, pair in enumerate(pairs):
        for image in pair:
            image.putpixel((0, 0), (seed+i, 0, 0))
    return pairs


def goal(outcomes, *, competitor=False, **change):
    p = approach()
    p.center_band = 2.
    p.goals[0]['point'] = [.48, .375, .09, .1326]
    p.responses[WRIST].update(delta=[-4, -4, 0, -3, -.25], progressChannels=[1, 3])
    cmd = command(*ACTIONS[WRIST])
    profiles = {WRIST: dict(command=cmd)}
    if competitor:
        profiles[ELBOW] = dict(command=command(*ACTIONS[ELBOW]))
        p.responses[ELBOW].update(delta=[-1, -10, 0, -1, 0], progressChannels=[1, 3])
    examples = []
    for i, target in enumerate(outcomes):
        item = dict(setup=str(i), label=WRIST, command=cmd, mode='visibility', shoulderDeg=200.,
                    before=frames(20+4*i, shift=3), after=frames(22+4*i, offset=target, raised=True))
        if i == 0:
            item.update(change)
        examples.append(item)
    return SimulatedCloseGoal(p, profiles, examples)


class VisibilityCycleTest(unittest.TestCase):
    def cycle(self, outcomes=(-49, -49), *, edge=-53, end=-49, reuse=False, running_gap=146):
        model = goal(outcomes)
        port = CorrectionFixture(model)
        for row in port.initial['pairs']:
            set_jaws(row, 144, top=80)
            row['jawEvidence'].update(sideOverlapDepthPx=None, sideDistalDepthPx=None)
            row['jawBinding'] = _jaw_binding(row)
        port.render(model, port.adjust, frames(0, offset=edge))
        # 운동 중 폭이 2px 커진 영상은 기존 목표 영역 밖이다. 영역 안이면 즉시 제동해야 한다.
        port.running_pair = frames(80, gap=running_gap)[0]
        port.render(model, port.start, frames(22 if reuse else 4, offset=end, raised=True))
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        catalog = Catalog({**PROFILES, **model.profiles})
        executor = BoundedActionExecutor(Path(tmp.name)/'journal.db', port, catalog, clock=port)
        self.addCleanup(executor.close)
        out = simulate_full_cycle(PROFILES, port.initial, executor, port, goal=model)
        self.assertFalse(out['controlEligible'] or out['loadTransferVerified'])
        self.assertTrue(all(v == 0 for v in port.world.speeds.values()))
        return [a['actionLabel'] for a in out['actions']], out

    def test_one_edge_recovery_requires_new_projection_before_close(self):
        labels, out = self.cycle()
        self.assertTrue(out['sameEpisodeSimulationComplete'], (labels, out['stage'], out['reason']))
        self.assertEqual(labels, ['shoulder/down', WRIST, *LABELS])
        before, after = out['goalChecks']
        self.assertEqual(before['state'], 'hold')
        self.assertEqual(before['comparison']['nextChoice']['reason'], 'simulate_visibility_recovery')
        self.assertEqual(before['pairChoices'], [WRIST, WRIST])
        self.assertEqual(after['comparison']['nextChoice']['action'], 'review_close')

    def test_missing_weak_or_contradictory_support_stays_at_approach(self):
        labels, out = self.cycle(())
        self.assertEqual((labels, out['reason']), (['shoulder/down'], 'approach_geometry_unverified'))
        self.assertNotIn('goalChecks', out)
        for outcomes in ((-49,), (-49, -49, -53)):
            with self.subTest(outcomes=outcomes):
                labels, out = self.cycle(outcomes)
                self.assertEqual((labels, out['reason']), (['shoulder/down'], 'recovery_held'))
                self.assertEqual(sum(out['goalChecks'][0]['visibilityComparison']['suppliedOutcomes']
                                     .get(WRIST, {}).values()), len(outcomes))

    def test_no_edge_no_recovery_and_no_reuse_of_reference_at_stop(self):
        labels, out = self.cycle(edge=-54)
        self.assertEqual((labels, out['reason']), (['shoulder/down'], 'recovery_held'))
        for options, reason in ((dict(end=-53), 'approach_geometry_unverified'),
                                (dict(end=-51), 'correction_side_progress_unverified'),
                                (dict(reuse=True), 'reused_goal_image'),
                                (dict(running_gap=144), 'correction_not_completed')):
            labels, out = self.cycle(**options)
            self.assertEqual(labels, ['shoulder/down', WRIST])
            self.assertEqual(out['reason'], reason)
            self.assertFalse(out['complete'])

    def test_unselected_reference_or_duplicate_setup_is_rejected(self):
        for change in (dict(before=frames(60)), dict(setup='1'), dict(shoulderDeg=None), dict(competitor=True)):
            with self.assertRaisesRegex(ValueError, 'invalid_visibility_admission|invalid_simulated_reference'):
                goal([-49, -49], **change)
