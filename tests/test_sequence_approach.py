"""V2 영상 결정과 출력 OFF 뒤 재관측을 가상 시계로 연결한다."""
import hashlib
import json
from pathlib import Path
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
import numpy as np
from PIL import Image

from learning.dual_view_capture import effective_vote, load_policy
from learning.dual_view_policy import Catalog, GripperDispatchGate, VisualControl, _VisualStep, run_actions
from learning.open_side_approach import LEGACY_SIDE_VIEW, _lower_jaw_face, _sloping_jaw, observe_open_side
from learning.sequence_approach import SequenceApproachPolicy, observed_progress, stable_pair
from tests.test_action_execution import FakeClock
from tests.test_forearm_cross_check import approach_frame
from tests.test_dual_view_policy import command, pair
from tests.test_relative_response_policy import artifact, features


def scene(**kw):
    return dict(features(**kw), sideBox=[760, 640, 60, 180])


def profiles():
    return {k: dict(command=dict(command(m, s), pwm=178*s, durationMs=1200))
            for k, m, s in [('wrist/down', 2, -1), ('base/right', 5, -1), ('base/left', 5, 1)]}


def policy():
    return SequenceApproachPolicy(artifact(), approach_evaluation='close_coordinates')


class DirectionTest(unittest.TestCase):
    def test_same_distal_ambiguity_blocks_lateral_selection_and_motion_across_policies(self):
        from learning.visual_servo import VisualServo
        from tests.test_closed_gripper_perception import near_image
        from tests.test_open_side_approach import scene as side_image
        from tests.test_relative_response_policy import fixture

        data = artifact()
        a, b = VisualSequenceTest.near(18, 0, -4.5), VisualSequenceTest.near(21, 11, -5.2)
        data['closeGoals'].append(dict(profile='observed_deep', point=[.5, .28, -.02, .24], source='deep'))
        data['descentResponses'] = [dict(source='sample', before=[a, a], after=[b, b])]
        servo = VisualServo(data, approach_evaluation='close_coordinates')
        servo.timings = {'shoulder/down': dict(visualServo=True)}
        near = Image.fromarray(near_image(left=90, right=210, end=110)[:, :, ::-1])
        for model in (fixture(), policy(), servo):
            for top in (512, 594):
                frame = side_image(747, top, 186)
                start = model.observe(Image.fromarray(frame), near)
                self.assertEqual(start['distalDepth'], [-21]*3 if top == 512 else None)
                self.assertEqual(model.decide(start)['action'], 'base/right')
                active = dict(label='base/right', startFeatures=start)
                for case in ('threshold', 'clipped', 'reentry', 'below_window'):
                    with self.subTest(model=type(model).__name__, top=top, case=case):
                        image = frame.copy()
                        if case in ('reentry', 'below_window'):
                            end = top + (16 if case == 'reentry' else 153)
                            image[490:end, 880:890] = 38
                            image[end-6:end, 800:890] = 38
                        else:
                            end = top+16 if case == 'threshold' else top+135
                            image[490:end, 800:807] = 78 if case == 'threshold' else 38
                        observed = model.observe(Image.fromarray(image), near)
                        self.assertEqual(model.decide(observed)['action'], 'hold')
                        self.assertEqual(model.decide(observed, active_action=active)['action'], 'hold')
                        self.assertEqual(model.decide(start, active_action=dict(active, startFeatures=observed))['action'],
                                         'hold')

    def test_tracking_change_is_not_a_stable_scene_or_motion(self):
        p = policy()
        start = dict(scene(), sideTracking='paired_markers')
        other = dict(start, sideTracking='single_marker_wrist_contour')
        active = dict(label='wrist/down', startFeatures=start)
        self.assertEqual(p.decide(start, active_action=active)['motionDecision'], 'continue')
        self.assertFalse(stable_pair(dict(features=start), dict(features=other)))
        self.assertFalse(observed_progress(start, dict(other, sy=-110), 'wrist/down'))
        for first in (scene(), other):
            a = dict(pair('wrist/down', 1.1, 1), features=first)
            b = dict(pair('wrist/down', 1.2, 2), features=start)
            self.assertFalse(VisualControl._independent(a, b))
            self.assertFalse(VisualControl._independent(dict(a, features=start), dict(b, features=first)))
        vote = p.decide(other, active_action=active)
        self.assertEqual((vote['action'], vote['reason']), ('hold', 'visual_motion_context_changed'))

    def test_off_pair_requires_nonoverlapping_source_intervals_in_each_view(self):
        label = 'wrist/down'
        a = pair(label, 1.01, 1)
        b = dict(pair(label, 1.10, 2), previousPair=a)
        control = VisualControl(lambda: b, .69, .69, clock=lambda: 1.25)
        for view in ('extClock', 'nearClock'):
            for end in (1.10, 1.12):
                first = dict(a, **{view: dict(a[view], sourceLatest=end, availableAt=end)})
                b['previousPair'] = first
                self.assertIsNone(control.admission(b, 1.))
                with self.assertRaisesRegex(ValueError, 'visual_start_changed'):
                    control.dispatch_admission(label, 1., lambda: None)
            first[view].update(sourceLatest=1.09)
            self.assertTrue(control.admission(b, 1.))

    def test_first_vote_expires_during_final_off_check(self):
        for case in ('fresh', 'changed', 'dissent', 'unstable', 'timeout', 'pose'):
            with self.subTest(case=case):
                clock = FakeClock()
                start, label = clock.monotonic(), 'wrist/up'
                gate = GripperDispatchGate(threading.Event(), threading.Event(),
                    paused_at=SimpleNamespace(value=0.), refreshing=threading.Event())

                def frame(stamp, index):
                    return dict(pair(label, start+stamp, index), features=scene(), candidateVerifiedOffAt=start)

                # At the final OFF request the older pair has 22 ms left.
                old = dict(frame(.758, 2), previousPair=frame(.332, 1))
                new = dict(frame(1.35, 4), previousPair=frame(1.17, 3))
                if case == 'unstable':
                    old['features'] = scene(sx=40)
                if case == 'dissent':
                    new['lastDissent'][label] = start+1.1

                def latest():
                    if not gate.requested.is_set():
                        gate.paused.clear()
                    if clock.now < start+.999:
                        return None
                    if clock.now < start+1.5 or case == 'timeout':
                        if case == 'changed' and gate.paused.is_set():
                            return dict(old, nearFrameId='other')
                        return old
                    return new

                def pose():
                    if gate.requested.is_set():
                        gate.paused_at.value = clock.now
                        gate.paused.set()
                        clock.sleep(.044)
                        if case == 'pose':
                            raise ValueError('pose_or_profile_changed')
                    return 210., clock.now

                control = VisualControl(latest, .69, .69, clock=clock.monotonic, dispatch_reserve=.4)
                catalog = SimpleNamespace(sequence_v2=True, request=lambda *args: {}, eligible_at=lambda a: [label])
                step = _VisualStep(control,catalog,pose,clock.sleep,Mock(),None,gate,None,False,True,True,False,None)
                step.previous, step.admission, step.selected_scene = None, (), frame(-.1, 0)
                step.label, step.boot, step.cid = label, 1, 'reserved'
                if case == 'fresh':
                    step._refresh({})
                    dropped, = step.timing['dispatchRefresh']['expiredAfterPose']
                    self.assertAlmostEqual(dropped['offConfirmedAt'], start+1.044)
                    self.assertEqual(step.admission, (new['previousPair'], new))
                    self.assertGreaterEqual(step.timing['dispatchVisualRemainingMs'], 400)
                    self.assertEqual(len(step.pose_checks), 3)
                else:
                    reason = dict(changed='dispatch_observation_expired', dissent='model_choice_changed',
                                  unstable='scene_unstable', timeout='fresh_pair_timeout', pose='pose_or_profile')
                    with self.assertRaisesRegex(ValueError, reason[case]):
                        step._refresh({})
                    self.assertIsNone(step.admission)
                self.assertLess(clock.now-start, 3.021)
                self.assertFalse(gate.refreshing.is_set())

    def test_profile_binding_for_new_output_and_old_direction(self):
        model = artifact()
        commands = profiles()
        for label, p in commands.items():
            model['responses'][label]['command'] = dict(p['command'], pwm=90*(1 if label == 'base/left' else -1),
                                                       durationMs=550)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'reference.json'
            path.write_text(json.dumps(model))
            plan = dict(controllerProfile='dual_view_sequence_v2', profiles=commands,
                        external=dict(viewConfigurationId=LEGACY_SIDE_VIEW),
                        responsePolicy=dict(artifact=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                                            approachEvaluation='close_coordinates'))
            self.assertIsInstance(load_policy(plan), SequenceApproachPolicy)
            with self.assertRaisesRegex(ValueError, 'response_profile_mismatch'):
                load_policy(dict(plan, controllerProfile='dual_view_sequence_v1'))
            commands['wrist/down']['command']['pwm'] = 178
            with self.assertRaisesRegex(ValueError, 'motor_direction_mismatch'):
                load_policy(plan)
            commands['gripper/close'] = dict(command=command(1, -1))
            with self.assertRaisesRegex(ValueError, 'approach_only'):
                load_policy(plan)

    def test_learned_direction_is_invariant_to_demonstrated_distance(self):
        for scale in (.05, 1., 14.):
            p = policy()
            r = p.responses['wrist/down']
            r['delta'] = [scale*x for x in r['delta']]
            start = scene()
            ctx = dict(label='wrist/down', startFeatures=start)
            self.assertEqual(p.decide(start)['action'], 'wrist/down')
            # A complete short demonstration does not imply this longer approach is done.
            continuing = p.decide(scene(sy=-96, ny=-8), active_action=ctx)
            self.assertEqual(continuing['motionDecision'], 'continue')
            self.assertNotIn('directionScores', continuing)
            stop = p.decide(scene(sy=-20, ny=10), active_action=ctx)
            self.assertEqual((stop['motionDecision'], stop['reason']), ('planned_stop', 'visual_waypoint'))
            self.assertEqual(stop['measuredDeltaPx'][1], 100.)
            self.assertEqual(stop['residualPx'][1], 40.)

    def test_only_identical_forearm_results_with_distal_mark_can_resolve_duplicates(self):
        rgb = approach_frame()
        rgb[890:] = 238
        cv2.circle(rgb, (1372, 451), 15, (85, 150, 97), -1)
        with self.assertRaisesRegex(ValueError, 'side_forearm_pair'):
            observe_open_side(rgb, view_id=LEGACY_SIDE_VIEW)
        def checked():
            return observe_open_side(rgb, view_id=LEGACY_SIDE_VIEW, check_repeated_tip=True)
        self.assertEqual(checked()['toolPoint'], [852,635.5])
        with patch('learning.open_side_approach._paired_marker_tip', side_effect=[(852,635.5), (853,635.5)]):
            with self.assertRaisesRegex(ValueError, 'disagree'):
                checked()
        rgb[620:652, 880:901] = 38
        with self.assertRaisesRegex(ValueError, 'distal_mark'):
            checked()

    def green_edge_frame(self):
        rgb = approach_frame()
        rgb[890:] = 238
        rgb[:600, :-87] = rgb[:600, 87:].copy()
        rgb[481:483, 1221:1265] = (85, 150, 97)
        rgb[620:652, 1000:1100] = 38
        cv2.ellipse(rgb, (1020, 635), (15, 8), 0, 0, 360, (141, 87, 121), -1)

        return rgb

    def test_green_edge_slope_requires_original_mark_and_solid_path_to_wrist(self):
        rgb = self.green_edge_frame()
        rgb[620:652, 852:872] = 238
        for x in range(20):
            rgb[max(620, 635-x):(637 if x < 4 else 642+x//2), 852+x] = 38

        def checked(image):
            return observe_open_side(image, view_id=LEGACY_SIDE_VIEW, check_repeated_tip=True)

        with self.assertRaisesRegex(ValueError, 'jaw_contour'):
            observe_open_side(rgb, view_id=LEGACY_SIDE_VIEW)
        self.assertEqual(checked(rgb)['toolPoint'], [852, 635.0])
        self.assertEqual(checked(rgb)['trackingMode'], 'green_core_tip_cross_checked')
        for x in (864, 910):
            with self.subTest(bridge=x):
                wire = rgb.copy()
                wire[620:652, x:x+3] = 238
                wire[635, x:x+3] = 38
                with self.assertRaisesRegex(ValueError, 'edge_too_thin'):
                    checked(wire)
        # 앞쪽 열이 두꺼운 경사면도 손목 검사에서 빠지면 안 된다.
        thick = rgb.copy()
        thick[637:640, 852:856] = 38
        self.assertEqual(checked(thick)['toolPoint'], [852, 636.0])
        thick[620:652, 904:985] = 238
        thick[635, 904:985] = 38
        with self.assertRaisesRegex(ValueError, 'edge_too_thin'):
            checked(thick)
        thick[628, 862] = 238  # 윗면이 끊겨도 손목 검사를 건너뛰지 않는다.
        with self.assertRaisesRegex(ValueError, 'edge_too_thin'):
            checked(thick)
        rgb[620:652, 880:901] = 38
        with self.assertRaisesRegex(ValueError, 'distal_mark'):
            checked(rgb)

    def test_green_edge_requires_same_original_core_and_marked_wrist_tip(self):
        rgb = self.green_edge_frame()

        def checked():
            return observe_open_side(rgb, view_id=LEGACY_SIDE_VIEW, check_repeated_tip=True)

        with self.assertRaisesRegex(ValueError, 'jaw_contour'):
            observe_open_side(rgb, view_id=LEGACY_SIDE_VIEW)
        self.assertEqual(checked()['trackingMode'], 'green_core_tip_cross_checked')
        self.assertEqual(checked()['toolPoint'], [852, 635.5])
        with patch('learning.open_side_approach._single_marker_tip', return_value=(853, 635.5)):
            with self.assertRaisesRegex(ValueError, 'disagree'):
                checked()
        rgb[680:712, 852:1110] = 38
        with self.assertRaisesRegex(ValueError, 'jaw_contour'):
            checked()
        rgb[680:712, 852:1110] = 238
        rgb[620:652, 880:901] = 38
        with self.assertRaisesRegex(ValueError, 'distal_mark'):
            checked()

    def test_v2_sloped_jaw_requires_solid_edge_inner_and_mark(self):
        rgb = approach_frame()
        rgb[890:] = 238
        cv2.circle(rgb, (1372, 451), 15, (85, 150, 97), -1)
        # 끝 4열은 2, 3, 4, 5행만 보이고 윗변을 따라 안쪽으로 두꺼워진다.
        rgb[620:652,852:872] = 238
        for x in range(20):
            rgb[max(620,635-x):(637 if x < 4 else 642+x//2),852+x] = 38

        def checked(image):
            return observe_open_side(image, view_id=LEGACY_SIDE_VIEW, check_repeated_tip=True)

        self.assertEqual(checked(rgb)['toolPoint'], [852,635.0])
        with self.assertRaisesRegex(ValueError, 'side_forearm_pair'):
            observe_open_side(rgb, view_id=LEGACY_SIDE_VIEW)
        # 경사면과 안쪽 블록을 한 행짜리 배선으로만 연결해도 같은 성분이 된다.
        bridge = rgb.copy()
        bridge[620:652,864:867] = 238
        bridge[635,864:867] = 38
        with self.assertRaisesRegex(ValueError, 'side_jaw_edge_too_thin'):
            checked(bridge)
        vertical = rgb.copy()
        vertical[634:652, 862] = 238
        vertical[620:635, 864:867] = 238
        with self.assertRaisesRegex(ValueError, 'side_jaw_edge_too_thin'):
            checked(vertical)
        split = rgb.copy()
        split[636:652, 860] = 238
        split[635:637, 861:863] = 238
        split[620:635, 864:867] = 238
        with self.assertRaisesRegex(ValueError, 'side_jaw_edge_too_thin'):
            checked(split)
        for name, region in [('wire', (slice(632,642),slice(856,859))),
                             ('interior', (slice(634,636),slice(864,872))),
                             ('marker', (slice(620,652),slice(880,901)))]:
            with self.subTest(name=name):
                changed = rgb.copy()
                changed[region] = 38 if name == 'marker' else 238
                with self.assertRaisesRegex(ValueError, 'distal_mark' if name == 'marker' else 'edge_too_thin'):
                    checked(changed)

    def test_v2_steeper_last_column_requires_connected_face_and_wrist(self):
        rgb = approach_frame()
        rgb[890:] = 238
        cv2.circle(rgb, (1372, 451), 15, (85, 150, 97), -1)
        # 12번째 열만 45° 기준보다 두 행 위에 있고 중간에 밝은 홈이 있다.
        rgb[620:652, 852:872] = 238
        for x in range(20):
            top = max(0, 14-x-int(x >= 4)-int(x >= 11))
            bottom = (14, 15, 18, 19)[x] if x < 4 else min(30, 19+x)
            rgb[620+top:621+bottom, 852+x] = 38
            if x >= 6:
                rgb[644-x, 852+x] = 238

        def checked(image):
            return observe_open_side(image, view_id=LEGACY_SIDE_VIEW, check_repeated_tip=True)

        self.assertEqual(checked(rgb)['toolPoint'], [852, 635.0])
        with self.assertRaisesRegex(ValueError, 'side_forearm_pair'):
            observe_open_side(rgb, view_id=LEGACY_SIDE_VIEW)
        for x, y in ((10, 2), (11, 0)):
            changed = rgb.copy()
            changed[620+y, 852+x] = 38
            with self.assertRaisesRegex(ValueError, 'edge_too_thin'):
                checked(changed)
        for x in (5, 12, 22, 55):
            wire = rgb.copy()
            wire[620:652, 852+x] = 238
            wire[634, 852+x] = 38
            with self.assertRaisesRegex(ValueError, 'edge_too_thin'):
                checked(wire)
        rgb[620:652, 880:901] = 38
        with self.assertRaisesRegex(ValueError, 'distal_mark'):
            checked(rgb)

    @staticmethod
    def lower_face_frame():
        rgb = approach_frame()
        rgb[890:] = 238
        cv2.circle(rgb, (1372, 451), 15, (85, 150, 97), -1)
        # 첫 5열의 두께는 2·5·8·10·12행이다. 윗면에 밝은 홈이 나 있다.
        rgb[620:652, 852:872] = 238
        for x in range(20):
            top = max(0, min(13, 14-x))
            bottom = (14, 17)[x] if x < 2 else min(30, 17+x)
            rgb[620+top:621+bottom, 852+x] = 38
            if 5 <= x <= 14:
                rgb[622+top:624+top, 852+x] = 238
        return rgb

    def test_v2_green_core_recovers_only_one_supported_pair_and_the_same_lower_face(self):
        rgb = self.lower_face_frame()
        rgb[420:470, 1350:1400] = 238
        for x, y in ((1244, 513), (1308, 482)):
            rgb[y, x:x+56] = (85, 150, 97)

        def checked(image):
            return observe_open_side(image, view_id=LEGACY_SIDE_VIEW, check_repeated_tip=True)

        with self.assertRaisesRegex(ValueError, 'side_single_marker'):
            observe_open_side(rgb, view_id=LEGACY_SIDE_VIEW)
        self.assertEqual(checked(rgb)['toolPoint'], [852, 635.0])
        # 손목 기준 색 범위에 들지 않는 두 번째 표식을 임의의 다른 점으로 대체하지 않는다.
        mismatched = rgb.copy()
        cv2.circle(mismatched, (1308, 482), 15, (47, 150, 53), -1)
        with self.assertRaisesRegex(ValueError, 'core_unverified'):
            checked(mismatched)
        clipped = rgb.copy()
        clipped[:513, 1244] = (85, 150, 97)
        with self.assertRaisesRegex(ValueError, 'marker_clipped'):
            checked(clipped)
        bridge = rgb.copy()
        bridge[620:652, 874] = 238
        bridge[634, 874] = 38
        with self.assertRaisesRegex(ValueError, 'edge_too_thin'):
            checked(bridge)
        # 표식 창 이후 손목까지 별개 물체가 가는 배선으로만 이어져 있다.
        for thickness in (1, 5):
            wire = rgb.copy()
            wire[620:652, 904:1020] = 238
            wire[634:634+thickness, 904:1020] = 38
            with self.assertRaisesRegex(ValueError, 'edge_too_thin'):
                checked(wire)
        # 원본에만 세 번째 후보가 있어도 원본의 두 창이 모두 같은 턱을 읽어야 한다.
        for x, y in ((1244, 513), (1308, 482)):
            rgb[y, x+46:x+56] = 238
        rgb[442:462:4, 1362:1382] = (85, 150, 97)
        self.assertEqual(checked(rgb)['trackingMode'], 'repeated_tip_cross_checked')
        with patch('learning.open_side_approach._paired_marker_tip',
                   side_effect=[(852,635.0), (852,635.0), (851,635.0)]):
            with self.assertRaisesRegex(ValueError, 'disagree'):
                checked(rgb)
        cv2.circle(rgb, (1372, 451), 15, (85, 150, 97), -1)
        rgb[451, 1372:1418] = (85, 150, 97)
        with self.assertRaisesRegex(ValueError, 'core_unverified'):
            checked(rgb)

    def test_v2_lower_face_must_connect_past_the_mark_without_a_wire(self):
        rgb = self.lower_face_frame()

        def checked(image):
            return observe_open_side(image, view_id=LEGACY_SIDE_VIEW, check_repeated_tip=True)

        self.assertEqual(checked(rgb)['toolPoint'], [852, 635.0])
        component = rgb[607:664, 852:904].max(axis=2) < 90
        self.assertIsNotNone(_lower_jaw_face(component, 0, 28))
        for clipped in (component[:-1], component[:, :-1]):
            self.assertIsNone(_lower_jaw_face(clipped, 0, 28))
        split = rgb.copy()
        split[643, 861] = 238
        with self.assertRaisesRegex(ValueError, 'edge_too_thin'):
            checked(split)
        speck = rgb.copy()
        speck[640, 861] = 91
        self.assertEqual(checked(speck)['toolPoint'], [852, 635.0])
        for value, count in ((238, 1), (91, 2)):
            speck[640, 861:861+count] = value
            with self.assertRaisesRegex(ValueError, 'edge_too_thin'):
                checked(speck)
        for x in (0, 1, 4, 6, 12, 22, 46):
            with self.subTest(x=x):
                bridge = rgb.copy()
                bridge[620:652, 852+x] = 238
                bridge[634, 852+x] = 38
                with self.assertRaisesRegex(ValueError, 'edge_too_thin'):
                    checked(bridge)
        # 굵은 면이 표식 위로만 지나가고 실제 표식은 1px 선으로만 연결된다.
        bypass = rgb.copy()
        bypass[626:652, 877:879] = 238
        bypass[626:628, 877:905] = 238
        bypass[620:628, 903:905] = 238
        bypass[634, 877:879] = 38
        with self.assertRaisesRegex(ValueError, 'distal_mark'):
            checked(bypass)
        rgb[620:652, 880:901] = 38
        with self.assertRaisesRegex(ValueError, 'distal_mark'):
            checked(rgb)

    def test_sloped_surface_groove_must_end_inside_jaw_window(self):
        y, x = np.indices((160, 100))
        # 밝은 대각선 홈이 표식 창 밖까지 이어지고, 그 위에서만 두 면이 연결된다.
        jaw = (y >= 99-x) & (y <= 102+x) & (y <= 120)
        for length, expected in ((68, True), (95, False)):
            split = jaw & ~((x+y == 108) & (x < length))
            self.assertEqual(bool(_sloping_jaw(split, 0, 100)), expected)

    def test_prism_box_jitter_does_not_confirm_arm_progress(self):
        start = scene(sy=-70)
        jitter = dict(start, sideBox=[760,637,60,183], sy=-67)
        self.assertFalse(observed_progress(start, jitter, 'wrist/down'))
        self.assertTrue(observed_progress(start, dict(start,sy=-66), 'wrist/down'))
        ctx = dict(label='wrist/down', startFeatures=start)
        reversed_tip = dict(start, sideBox=[760,637,60,183])
        self.assertEqual(policy().decide(reversed_tip, active_action=ctx)['reason'], 'visual_motion_reversed')

    def test_retreat_before_centering(self):
        p = policy()
        p.responses['elbow/up'].update(delta=[-4,-17,-1,-4,0], progressChannels=[1,3])
        start = scene(sx=43, sy=30, nx=15, ny=42)
        self.assertEqual(p.decide(start, eligible=['base/right'])['action'], 'hold')
        vote = p.decide(start)
        self.assertEqual((vote['action'],vote['reason']), ('elbow/up','clear_before_centering'))
        ctx = dict(label='elbow/up', startFeatures=start)
        raised = dict(start, sy=-16, ny=32)
        self.assertEqual(p.decide(raised, active_action=ctx)['motionDecision'], 'continue')
        clear = dict(raised, sy=-40, distalDepth=[-20]*3)
        missing = dict(clear, distalDepth=None)
        self.assertEqual(p.decide(missing, active_action=ctx)['action'], 'hold')
        self.assertEqual(p.decide(missing)['action'], 'hold')
        self.assertEqual(p.decide(clear, active_action=ctx)['motionDecision'], 'planned_stop')
        self.assertEqual(p.decide(clear)['action'], 'base/right')
        self.assertEqual(p.decide(dict(clear, distalDepth=[1,2,3]))['action'], 'hold')

    def test_shoulder_early_stop_waits_then_requires_angle_and_new_pairs(self):
        for angle in (219., 220.1, 219.9):
            clock = FakeClock()
            start = scene()
            menu = Catalog(profiles())
            menu.sequence_v2 = True
            def pose():
                self.assertGreaterEqual(clock.now, 101.2)
                return angle, clock.now
            def publish(labels, at):
                nonlocal latest
                def vote(n):
                    clock.sleep(.12)
                    return dict(pair('wrist/down', clock.now, n), candidateVerifiedOffAt=at,
                                features=scene(sy=-100), unsafeMotionCommandId=None)
                first = vote(1)
                latest = dict(vote(2), previousPair=first)
            latest = None
            control = VisualControl(lambda:latest, .69, .69, clock=clock.monotonic)
            step = _VisualStep(control, menu, pose, clock.sleep, publish, Mock(), None, None,
                               False,False,False,False,None)
            prior = dict(off=100., label='shoulder/down', commandId='m4', start=start, angle=220.)
            self.assertEqual(step.select(prior, set(), None), None if angle == 219. else 'shoulder_progress_unverified')

    def test_unsafe_motion_is_never_planned(self):
        p = policy()
        for f in (scene(sy=-125), scene(ny=-22), scene(sy=90), scene(sy=4, nx=18), scene(gap=90),
                  dict(scene(), leftMargin=0), dict(scene(), sideBox=[775, 640, 60, 180])):
            with self.subTest(f=f):
                vote = p.decide(f, active_action=dict(label='wrist/down', startFeatures=scene()))
                self.assertEqual(vote['action'], 'hold')
                self.assertNotEqual(vote.get('motionDecision'), 'planned_stop')

    def test_coordinate_match_needs_registered_depth_and_extent(self):
        p = policy()
        f = scene(sx=6, sy=32, nx=0, ny=18)
        self.assertNotEqual(p.decide(f)['reason'], 'preclose_ready')
        matched = dict(f, distalDepth=[55,55,55])
        self.assertEqual(p.decide(matched)['reason'], 'preclose_ready')
        self.assertEqual(p.decide(matched)['action'], 'hold')
        self.assertNotEqual(p.decide(dict(matched, sx=800))['reason'], 'preclose_ready')

    def test_active_vote_must_be_owned_fresh_and_not_hide_an_unsafe_hold(self):
        clock = FakeClock()
        admission = pair('wrist/down', 99.9, 1)
        ack = 100.
        now = dict(pair('hold', 100.1, 2), motionDecision='planned_stop', reason='visual_waypoint',
                   activeCommandId='cid', activeAcknowledgedAt=ack, decidedAt=100.2)
        clock.now = 100.2
        for changes, expected in [({}, 'planned_stop'), ({'activeCommandId':'other'}, 'cancel'),
                                  ({'activeAcknowledgedAt':101}, 'cancel'), ({'fault':True}, 'cancel'),
                                  ({'reason':'lost'}, 'cancel'), ({'lastUnsafeHold':100.01}, 'cancel')]:
            vote = now.copy()
            effective_vote(vote, {}, .69, .69, stops={}, sequence_v2=True)
            vote.update(changes)
            control = VisualControl(lambda: vote, .69, .69, clock=clock.monotonic)
            feedback = control.feedback('wrist/down', 99., admitted_pair=admission, sequence_v2=True)
            self.assertEqual(feedback({'commandId':'cid'}, ack), expected)
        clock.now = 100.61
        self.assertEqual(feedback({'commandId':'cid'}, ack), 'cancel')


class VisualSequenceTest(unittest.TestCase):
    """The executor is simulated. Real selection, admission, latching and output traversal run."""

    def run_sequence(self, scenario, *, capture_deadline=None):
        self.scenario = scenario
        self.clock, self.policy, self.rows = FakeClock(), policy(), []
        self.frames, self.dissent, self.stops = [], {}, {}
        self.menu = Catalog(profiles())
        self.menu.sequence_v2 = True
        if scenario.startswith('overshoot'):
            self.menu.brake_band = self.policy.center_band
            self.policy.timings = {label: dict(visualBrake=True, onsetAllowanceMs=1050)
                                   for label in ('base/right', 'base/left')}
        if scenario.startswith(('side_', 'wrist_')):
            from learning.joint_timing import SIDE_PROFILE, WRIST_PROFILE, check_joint_timing, pulse_timing
            from tests.test_autonomous_output import profile
            labels = ('base/right', 'base/left', 'wrist/down', 'elbow/up', 'elbow/down')
            timing = SIDE_PROFILE
            if scenario.startswith('side_early'):
                from learning.joint_timing import PREEMPTIVE_PROFILE
                timing = PREEMPTIVE_PROFILE
                labels += ('wrist/up',)
                self.policy.center_band = 5.71
                self.policy.responses['wrist/up'].update(delta=[-5,-26,.36,-11,.27], progressChannels=[1,3])
            if scenario.startswith('wrist_'):
                timing = WRIST_PROFILE
                labels = ('base/right', 'base/left', 'wrist/down', 'wrist/up')
                self.policy.responses['wrist/up'].update(delta=[-5,-26,.36,-11,.27], progressChannels=[1,3])
            choices = {k: profile(k, 204 if k == 'base/right' else 178, pulse_timing(k)['durationMs'])
                       for k in labels}
            if scenario.startswith('wrist_shoulder'):
                from learning.joint_timing import SHOULDER_PROFILE
                timing = SHOULDER_PROFILE
                del choices['wrist/down']
                choices['shoulder/down'] = dict(motorDefaultSpeed=204, command=dict(
                    kind='shoulder', motor=4, pwm=0, percent=75, targetDegrees=218.5, durationMs=1500))
                self.policy.responses['shoulder/down'].update(delta=[-2,12,0,.92,-.5], progressChannels=[1])
            if scenario.startswith('wrist_shoulder_depth'):
                from learning.joint_timing import DEPTH_PROFILE
                timing = DEPTH_PROFILE
                choices = {'shoulder/down': choices['shoulder/down']}
                choices['shoulder/down']['command']['targetDegrees'] = 217.5
            self.menu = Catalog(choices)
            self.menu.sequence_v2 = True
            self.menu.timings = self.policy.timings = check_joint_timing(
                dict(jointTiming=timing, responsePolicy={}, controllerProfile='dual_view_sequence_v2',
                     maxActions=1), choices)
            self.menu.brake_band = self.policy.center_band
            self.policy.goals.append(dict(profile='observed_deep', point=[.53,.28,-.02,.30], source='demo'))
            for k, delta in [('elbow/up', [-4,-17,-1.84,-3.7,.15]), ('wrist/down', [6,30,0,12.48,0]),
                             ('elbow/down', [8,31,2.84,8.11,-.17])]:
                self.policy.responses[k].update(delta=delta, progressChannels=[1,3])
        if scenario.startswith('wrist_review'):
            self.policy.center_band = self.menu.brake_band = 5.71
        if scenario.startswith('side_drift'):
            self.policy.center_band = self.menu.brake_band = 5.71
            self.path = [
                dict(self.deep(47,34,41.77), nx=-4.81, distalDepth=[63]*3),
                dict(self.deep(39,22,37.8), nx=-6.06),
                dict(self.deep(10,-41,17), nx=-9),
                self.deep(10,-41,17), self.deep(10,-6,28), self.deep(31,45,42)]
        self.cursor = 5
        self.boundaries = []
        self.boot = 'a'*32
        budget = 5 if scenario.startswith('side_drift') else 3
        pose = self.pose
        if scenario.startswith('side_early'):
            self.limits = self.menu
            budget = 2 if scenario == 'side_early_repeat' else 1
            self.policy.clearance_angles = [220., 220.]
            self.policy.clearance_trials = [([self.boundary_scene(31, 29, 30)]*2,
                                             [self.boundary_scene(13, 17, 24)]*2,
                                             [self.boundary_scene(17, 29, 30)]*2)]

            def pose():
                pose.cursor = self.cursor + int(bool(self.rows) and scenario == 'side_early_cursor')
                if (scenario == 'side_early_pose' and self.rows
                        or scenario == 'side_early_initial' and not self.boundaries):
                    return 225., self.clock.now
                return self.pose()
            pose.cursor = None if scenario == 'side_early_missing' else self.cursor
        if scenario.startswith('wrist_shoulder_depth'):
            budget = 1
        self.settled = []
        control = VisualControl(lambda:self.frames[-1], .69, .69, clock=self.clock.monotonic)
        control.capture_deadline = capture_deadline
        return run_actions(control, self.menu, self, self.boot, pose, budget,
                           self.record, sleep=self.clock.sleep, record_settled=self.settled.append,
                           on_off_pose=self.after, on_active=lambda *args:None)

    def pose(self):
        if self.scenario.startswith(('centered', 'servo')):
            if self.rows and self.rows[-1]['actionLabel'] == 'shoulder/down':
                self.assertGreaterEqual(self.clock.now, self.rows[-1]['action']['outputOffHostBounds']['latest']+.6)
            return self.angles[len(self.rows)], self.clock.now
        if self.scenario.startswith('wrist_shoulder_depth'):
            if self.rows:
                self.assertGreaterEqual(self.clock.now, self.rows[-1]['action']['outputOffHostBounds']['latest']+.6)
                if self.scenario != 'wrist_shoulder_depth_stall':
                    return 217.6, self.clock.now
            return 218.32, self.clock.now
        if self.scenario.startswith('wrist_shoulder'):
            if len(self.rows) == 2:
                self.assertGreaterEqual(self.clock.now, self.rows[-1]['action']['outputOffHostBounds']['latest']+.6)
                if self.scenario != 'wrist_shoulder_stall':
                    return 218.57, self.clock.now
            return 219.19, self.clock.now
        return 220., self.clock.now

    def publish(self, f, active=None, cid=None, ack=None):
        self.clock.sleep(.125)
        vote = self.policy.decide(f, eligible=getattr(self, 'menu_at_off', list(self.menu.profiles)), active_action=active)
        frame = dict(pair(vote['action'], self.clock.now, len(self.frames)), **vote,
                     activeCommandId=cid, activeAcknowledgedAt=ack, decidedAt=self.clock.now,
                     candidateVerifiedOffAt=self.boundaries[-1])
        effective_vote(frame, self.dissent, .69, .69, stops=self.stops, sequence_v2=True)
        if self.frames:
            frame['previousPair'] = self.frames[-1]
        self.frames.append(frame)

    @staticmethod
    def deep(x, y, ny):
        return dict(scene(sx=x, sy=y, nx=-3, ny=ny, gap=133), objectHeight=72, distalDepth=[y+27]*3)

    @classmethod
    def supported_scene(cls, x, y, ny):
        depth = [y+27]*3
        return dict(cls.deep(x, y, ny), nearTop=ny-36, bothVisible=True, contourDistances=[28, 32],
                    preemptiveBracket=[0, 14],
                    sideTracking='paired_markers', edgeOverlapDepth=depth, sideOverlapDepth=depth,
                    sideProjectionProfile=dict(threeColumnDepthPx=depth, twoColumnDepthPx=depth,
                                               supportedDepthPx=depth, widthPx=[30-x]*3))

    @classmethod
    def boundary_scene(cls, x, y, ny):
        f = cls.supported_scene(x, y, ny)
        f.update(width=68, sideBox=[760, 640, 68, 180])
        f['sideProjectionProfile']['widthPx'] = [34-x]*3
        return f

    def after(self, labels, boundary):
        self.boundaries.append(boundary)
        if self.scenario.startswith(('centered', 'servo')):
            self.menu_at_off = labels
            for _ in range(2):
                self.publish(self.path[len(self.rows)])
            return
        if self.scenario.startswith('wrist_shoulder_depth'):
            state = dict(self.deep(21.5,10,24), distalDepth=[30,31,31])
            if self.rows:
                state = dict(self.deep(24.5,24,24), distalDepth=[42]*3)
                if self.scenario.endswith('_drift'):
                    state['sx'] += .5
                if self.scenario.endswith('_jaw'):
                    state['sideBox'] = [761,640,60,180]
                if self.scenario.endswith('_short'):
                    state['distalDepth'] = [41]*3
            self.publish(state)
            self.publish(state)
            return
        if self.scenario.startswith('side_drift'):
            for _ in range(2):
                self.publish(self.path[len(self.rows)])
            return
        pos = [scene(), dict(scene(sy=-35, ny=9, nx=12), distalDepth=[-15]*3),
               dict(scene(sy=-35, ny=9, nx=1), distalDepth=[-15]*3),
               dict(scene(sx=6, sy=32, nx=0, ny=18), distalDepth=[55,55,55])]
        state = pos[len(self.rows)]
        if self.scenario.startswith('side_'):
            state = [self.deep(47,34,41), self.deep(10,1,30), self.deep(31,45,42)][len(self.rows)]
            if self.scenario.startswith('side_early'):
                end_x = {'side_early_cost': 26, 'side_early_short': 15}.get(self.scenario, 13)
                state = self.boundary_scene(end_x, 17, 24) if self.rows else self.boundary_scene(30, 29, 30)
                if self.rows and self.scenario == 'side_early_lost':
                    state['sideOverlapDepth'] = None
            if self.scenario == 'side_stall' and self.rows:
                state = self.deep(46,23,38)
            if self.scenario == 'side_jitter' and self.rows:
                state = dict(self.deep(44,23,38), sideBox=[763,640,60,180])
        if self.scenario.startswith('wrist_'):
            # M2 재진입에는 관측된 17px 이동 뒤에도 2px보다 큰 여유가 있어야 한다.
            x = 21 if self.scenario.startswith('wrist_shoulder') or self.scenario == 'wrist_short_room' else 10
            state = [self.deep(39,22,38), self.deep(x,-4,27), self.deep(31,45,42)][len(self.rows)]
            if self.scenario.startswith('wrist_review') and not self.rows:
                state['nx'] = {'wrist_review_center': -3, 'wrist_review_outside': -5.77}.get(self.scenario, -5.57)
            if self.rows and self.scenario == 'wrist_no_gain':
                state = self.deep(34,-4,27)
            if self.rows and self.scenario == 'wrist_near_still':
                state = self.deep(21,-4,38)
            if self.rows and self.scenario == 'wrist_stall':
                state = self.deep(39,22,38)
            if len(self.rows) == 2 and self.scenario == 'wrist_cycle':
                state = self.deep(39,22,38)
            if len(self.rows) == 2 and self.scenario == 'wrist_depth_still':
                state = dict(self.deep(21,4,31), distalDepth=[23]*3)
            if len(self.rows) == 2 and self.scenario == 'wrist_near_reverse':
                state = self.deep(21,4,23)
            if len(self.rows) == 2 and self.scenario.startswith('wrist_shoulder'):
                state = self.deep(21,5,28)
                if self.scenario == 'wrist_shoulder_drift':
                    state['sx'] = 26
                if self.scenario == 'wrist_shoulder_flat':
                    state['distalDepth'] = [23]*3
                if self.scenario == 'wrist_shoulder_unstable':
                    self.publish(dict(state, distalDepth=[28]*3))
                    self.publish(state)
                    return
        if self.scenario.startswith('overshoot'):
            # 첫 명령 이후 절대 오차가 커진 중심 통과. 세 번째 구동 전까지 실제 선택 경로를 쓴다.
            x = [13., -29., 0., 0.][len(self.rows)]
            if len(self.rows) == 2 and self.scenario == 'overshoot_again':
                x = 9.
            if len(self.rows) == 1 and self.scenario == 'overshoot_unchanged':
                x = 12.5
            state = scene(sy=-70, nx=x) if len(self.rows) < 3 else pos[-1]
            if len(self.rows) == 3 and self.scenario == 'overshoot_after_wrist':
                state = dict(scene(sy=-40, nx=10), distalDepth=[-20]*3)
        if self.rows and self.scenario == 'unchanged':
            state = pos[0]
        self.publish(state)
        self.publish(dict(state, sy=state['sy']-6) if self.rows and self.scenario == 'moving' else state)

    def record(self, row):
        self.rows.append(row)
        self.cursor = row['action']['outputSequenceBounds']['last']

    def propose(self, request):
        if self.scenario == 'servo':
            self.assertIn(request['motor'], (2, 3, 4, 5))
        elif self.scenario.startswith('centered'):
            self.assertIn(request['motor'], (2,4))
        elif self.scenario.startswith('side_drift'):
            self.assertEqual(request['motor'], (3,3,5,2,2)[len(self.rows)])
        elif self.scenario.startswith('wrist_shoulder_depth'):
            self.assertEqual((request['motor'], request['targetDegrees']), (4, 217.5))
        elif self.scenario.startswith('wrist_shoulder'):
            self.assertEqual(request['motor'], (2,4)[len(self.rows)])
        else:
            self.assertIn(request['motor'], (2,3) if self.scenario.startswith('side_') else (2,5))
        if self.scenario == 'dispatch_drift' and self.rows:
            for _ in range(2):
                self.publish(dict(scene(sy=-35, ny=9, nx=12, sx=12), distalDepth=[-15]*3))

    def confirm(self, cid, *, confirmed_request, dispatch_guard, motion_feedback, **kwargs):
        request = confirmed_request
        dispatch_guard(request)
        self.clock.sleep(.03)
        ack = self.clock.now
        ctx = dict(label=self.frames[-1]['action'], startFeatures=self.frames[-1]['features'])
        self.assertEqual(motion_feedback(request, ack), 'continue')
        if self.scenario == 'servo':
            ctx = self.active_context
        if self.scenario.startswith(('centered', 'servo')):
            target = self.path[len(self.rows)+1]
        elif self.scenario.startswith('side_drift'):
            target = [self.deep(43,28,39), self.path[2], self.path[3],
                      self.deep(12,-35,20), self.deep(22,1,31)][len(self.rows)]
        else:
            target = [scene(sy=-40, ny=9), dict(scene(sy=-35, ny=9, nx=1), distalDepth=[-15]*3),
                      scene(sy=9, ny=15)][len(self.rows)]
        if self.scenario.startswith('overshoot') and not self.rows:
            target = dict(scene(sy=-70, nx=12.4), leftMargin=24)
        if self.scenario.startswith('side_') and not self.scenario.startswith('side_drift'):
            target = self.deep(43,28,39) if not self.rows else self.deep(25,8,33)
            if self.scenario.startswith('side_early'):
                target = self.boundary_scene(26, 23, 27)
        if self.scenario.startswith('wrist_'):
            target = self.deep(35,15,34) if not self.rows else self.deep(23,4,30)
        if self.scenario.startswith('wrist_shoulder_depth'):
            target = dict(self.deep(22,14,24), distalDepth=[35]*3)
        if self.scenario.startswith('wrist_review') and not self.rows:
            target = ctx['startFeatures']
            if self.scenario == 'wrist_review_outside':
                target = dict(target, nx=-5.66)
            self.publish(target, ctx, cid, ack)
            self.assertEqual(motion_feedback(request, ack), 'continue')
            self.clock.sleep(.25)
        if self.scenario == 'unsafe':
            self.publish(scene(gap=60), ctx, cid, ack)
        self.publish(target, ctx, cid, ack)
        if self.scenario == 'wrist_review_center' and not self.rows:
            self.assertEqual(motion_feedback(request, ack), 'continue')
            self.clock.sleep(.181)
        decision = motion_feedback(request, ack)
        planned = decision == 'planned_stop'
        self.assertEqual(decision, 'cancel' if self.scenario == 'unsafe' else 'planned_stop')
        self.clock.sleep(.01)
        if self.scenario == 'wrist_review_late' and not self.rows:
            self.publish(dict(target, nx=-5.93, ny=36.66), ctx, cid, ack)
        if self.scenario.startswith('side_drift') and not self.rows:
            # 정지 요청 중 뒤늦게 도착한 쌍도 활성 명령에 귀속된다.
            late = dict(self.deep(44,30,38.55), nx=-5.80, distalDepth=[58]*3)
            if self.scenario == 'side_drift_unsafe':
                self.publish(dict(late, ny=42), ctx, cid, ack)
            self.publish(late, ctx, cid, ack)
        if self.scenario in ('late_unsafe', 'overshoot_unsafe'):
            self.publish(scene(gap=60), ctx, cid, ack)
        end = self.clock.now
        writes = [dict(sequence=self.cursor+1, atMs=100, motor=request['motor'], pwm=request['pwm'])]
        if request['motor'] == 4:
            writes[0]['pwm'] = -10
        writes += [dict(sequence=self.cursor+i+1, atMs=250, motor=i, pwm=0, reason='forced_off') for i in range(1,6)]
        rec = dict(state='completed' if planned else 'cancelled', ordinal=len(self.rows)+1, startedAtMs=100,
                   reason='planned_stop' if planned else 'cancelled', overrunMs=0)
        action = dict(request=request, record=rec, outputLog=dict(entries=writes),
                      startHostBounds=dict(clockId='clock', latest=ack), outputOffHostBounds=dict(clockId='clock', latest=end),
                      outputSequenceBounds=dict(first=self.cursor+1, last=self.cursor+6))
        return dict(commandId=cid, executionState='known_terminal', action=action, plannedStopAttempted=planned,
                    plannedStopConfirmed=planned and self.scenario != 'unconfirmed', cancelAttempted=not planned,
                    cancelConfirmed=not planned)

    def servo_run(self, path, angles):
        import multiprocessing
        from learning.dual_view_capture import _read_context, publish_active_context
        from learning.joint_timing import VISUAL_SERVO, servo_profiles
        from tools.run_dual_view_policy import live_catalog
        from learning.visual_servo import VisualServo
        self.scenario, self.path, self.angles = 'servo', path, angles
        self.clock, self.rows, self.frames = FakeClock(), [], []
        self.cursor, self.boundaries, self.boot = 5, [], 'a'*32
        self.dissent, self.stops = {}, {}
        data = artifact()
        data['centeringBandPx'] = 5.71
        data['closeGoals'].append(dict(profile='observed_deep', point=[.50,.28,-.02,.24], source='deep'))
        for k, delta, channels in [('shoulder/down', [-2,12,0,.92,-.5], [1]),
                                   ('wrist/up', [-5,-26,.36,-11,.27], [1,3]),
                                   ('elbow/down', [8,31,2.84,8.11,-.17], [1,3])]:
            data['responses'][k].update(delta=delta, progressChannels=channels)
        a, b = self.near(18, 0, -4.5), self.near(21, 11, -5.2)
        data['descentResponses'] = [dict(source='sample', before=[a,a], after=[b,b])]
        self.policy = VisualServo(data, approach_evaluation='close_coordinates')
        plan = dict(jointTiming=VISUAL_SERVO, responsePolicy={}, controllerProfile='dual_view_sequence_v2',
                    maxActions=8, poseAwareCandidates=True, asyncActionLookup=True, useDevicePoseLimits=True,
                    ackAlignedGripperCapture=True, minDispatchVisualReserve=.4, maxAge=.69, maxSkew=.69)
        self.menu = live_catalog(plan, servo_profiles(), policy=self.policy)
        self.policy.timings = self.menu.timings
        mailbox = multiprocessing.get_context('spawn').Array('c', 8192)

        def active(request, vote, at):
            publish_active_context(mailbox, 'servo', self.boot, request, vote, at)
            if request:
                self.active_context = _read_context(mailbox, 'servo', self.boot)['action']

        return run_actions(VisualControl(lambda:self.frames[-1], .69, .69, clock=self.clock.monotonic),
                           self.menu, self, self.boot, self.pose, min(8, len(path)-1), self.record,
                           sleep=self.clock.sleep, on_off_pose=self.after, on_active=active)

    @staticmethod
    def near(x, y, nx, ny=23, height=68):
        return dict(scene(sx=x, sy=y, nx=nx, ny=ny, gap=133), objectHeight=height, distalDepth=[y+20]*3)

    def test_servo_reaches_small_demo_after_lateral_approach_and_repeated_settled_steps(self):
        f = self.near
        path = [scene(sy=-70, nx=-12, ny=10), scene(sy=-70, nx=-2, ny=10),
                f(28,10,-5,30), f(13,-1,-1), f(16,11,-1.5), f(18,19,-1.95),
                f(20,29,-2.2), f(22,39,-2.5), f(25,50,-3,25,43)]
        angles = [219.19]*4 + [218.32,217.7,216.99,216.22,215.52]
        self.assertEqual(self.servo_run(path, angles), 'close_projection_unverified')
        self.assertEqual([r['actionLabel'] for r in self.rows],
                         ['base/left', 'elbow/down', 'wrist/up'] + ['shoulder/down']*5)
        self.assertEqual(self.rows[-1]['motionFeedback'][-1]['reason'], 'visual_preclose')
        targets = [r['action']['request']['targetDegrees'] for r in self.rows[3:]]
        self.assertEqual(targets, sorted(set(targets), reverse=True))

    def test_servo_measured_drift_also_brakes_running_action(self):
        f = self.near
        path = [f(13,0,-1), f(15,11,-2.5), f(17,22,-2.5)]
        self.assertEqual(self.servo_run(path, [217.7,217,216.3]), 'action_budget')
        self.assertEqual(self.active_context['descentLimits'][1], 1.5)
        now = f(15,11,-2.85)
        vote = self.policy.decide(now, active_action=self.active_context)
        self.assertEqual(vote['motionDecision'], 'planned_stop')
        invalid = dict(self.active_context, descentLimits=[0,0,0])
        self.assertEqual(self.policy.decide(now, active_action=invalid)['reason'], 'descent_limits_unverified')

    def test_servo_small_shallow_target_stops_before_deep_descent(self):
        path = [self.near(18, 15, -3), self.near(20, 30, -3, height=45)]
        self.assertEqual(self.servo_run(path, [217.7,216.98]), 'close_projection_unverified')
        self.assertEqual(len(self.rows), 1)

    def test_servo_checks_depth_above_rim_even_outside_legacy_wrist_window(self):
        from learning.visual_servo import fit_limits
        step = SimpleNamespace(catalog=SimpleNamespace(timings={'shoulder/down': dict(visualServo=True)}))
        for sx, height in ((-1, 68), (8, 45)):
            a = dict(self.near(sx, -6, -4, height=height), distalDepth=[7]*3)
            b = dict(a, distalDepth=[23]*3)
            def vote(f):
                return dict(features=f, action='shoulder/down', reason='shoulder_reentry')
            self.assertFalse(_VisualStep._stable_pair(step, vote(a), vote(b)))
            self.assertTrue(_VisualStep._stable_pair(step, vote(a), vote(a)))
            with self.assertRaisesRegex(ValueError, 'unstable_descent_response'):
                fit_limits([dict(source='sample', before=[a,b], after=[a,b])])

    def test_servo_fails_closed_on_stalled_angle_drift_or_repeated_withdrawal(self):
        f = self.near
        for path, angles, expected in (
            ([f(18,19,-2), f(20,29,-2.3)], [217.7,217.4], 'shoulder_progress_unverified'),
            ([f(16,19,-2), f(21,29,-2.3)], [217.7,217], 'observed_drift_exceeds_clearance'),
            ([f(18,19,-1), f(20,29,-2.3), f(22,39,-3.05)],
             [217.7,217,216.3], 'observed_drift_exceeds_clearance'),
            ([f(14,0,-1), f(26,10,-3), f(22,7,-2.5,18), f(13,3,-2.5,14)],
             [218.5,217.7,217.7,217.7], 'observed_drift_exceeds_clearance'),
            ([f(28,10,-5,30), f(13,0,-1), f(24,11,-3)], [219,219,218.3], 'hold_or_uncommissioned'),
        ):
            with self.subTest(expected=expected):
                self.assertEqual(self.servo_run(path, angles), expected)
                self.assertEqual(len(self.rows), len(path)-1)

    def centered_run(self, scenario):
        from learning.joint_timing import CENTER_PROFILE, check_joint_timing
        from learning.autonomous_output import LiveApproachCatalog
        from tests.test_autonomous_output import profile
        self.scenario = scenario
        self.clock, self.policy, self.rows = FakeClock(), policy(), []
        self.frames, self.dissent, self.stops = [], {}, {}
        self.cursor, self.boundaries, self.boot = 5, [], 'a'*32
        choices = {'wrist/up': profile('wrist/up', 178, 1200), 'shoulder/down': dict(
            motorDefaultSpeed=204, nextTargetDegrees=216.125, command=dict(
                kind='shoulder', motor=4, pwm=0, percent=75, targetDegrees=216.875, durationMs=1500))}
        self.menu = LiveApproachCatalog(choices)
        self.menu.sequence_v2 = True
        self.menu.timings = self.policy.timings = check_joint_timing(
            dict(jointTiming=CENTER_PROFILE, responsePolicy={}, controllerProfile='dual_view_sequence_v2',
                 maxActions=3), choices)
        self.menu.brake_band = self.policy.center_band = 5.71
        self.policy.goals.append(dict(profile='observed_deep', point=[.53,.28,-.02,.30], source='demo'))
        self.policy.responses['shoulder/down'].update(delta=[-2,12,0,.92,-.5], progressChannels=[1])
        self.policy.responses['wrist/up'].update(delta=[-5,-26,.36,-11,.27], progressChannels=[1,3])
        self.policy.responses['wrist/down'].update(delta=[6,30,0,12.48,0], progressChannels=[1,3])
        self.angles = [217.7,217.7,216.99,216.22]
        self.path = [dict(self.deep(x,y,ny), nx=nx, distalDepth=[y+20]*3) for x,y,nx,ny in (
            (22.5,19,-5.67,23), (13,8,-4.4,17), (15,19,-4.9,17), (17,28,-5.4,17))]
        if scenario == 'centered_short':
            self.angles[2] = 217.4
        if scenario == 'centered_edge':
            self.path[2]['nx'] = -5.3
        if scenario == 'centered_no_recovery':
            self.path[1]['nx'] = -5.4
        if scenario == 'centered_drift':
            self.path[2]['sx'] = 17
        if scenario == 'centered_wrong_start':
            self.angles[0] = 216.99
        if scenario == 'centered_direct':
            self.angles.pop(0)
            self.path.pop(0)
        return run_actions(VisualControl(lambda:self.frames[-1], .69, .69, clock=self.clock.monotonic),
                           self.menu, self, self.boot, self.pose, 3, self.record, sleep=self.clock.sleep,
                           on_off_pose=self.after, on_active=lambda *args:None)

    def test_centered_path_only_advances_after_verified_off_and_new_views(self):
        self.assertEqual(self.centered_run('centered_direct'), 'shoulder_reentry_observed')
        self.assertEqual([r['action']['request']['targetDegrees'] for r in self.rows], [216.875,216.125])
        for suffix, n, reason in [('', 3, 'shoulder_reentry_observed'),
                                  ('_short', 2, 'shoulder_progress_unverified'),
                                  ('_edge', 2, 'net_depth_unverified'),
                                  ('_no_recovery', 1, 'hold_or_uncommissioned'),
                                  ('_drift', 2, 'shoulder_reentry_unverified'),
                                  ('_wrong_start', 0, 'hold_or_uncommissioned')]:
            with self.subTest(suffix=suffix):
                self.assertEqual(self.centered_run('centered'+suffix), reason)
                self.assertEqual([(r['actionLabel'], r['action']['request']['targetDegrees']) for r in self.rows],
                                 [('wrist/up', 0), ('shoulder/down', 216.875), ('shoulder/down', 216.125)][:n])

    def test_depth_step_uses_settled_gain_and_both_horizontal_measurements(self):
        for suffix, reason in [('', 'shoulder_reentry_observed'), ('_stall', 'shoulder_progress_unverified'),
                               ('_drift', 'shoulder_reentry_unverified'), ('_jaw', 'shoulder_reentry_unverified'),
                               ('_short', 'shoulder_reentry_unverified')]:
            with self.subTest(suffix=suffix):
                self.assertEqual(self.run_sequence('wrist_shoulder_depth'+suffix), reason)
                self.assertEqual([r['actionLabel'] for r in self.rows], ['shoulder/down'])

    def test_shoulder_reentry_ends_after_verified_angle_and_two_stable_pairs(self):
        for suffix, reason in [('', 'shoulder_reentry_observed'), ('_stall', 'shoulder_progress_unverified'),
                               ('_drift', 'shoulder_reentry_unverified'), ('_flat', 'shoulder_reentry_unverified'),
                               ('_unstable', 'scene_unstable_or_unobserved')]:
            with self.subTest(suffix=suffix):
                self.assertEqual(self.run_sequence('wrist_shoulder'+suffix), reason)
                self.assertEqual([r['actionLabel'] for r in self.rows], ['wrist/up','shoulder/down'])

    def test_capture_reserve_is_checked_before_a_pulse(self):
        for until in (0., float('nan'), float('inf')):
            with self.assertRaisesRegex(ValueError, 'insufficient_settled_capture_time'):
                self.run_sequence('wrist_gain', capture_deadline=SimpleNamespace(value=until))
            self.assertEqual(self.rows, [])
            self.assertEqual(self.settled, [])
        control = VisualControl(lambda: None, .69, .69, clock=lambda: 0.)
        control.capture_deadline = SimpleNamespace(value=4.6)
        with self.assertRaisesRegex(ValueError, 'insufficient_settled_capture_time'):
            control.reserve_settled_capture(dict(motor=3, durationMs=1000))

    def test_expired_final_capture_records_missing_pairs_without_another_move(self):
        original = self.after

        def delayed(labels, boundary, **kwargs):
            original(labels, boundary, **kwargs)
            if self.rows:
                self.clock.now = 1000.

        with patch.object(self, 'after', delayed):
            result = self.run_sequence('wrist_gain', capture_deadline=SimpleNamespace(value=1000.))
        self.assertEqual(result, 'scene_unstable_or_unobserved')
        self.assertEqual(len(self.rows), 1)
        receipt, = self.settled
        self.assertEqual(receipt['pairs'], [])
        self.assertIsNone(receipt['selectedAt'])
        self.assertEqual(receipt['selectionReason'], result)

    def test_exact_settled_pairs_survive_final_hold_and_failed_progress(self):
        for case, status in [('wrist_gain', 'close_projection_unverified'),
                             ('wrist_stall', 'visual_progress_unverified')]:
            self.assertEqual(self.run_sequence(case, capture_deadline=SimpleNamespace(value=1000.)), status)
            self.assertEqual(len(self.rows), 2 if case == 'wrist_gain' else 1)
            for action, receipt in zip(self.rows, self.settled, strict=True):
                self.assertEqual(action['commandId'], receipt['commandId'])
                self.assertEqual(action['settledCaptureUntil'], 1000.)
                self.assertEqual(action['action']['outputSequenceBounds']['last'], receipt['outputSequence'])
                self.assertGreaterEqual(receipt['verifiedOffAt'], receipt['offLatest']+.6)
                self.assertEqual(len(receipt['pairs']), 2)
                for ids in receipt['pairs']:
                    frame, = [r for r in self.frames if [r['frameId'], r['nearFrameId']] == ids]
                    self.assertEqual(frame['candidateVerifiedOffAt'], receipt['verifiedOffAt'])
                    for k in ('extClock', 'nearClock'):
                        self.assertGreater(frame[k]['sourceEarliest'], receipt['verifiedOffAt'])
                self.assertFalse(receipt['trainingEligible'] or receipt['controlEligible'])
            self.assertEqual(self.settled[-1]['selectionReason'], status)

    def test_every_new_pose_and_endpoint_follows_the_settling_window(self):
        for scenario in ('wrist_review', 'side_drift', 'centered_direct'):
            outcome = (self.centered_run(scenario) if scenario == 'centered_direct'
                       else self.run_sequence(scenario))
            self.assertIn(outcome, ('close_projection_unverified', 'shoulder_reentry_observed'))
            for result, boundary in zip(self.rows, self.boundaries[1:], strict=True):
                action = result['action']
                wait = 1.2 if action['request']['motor'] == 4 else .6
                self.assertGreaterEqual(boundary, action['outputOffHostBounds']['latest'] + wait)

    def test_wrist_review_brakes_earlier_at_edge_and_keeps_late_dissent(self):
        for scenario, ms in [('wrist_review', 500), ('wrist_review_center', 680),
                             ('wrist_review_outside', 500), ('wrist_review_late', 500)]:
            with self.subTest(scenario=scenario):
                late = scenario.endswith('_late')
                self.assertEqual(self.run_sequence(scenario), 'unsafe_motion_before_off' if late else 'close_projection_unverified')
                self.assertEqual(len(self.rows), 1 if late else 2)
                self.assertEqual(self.rows[0]['clearanceReviewMs'], ms)
                self.assertEqual(self.rows[0]['motionFeedback'][-1]['reason'], 'side_clearance_review')

    def test_wrist_reentry_requires_real_gain_and_never_cycles(self):
        self.assertEqual(self.run_sequence('wrist_gain'), 'close_projection_unverified')
        self.assertEqual([r['actionLabel'] for r in self.rows], ['wrist/up', 'wrist/down'])
        for scenario, reason, count in [('wrist_short_room','hold_or_uncommissioned',1),
                                         ('wrist_no_gain','wrist_clearance_unverified',1),
                                         ('wrist_near_still','wrist_clearance_unverified',1),
                                         ('wrist_stall','visual_progress_unverified',1),
                                         ('wrist_depth_still','wrist_descent_unverified',2),
                                         ('wrist_near_reverse','wrist_descent_unverified',2),
                                         ('wrist_cycle','wrist_reentry_reversed',2)]:
            with self.subTest(scenario=scenario):
                self.assertEqual(self.run_sequence(scenario), reason)
                self.assertEqual(len(self.rows), count)

    def test_center_exit_then_clear_and_realign_before_wrist_reentry(self):
        self.assertEqual(self.run_sequence('side_drift'), 'close_projection_unverified')
        self.assertEqual([r['actionLabel'] for r in self.rows],
                         ['elbow/up', 'elbow/up', 'base/left', 'wrist/down', 'wrist/down'])
        self.assertEqual(len(self.boundaries), 6)
        self.assertEqual(self.run_sequence('side_drift_unsafe'), 'unsafe_motion_before_off')
        self.assertEqual(len(self.rows), 1)

    def test_preemptive_single_motion_and_post_off_net_gain(self):
        with self.assertRaisesRegex(ValueError, 'invalid_preemptive_clearance_context'):
            self.run_sequence('side_early_repeat')
        with self.assertRaisesRegex(ValueError, 'invalid_preemptive_cursor'):
            self.run_sequence('side_early_missing')
        for scenario, expected in [('side_early', 'preemptive_clearance_observed'),
                                   ('side_early_cursor', 'preemptive_gain_unverified'),
                                   ('side_early_pose', 'preemptive_pose_changed'),
                                   ('side_early_short', 'preemptive_gain_unverified'),
                                   ('side_early_cost', 'preemptive_gain_unverified'),
                                   ('side_early_lost', 'preemptive_gain_unverified')]:
            self.assertEqual(self.run_sequence(scenario), expected)
            self.assertEqual([r['actionLabel'] for r in self.rows], ['elbow/up'])
            self.assertEqual(self.rows[0]['clearanceReviewMs'], 440)

    def test_preemptive_boundary_shared_with_reference_policy(self):
        from learning.joint_timing import SIDE_PROFILE, check_joint_timing
        self.assertEqual(self.run_sequence('side_early'), 'preemptive_clearance_observed')
        start, raised, _ = self.policy.clearance_trials[0]
        query = self.boundary_scene(30, 29, 30)
        self.assertEqual(self.policy.decide(query)['action'], 'elbow/up')
        start[0]['nx'], raised[0]['nx'] = -2.5, -4.25
        self.assertEqual(self.policy.decide(dict(query, nx=-1.))['action'], 'hold')
        start[0]['nx'], raised[0]['nx'] = -3., -3.
        choices = {k: dict(command=v[0]) for k, v in self.menu.profiles.items() if k != 'wrist/up'}
        self.policy.timings = check_joint_timing(
            dict(jointTiming=SIDE_PROFILE, responsePolicy={}, controllerProfile='dual_view_sequence_v2',
                 maxActions=2), choices)
        self.assertEqual(self.policy.decide(start[0])['action'], 'elbow/up')
        self.assertEqual(self.policy.decide(raised[0])['action'], 'wrist/down')
        self.assertEqual(self.policy.decide(query)['reason'], 'descent_side_room_unverified')
        with self.assertRaisesRegex(ValueError, 'preemptive_pose_changed'):
            self.run_sequence('side_early_initial')
        self.assertFalse(self.rows)

    def test_preemptive_return_cost_includes_relative_and_absolute_jaw_rise(self):
        from learning.preemptive_clearance import improved, stable_support
        a, b = self.supported_scene(23, 32, 30), self.supported_scene(19, 23, 24)
        self.assertTrue(improved([a, a], [b, b], .2))
        self.assertFalse(improved([a, a], [b, b], .2, near_cost=1.2))
        # 깊이는 9px 줄지만 한 영상에서만 턱끝이 10px 상승한다. 순이득은 정확히 2px.
        for changed in (dict(b, sy=22, sideBox=[760, 641, 60, 180]),
                        dict(b, sideBox=[760, 639, 60, 180]),
                        dict(b, distalDepth=[49]*3)):
            self.assertTrue(stable_support(b, changed))
            self.assertFalse(improved([a, a], [b, changed], .2))
        for slope in (0, -1, True, None, float('nan'), float('inf')):
            self.assertFalse(improved([a, a], [b, b], slope))

    def test_preemptive_bad_stationary_vote_and_false_margin_gain(self):
        from learning.dual_view_capture import _previous_vote
        from learning.dual_view_policy import _VisualStep
        from learning.preemptive_clearance import improved
        self.run_sequence('side_early')
        a, b = self.supported_scene(23, 32, 30), self.supported_scene(20, 22, 24)
        # 3px 이동에서 깊이 복구에 2px 지출. 상자만 2px 넓어져도 이득은 1px이다.
        b.update(width=62, sideBox=[760,640,62,180], sx=19)
        self.assertFalse(improved([a,a], [b,b], .2))
        b = self.supported_scene(16,20,24)
        self.assertFalse(improved([a,a], [dict(b, nearTop=a['nearTop'])]*2, .2))
        self.assertFalse(improved([a,a], [dict(b, nearTop=a['nearTop']+3)]*2, .2))
        b.update(edgeOverlapDepth=[62]*3, sideOverlapDepth=[62]*3)
        b['sideProjectionProfile'].update(threeColumnDepthPx=[62]*3, twoColumnDepthPx=[62]*3,
                                          supportedDepthPx=[62]*3)
        self.assertFalse(improved([a,a], [b,b], .2))
        step = object.__new__(_VisualStep)
        step.catalog = self.menu
        for frame in (self.frames[0], self.frames[-1]):
            for change in (dict(fault=True), dict(motionDecision='cancel')):
                unsafe = _previous_vote(dict(frame, closeCommandId=None, **change), measure_m3=False,
                                        session='test', response=True, sequence_v2=True,
                                        candidates=True, agreement=False)
                self.assertFalse(step._stable_pair(unsafe, frame))

    def test_side_clearance_requires_post_off_gain_before_wrist_reentry(self):
        self.assertEqual(self.run_sequence('side_reentry'), 'close_projection_unverified')
        self.assertEqual([r['actionLabel'] for r in self.rows], ['elbow/up', 'wrist/down'])
        self.assertEqual(len(self.boundaries), 3)
        self.assertEqual(self.run_sequence('side_stall'), 'side_clearance_unverified')
        self.assertEqual(len(self.rows), 1)
        self.assertEqual(self.run_sequence('side_jitter'), 'side_clearance_unverified')
        self.assertEqual(len(self.rows), 1)

    def test_post_off_lateral_error_changes_next_action_then_returns_to_approach(self):
        self.assertEqual(self.run_sequence('normal'), 'close_projection_unverified')
        self.assertEqual([r['actionLabel'] for r in self.rows], ['wrist/down', 'base/right', 'wrist/down'])
        self.assertEqual(len(self.boundaries), 4)
        self.assertEqual(len({row['commandId'] for row in self.rows}), 3)
        self.assertTrue(all(r['plannedStopConfirmed'] for r in self.rows))
        self.assertTrue(stable_pair(*self.frames[-2:]))

    def test_brake_then_correct_once_after_verified_off_and_stable_overshoot(self):
        self.assertEqual(self.run_sequence('overshoot'), 'close_projection_unverified')
        self.assertEqual([r['actionLabel'] for r in self.rows], ['base/right', 'base/left', 'wrist/down'])
        self.assertEqual(self.rows[0]['motionFeedback'][-1]['reason'], 'visual_brake')
        self.assertEqual(len({r['commandId'] for r in self.rows}), 3)
        for scenario, reason, count in [('overshoot_again', 'lateral_correction_unverified', 2),
                                         ('overshoot_after_wrist', 'lateral_correction_unverified', 3),
                                         ('overshoot_unsafe', 'unsafe_motion_before_off', 1),
                                         ('overshoot_unchanged', 'visual_progress_unverified', 1)]:
            with self.subTest(scenario=scenario):
                self.assertEqual(self.run_sequence(scenario), reason)
                self.assertEqual(len(self.rows), count)

    def test_reversal_after_another_axis_needs_both_stop_and_intervening_progress(self):
        step = Mock(catalog=Mock(brake_band=4.))
        last = dict(label='base/right', start=scene(sy=-70, nx=13), planned=False, correcting=False)
        step.previous = dict(label='wrist/down', start=scene(sy=-70), commandId='w', lastLateral=last)
        pairs = [dict(action='base/left', features=dict(scene(sy=-40, nx=-10), distalDepth=[-20]*3),
                      unsafeMotionCommandId=None)
                 for _ in range(2)]
        self.assertEqual(_VisualStep._v2_progress_error(step, pairs), 'lateral_correction_unverified')
        last['planned'] = True
        self.assertIsNone(_VisualStep._v2_progress_error(step, pairs))
        step.previous['start'] = scene(sy=-41)
        self.assertEqual(_VisualStep._v2_progress_error(step, pairs), 'visual_progress_unverified')
        pairs[0]['features']['nx'] = -3
        self.assertEqual(_VisualStep._v2_progress_error(step, pairs), 'lateral_correction_unverified')

    def test_final_check_catches_drift_after_initial_progress(self):
        with self.assertRaisesRegex(ValueError, 'scene_unstable_before_dispatch'):
            self.run_sequence('dispatch_drift')
        self.assertEqual(len(self.rows), 1)

    def test_failure_blocks_any_followup(self):
        for scenario, reason in [('moving','scene_unstable_or_unobserved'), ('unchanged','visual_progress_unverified'),
                                 ('late_unsafe','unsafe_motion_before_off'),
                                 ('unconfirmed','visual_termination_unverified'), ('unsafe','action_cancelled')]:
            with self.subTest(scenario=scenario):
                self.assertEqual(self.run_sequence(scenario), reason)
                self.assertEqual(len(self.rows), 1)
