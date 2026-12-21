"""현재 촬영만으로 시작하고 원본에서 취소하는 M3 경로. 실제 장치에는 접속하지 않는다."""
from copy import deepcopy
import hashlib
import json
import unittest
from unittest.mock import patch

import cv2
import numpy as np
from PIL import Image

from learning import m3_sample_vision as vision
from learning.action_execution import M3_SAMPLE_PROFILE
from learning.action_journal import digest
from learning.m3_trial import trial_request, verify_current_entry
from learning.m3_sample_marker import _heart_notch, _inside
from learning.m3_visual_measurement import _anchor_core_x
from tests import test_m3_sample_trial as trial, test_m3_tracking_fault as faults
from tests.test_m3_sample_registration import textured
from tests.test_m3_sample_vision import VIEW
from tests.test_m3_trial import NEW, sample


def sloped(dy=0, *, steep=False, sticker='heart', shift=(0, 0)):
    side, near = textured(dy)
    frame = np.array(side)
    origin = np.array([771, 601+dy])
    # 합성 턱의 양 모서리를 같은 방향으로 뻗고 끝면을 수직으로 둔다.
    frame[565+dy:640+dy, 750:1090] = 225
    axis = np.array([3., -4.]) if steep else np.array([1., -1.])
    axis /= np.linalg.norm(axis)
    normal = np.array([-axis[1], axis[0]])
    width = 49 if steep else 36
    corners = [origin, origin + width*normal, origin + width*normal + 235*axis, origin + 235*axis]
    cv2.fillConvexPoly(frame, np.rint(corners).astype(np.int32), (31, 31, 31))
    center = origin + ([43, 8] if steep else [33, 4]) + np.array(shift)
    yellow = (240, 200, 25)
    if sticker == 'heart':
        points = [(-11, -3), (-10, -7), (-6, -10), (-3, -9), (0, -5),
                  (3, -9), (6, -10), (10, -7), (11, -3), (9, 2), (0, 8), (-9, 2)]
        polygon = np.array([center+u*axis+v*normal for u, v in points])
        cv2.fillPoly(frame, [np.rint(polygon).astype(np.int32)], yellow)
    elif sticker == 'trapezoid':
        points = [(-12, -6), (12, -6), (7, 8), (-7, 8)]
        polygon = np.array([center+u*axis+v*normal for u, v in points])
        cv2.fillPoly(frame, [np.rint(polygon).astype(np.int32)], yellow)
    elif sticker == 'circle':
        cv2.circle(frame, center, 9, yellow, -1)
    return Image.fromarray(frame), near


def pair(i):
    p = sample(i, 10+i/10)
    del p['features']
    return p


class CurrentViewTests(unittest.TestCase):
    def test_heart_notch_opencv_layouts_keep_two_pixel_threshold(self):
        mark = np.zeros((16, 16), np.uint8)
        contour = np.array([[[2, 2]], [[14, 2]], [[8, 4]]], np.int32)
        with patch.object(cv2, 'findContours', return_value=([contour], None)), \
                patch.object(cv2, 'convexityDefects') as defects:
            for shape in ((1, 1, 4), (1, 4), (2, 2)):
                for depth in (511, 512):
                    with self.subTest(shape=shape, depth=depth):
                        defects.return_value = np.array([0, 1, 2, depth], np.int32).reshape(shape)
                        self.assertEqual(_heart_notch(mark, [8, 8], [1, 0], [0, 1]),
                                         shape != (2, 2) and depth == 512)

    def fit(self, dy=0, dx=0, *, anchor_dx=0):
        side, near = sloped(dy)
        if anchor_dx:
            side.paste(side.crop((1510, 670, 1640, 800)), (1510+anchor_dx, 670))
        if dx:
            side.paste(side.crop((580, 110, 1310, 680)), (580+dx, 110))
        idle = vision.IdleReference('s', NEW, 9., current_view=True)
        for i in range(4):
            p = pair(i)
            idle.add(side, near, VIEW, p, clock=lambda: p['decidedAt'])
        return idle

    def test_current_pairs_only_and_no_cross_session_fallback(self):
        idle = self.fit(-1)
        side, near = sloped(-1)
        entry = [dict(pair(i), features=vision.measure(side, near, VIEW, idle=idle)) for i in range(4, 8)]
        def verify():
            return vision.verify_idle_entry(idle.pairs, entry, 's', NEW, 9., current_view=True)
        ref = verify()
        self.assertEqual((ref['sideY'], ref['firstFrameId']), (600, pair(0)['frameId']))
        with self.assertRaises(ValueError):
            vision.verify_idle_entry(idle.pairs, entry, 's', NEW, 9.)
        for changed in (dict(firstGraySha256='x'*64), dict(cornerDrift=.5), dict(matrix=None),
                        dict(measurementDrift=.5), dict(relativeDrift=.5),
                        dict(tracked=0), dict(quadrants=[0, 300, 50, 90])):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                with patch.dict(entry[1]['features']['background'], changed):
                    verify()
        with self.assertRaises(ValueError):
            verify_reused = dict(entry[0], nearFrameId=idle.pairs[1]['nearFrameId'])
            vision.verify_idle_entry(idle.pairs, [verify_reused]+entry[1:], 's', NEW, 9., current_view=True)
        self.assertEqual(verify(), ref)

    def test_drift_is_bounded_over_the_field_and_between_points(self):
        from learning.m3_sample_registration import _drifts, verify_background
        matrix = cv2.getRotationMatrix2D((960., 540.), 0., 1.00046)
        values = _drifts(matrix)
        self.assertGreater(values['cornerDrift'], .5)
        self.assertLess(values['measurementDrift'], .5)
        self.assertLess(values['relativeDrift'], .5)
        stats = dict(values, matrix=matrix.tolist(), firstGraySha256='a'*64, candidates=120,
                     tracked=120, quadrants=[30]*4)
        verify_background(stats, 'a'*64)
        with self.assertRaises(ValueError):
            verify_background(dict(stats, matrix=np.eye(2, 3).tolist()), 'a'*64)
        # 중심 회전은 영역 안의 점별 이동이 작아도 상대 높이를 바꾼다.
        for transform in (cv2.getRotationMatrix2D((1107.5, 479.5), .038, 1),
                          cv2.getRotationMatrix2D((1587., 737.), .033, 1),
                          np.array([[1., 0., .3], [0., 1., .4]]),
                          np.array([[1., 0., .5], [0., 1., 0.]])):
            with self.assertRaisesRegex(ValueError, 'registration_drift'):
                _drifts(transform)

    def test_current_view_checks_actual_anchor_without_extrapolating_corners(self):
        # 고정점이 5px 오른쪽이면 두 점으로 추정한 배율과 모서리는 이전 정합 한도를 모두 넘는다.
        side, near = sloped()
        shifted = side.copy()
        shifted.paste(side.crop((1510, 670, 1640, 800)), (1515, 670))
        with patch('learning.m3_sample_registration._check_matrix', side_effect=AssertionError):
            idle = self.fit(anchor_dx=5)
            start = vision.measure(shifted, near, VIEW, idle=idle)
            entry = [dict(pair(i), features=start) for i in range(4, 8)]
            ref = vision.verify_idle_entry(idle.pairs, entry, 's', NEW, 9., current_view=True)
            self.assertAlmostEqual(ref['anchorX'], 1589, delta=.1)
            anchor = vision.FixedAnchor(shifted, 'submit', start)
            vision.measure(shifted, near, VIEW, idle=idle, anchor=anchor)
            with self.assertRaises(ValueError):
                vision.measure(side, near, VIEW, idle=idle, anchor=anchor)
        # 탐색 창의 다른 위치에 있는 노란 성분은 고정점으로 채택하지 않는다.
        with self.assertRaisesRegex(ValueError, 'anchor_identity'):
            self.fit(anchor_dx=-15)
        # 개별 좌표가 자세 창 안에 있어도 턱과 끝 표식 사이의 실제 간격은 일치해야 한다.
        with self.assertRaisesRegex(ValueError, 'start_pose'):
            vision.baseline([dict(start, idleReference=dict(ref, sideX=770, markX=803.5))]*4)

    def test_opening_excludes_detached_speckles_but_rejects_two_candidates(self):
        mask = np.zeros((45, 55), np.uint8)
        mask[12:28, 9:25] = 1
        mask[19, 25:30] = 1
        mask[18:21, 30:33] = 1
        self.assertAlmostEqual(_anchor_core_x(mask), 16.5, delta=.05)
        mask[13:26, 30:42] = 1
        with self.assertRaisesRegex(ValueError, 'anchor_core_changed'):
            _anchor_core_x(mask)

    def test_fixed_marker_core_and_raw_coordinates_are_both_checked(self):
        idle = self.fit()
        side, near = sloped()
        start = vision.measure(side, near, VIEW, idle=idle)
        ref = vision.baseline([start]*4)
        anchor = vision.FixedAnchor(side, 'submit', start)
        side.paste((240, 200, 25), (1592, 736, 1598, 737))
        v = vision.measure(side, near, VIEW, idle=idle, anchor=anchor)
        self.assertGreater(v['colorAnchorX'], v['anchorCoreX'])
        self.assertAlmostEqual(v['anchorCoreX'], start['anchorCoreX'], delta=.05)
        self.assertEqual(vision.summarize(ref, [v]*4)['colorAnchorX'], v['colorAnchorX'])
        # 제출 직전과 원본끼리 비교하고, 첫 IDLE 묶음과 같은 방식으로 분리한 중심도 대조한다.
        noise = dict(v, anchorX=1584.08, colorAnchorX=1584.5013, anchorCoreX=1584.22)
        vision.check_motion(ref, noise)
        for change in (dict(anchorCoreX=1584.501), dict(anchorCoreX=None), dict(anchorCoreX=1584.),
                       dict(colorAnchorX=1584.59), dict(anchorY=736.51)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                vision.check_motion(ref, dict(noise, **change))
        shifted, _ = sloped()
        shifted.paste(shifted.crop((1510, 670, 1640, 800)), (1511, 670))
        with self.assertRaises(ValueError):
            vision.measure(shifted, near, VIEW, idle=idle, anchor=anchor)
        with self.assertRaises(ValueError):
            vision.baseline([start, start, dict(start, anchorX=1584.51)])

    def test_changed_pose_before_baseline_and_camera_rotation_afterwards_block(self):
        # 합성 표식은 약 603.84px에서 시작해 +1px이면 시작 허용 범위를 벗어난다.
        for dx, dy in ((4, 0), (0, 1), (0, 2), (0, 5), (0, 24), (0, -9)):
            with self.subTest(dx=dx, dy=dy), self.assertRaises(ValueError):
                self.fit(dy, dx)
        idle = self.fit()
        side, near = sloped()
        for degrees in (.1, -.4):
            rot = cv2.getRotationMatrix2D((1584, 736), degrees, 1.)
            moved = Image.fromarray(cv2.warpAffine(np.asarray(side), rot, side.size))
            with self.assertRaises(ValueError):
                vision.measure(moved, near, VIEW, idle=idle)
        with self.assertRaises(ValueError):
            vision.measure(*sloped(2), VIEW, idle=idle)

    def test_movement_is_never_warped_or_refitted(self):
        idle = self.fit()
        side, near = sloped()
        start = vision.measure(side, near, VIEW, idle=idle)
        ref = vision.baseline([start]*4)
        anchor = vision.FixedAnchor(side, 'dispatch', start)
        def moved(dy):
            return vision.measure(*sloped(dy), VIEW, idle=idle, anchor=anchor)
        last = start
        for dy in (12, 44, 80, 79, 78, 77):
            last = vision.check_motion(ref, moved(dy), last)
            self.assertEqual(last['deltaY'], dy)
            self.assertEqual(ref['idleReference'], last['idleReference'])
        with self.assertRaisesRegex(ValueError, 'reverse_motion'):
            vision.check_motion(ref, moved(76), last)
        for dy, outcome in ((3, 'unresolved'), (4, 'down')):
            report = vision.summarize(ref, [moved(dy)]*4)
            self.assertEqual(report['motion'], outcome)
            self.assertNotIn('sourceSide', report)

    def test_pose_follows_visible_jaw_and_rejects_false_yellow(self):
        idle = self.fit()
        side, near = sloped()
        start = vision.measure(side, near, VIEW, idle=idle)
        ref = vision.baseline([start]*4)
        anchor = vision.FixedAnchor(side, 'dispatch', start)
        def observe(**kw):
            return vision.measure(*sloped(50, steep=True, **kw), VIEW, idle=idle, anchor=anchor)
        sample = observe()
        self.assertGreater(sample['markX']-sample['sideX'], 36)
        self.assertEqual(vision.check_motion(ref, sample, start)['deltaY'], 49)
        self.assertEqual(vision.summarize(ref, [sample]*4)['motion'], 'down')
        for change in (dict(sticker='circle'), dict(sticker='trapezoid'),
                       dict(sticker=None), dict(shift=(-6, 0)),
                       dict(shift=(0, 6)), dict(shift=(15, -10))):
            with self.subTest(change=change), self.assertRaises(ValueError):
                observe(**change)
        for change in (dict(jawPose=None), dict(jawPose=dict(sample['jawPose'], upper=float('nan'))),
                       dict(jawPose=dict(sample['jawPose'], slope=-.1)), dict(markX=sample['markX']-6)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                vision.check_motion(ref, dict(sample, **change), start)
        # 실제 검은 모서리를 지워도 색 중심은 남는다. 다른 색과 중복될 때도 거부한다.
        for rect, color in [((824, 615, 835, 681), (220, 220, 220)),
                            ((781, 630, 798, 646), (240, 200, 25)),
                            ((803, 650, 825, 658), (31, 31, 31))]:
            side, near = sloped(50, steep=True)
            side.paste(color, rect)
            with self.subTest(rect=rect), self.assertRaises(ValueError):
                vision.measure(side, near, VIEW, idle=idle, anchor=anchor)
        with self.assertRaises(ValueError):
            vision.measure(*sloped(50, steep=True), VIEW, idle=idle)

    def test_new_tracker_must_recognize_the_start_before_arming(self):
        side, near = sloped(sticker='circle', shift=(-1, -1))
        # 기존 시작 자세 검사는 통과하지만 하트 표식이 아니다.
        vision.measure(side, near, VIEW)
        with self.assertRaisesRegex(ValueError, 'distal_shape'):
            vision.measure(side, near, VIEW, idle=self.fit())
        idle = vision.IdleReference('s', NEW, 9., current_view=True)
        with self.assertRaisesRegex(ValueError, 'distal_shape'):
            idle.add(side, near, VIEW, pair(0), clock=lambda: 10.)
        self.assertFalse(idle.pairs)

    def test_secondary_yellow_in_old_or_expanded_window_is_ambiguous(self):
        idle = self.fit()
        side, near = sloped()
        start = vision.measure(side, near, VIEW, idle=idle)
        anchor = vision.FixedAnchor(side, 'dispatch', start)
        for box in ((776, 667, 784, 675), (772, 673, 785, 685), (825, 667, 833, 675)):
            side, near = sloped(50)
            side.paste((240, 200, 25), box)
            with self.subTest(box=box), self.assertRaisesRegex(ValueError, 'ambiguous|clipped'):
                vision.measure(side, near, VIEW, idle=idle, anchor=anchor)

        side, near = sloped(50)
        # 붙어 있는 얇은 꼬리가 확장 창에서만 보이면 전체 밀도는 떨어진다.
        for box in ((776, 667, 784, 675), (782, 674, 784, 684), (782, 682, 790, 684)):
            side.paste((240, 200, 25), box)
        with self.assertRaisesRegex(ValueError, 'ambiguous'):
            vision.measure(side, near, VIEW, idle=idle, anchor=anchor)

    def test_only_a_single_fringe_pixel_at_the_measured_edge_can_straddle_it(self):
        mask = np.zeros((57, 64), bool)
        mask[17:29, 22:38] = True
        contour = np.zeros_like(mask, dtype=np.uint8)
        contour[:29] = 255
        normal = np.array([0., 1.])
        mask[29, 22] = True
        self.assertTrue(_inside(mask, contour, .5, normal))
        self.assertFalse(_inside(mask, contour, .49, normal))
        mask[29, 23] = True
        self.assertFalse(_inside(mask, contour, .5, normal))
        mask[29, :] = False
        mask[29, 30] = True
        self.assertFalse(_inside(mask, contour, .5, normal))
        mask[29, 30] = False
        mask[30, 30] = True
        self.assertFalse(_inside(mask, contour, 2., normal))

    def test_start_spacing_uses_spatial_evidence_and_keeps_original_readings(self):
        side, near = sloped()
        idle = vision.IdleReference('s', NEW, 9., current_view=True)
        raw = vision._raw(side, near, VIEW, jaw_detector=vision.start_marker)
        readings = [68.119, 67.375, 68.259, 67.331, 66.890]
        with patch.object(vision, '_raw', side_effect=[dict(raw, span=x) for x in readings]), \
             patch.object(vision, '_start_span', side_effect=[68.15, 68.09, 68.24, 67.97, 68.12]):
            for i in range(4):
                p = pair(i)
                idle.add(side, near, VIEW, p, clock=lambda: p['decidedAt'])
            current = vision.measure(side, near, VIEW, idle=idle)
        self.assertEqual((current['span'], current['startSpan']), (66.890, 68.12))
        self.assertEqual(current['idleReference']['span'], 68)
        for change in (dict(startSpan=66.99), dict(span=66.12), dict(startSpan=float('nan'))):
            with self.assertRaises(ValueError):
                vision.baseline([current, current, dict(current, **change)])
        with self.assertRaisesRegex(ValueError, 'scene_unstable'):
            vision.baseline([current, current, dict(current, span=68.90)])
        shifted = side.copy()
        patch_region = (1154, 334, 1200, 380)
        shifted.paste((225, 225, 225), patch_region)
        shifted.paste(side.crop(patch_region), (1157, 334))
        self.assertGreater(vision._start_span(shifted)-vision._start_span(side), 2)
        with self.assertRaises(ValueError):
            vision.measure(shifted, near, VIEW, idle=self.fit())

    def test_capture_requires_idle_and_never_loads_reference_files(self):
        loop = faults.TrackingFaultTests()
        loop.setUp()
        self.addCleanup(loop.doCleanups)
        loop.plan.update(controllerProfile=M3_SAMPLE_PROFILE, sampleCurrentView=True)
        loop.req = trial_request(NEW, sampling=True)
        with self.assertRaisesRegex(ValueError, 'invalid_m3_current_view'):
            faults.capture(loop.plan, loop.root, 's', loop.stop, loop.box, measure_m3=True)
        with self.assertRaisesRegex(ValueError, 'invalid_m3_current_view'):
            faults.capture(dict(loop.plan, sampleRegistration={}), loop.root, 's', loop.stop, loop.box,
                           measure_m3=True, sample_idle_after=1.)
        start = vision.measure(*textured(), VIEW)
        with patch('learning.m3_sample_registration.Registration.load', side_effect=AssertionError), \
             patch('learning.m3_sample_registration.cv2.warpAffine', side_effect=AssertionError), \
             patch.multiple(faults, _views=sloped, _read=lambda: start, baseline=vision.baseline):
            rows = loop.collect(anchor_box=(1569, 719, 1598, 752), powered=True)
        self.assertFalse((loop.root/'registration.json').exists())
        calibration = json.loads((loop.root/'idle-reference.json').read_bytes())
        vision.verify_idle_entry(calibration, loop.snapshots[:4], 's', NEW, 1., current_view=True)
        self.assertTrue(all(r['fault'] and not r['controlEligible'] for r in rows[4:]))

    def test_three_separate_unused_entries_in_order_only(self):
        case = trial.SampleTests()
        case.setUp()
        self.addCleanup(case.doCleanups)
        def proof(t):
            current = trial.fresh(trial.FRESH, t)
            for k in ('initialCapability', 'capability'):
                current[k]['profile'] = M3_SAMPLE_PROFILE
            return dict(case.proof, current=current)
        def saved(t, session, **extra):
            raw = json.dumps(dict(session=session, after=[], verifiedOff=False, disarmed=False,
                trainingEligible=False, autonomous=False, measurementVerified=False,
                outputWindowVerified=False, sampleStatus='incomplete',
                captureExit='capture_process_failed', error='ValueError', **extra)).encode()
            return dict(prior=proof(t), request=case.request, events_raw=raw,
                        post=dict(read=proof(t+200)['current'], eventsSha256=hashlib.sha256(raw).hexdigest(),
                                  snapshotSha256=digest(case.rows), armAttempted=False, dispatchAttempted=False))
        saved_entries = dict(first=saved(1200, 'a'), second=saved(1800, 'b', idleBoundary=30.),
                             third=saved(2400, 'c', idleBoundary=45.))
        def check(entries):
            return verify_current_entry(case.rows, case.res, proof(3000), **entries)
        self.assertEqual(check(saved_entries), case.request)
        for key in saved_entries:
            bad = deepcopy(saved_entries)
            bad[key]['post']['dispatchAttempted'] = True
            with self.assertRaises(ValueError):
                check(bad)
        for bad in (saved(2050, 'c', idleBoundary=45.), saved(2400, 'a', idleBoundary=45.),
                    saved(2400, 'c', idleBoundary=30.), saved(2400, 'c', idleBoundary=45., armAttempt=46.)):
            with self.assertRaises(ValueError):
                check(dict(saved_entries, third=bad))
        self.assertFalse(case.port.mock_calls)
