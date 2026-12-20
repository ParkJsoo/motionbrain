"""독립 하강의 양안 관측·제출·취소를 장비 없이 합성 장면으로 검사한다."""
from copy import deepcopy
import json
import threading
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

from learning import m3_sample_vision as vision
from learning import m3_visual_measurement as first
from learning import m3_return_vision as returning
from learning.action_execution import M3_SAMPLE_PROFILE
from learning.dual_view_policy import GripperDispatchGate
from learning.m3_feedback import MeasurementFeedback
from learning.m3_trial import trial_request
from learning.open_side_approach import LEGACY_SIDE_VIEW as VIEW, WIDE_SIDE_VIEW
from tests import test_m3_tracking_fault as faults
from tests.test_m3_return_vision import scene as previous_scene
from tests.test_m3_trial import NEW, sample as mock_pair
from tests.test_m3_visual_measurement import _views


def scene(dx=0, dy=0, *, ax=1584, ay=736, mark=(32, 3)):
    side, near = previous_scene(dx-90, dy-20, ax=ax, ay=ay, mark=mark)
    # 합성 전완의 두 녹색 중심 간격을 실측 범위에 맞춘다.
    region = (1159+dx, 337+dy, 1200+dx, 378+dy)
    patch = side.crop(region)
    side.paste((225, 225, 225), region)
    side.paste(patch, (region[0]-2, region[1]))
    return side, near


class SampleVisionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.side, cls.near = scene()
        cls.before = vision.measure(cls.side, cls.near, VIEW)
        cls.ref = vision.baseline([cls.before]*4)
        cls.anchor = vision.FixedAnchor(cls.side, 'a2', cls.before)

    def registered(self, dx=0, dy=0, **kw):
        return vision.measure(*scene(dx, dy, **kw), VIEW, anchor=self.anchor)

    def fitted(self):
        idle = vision.IdleReference('s', NEW, 9.)
        side, near = scene(ax=1585)
        for i in range(4):
            pair = mock_pair(i, 10+i/10)
            idle.add(side, near, VIEW, pair, clock=lambda: pair['decidedAt'])
        features = vision.measure(side, near, VIEW, idle=idle)
        entry = [dict(mock_pair(i, 10+i/10), features=deepcopy(features)) for i in range(4, 8)]
        return idle, entry

    def test_fixed_idle_reference_is_not_recentered_during_motion(self):
        idle, entry = self.fitted()
        ref = vision.verify_idle_entry(idle.pairs, entry, 's', NEW, 9.)
        self.assertEqual(ref['x'], 1585)
        first = entry[0]['features']
        base = vision.baseline([p['features'] for p in entry])
        anchor = vision.FixedAnchor(scene(ax=1585)[0], 'a7', first)
        def moved(dy):
            return vision.measure(*scene(ax=1585, dy=dy), VIEW, idle=idle, anchor=anchor)
        down = vision.check_motion(base, moved(12), first)
        self.assertEqual(down['deltaY'], 12)
        self.assertEqual(down['idleReference'], ref)
        with self.assertRaisesRegex(ValueError, 'reverse_motion'):
            vision.check_motion(base, moved(8), down)
        for fn in (lambda: vision.measure(*scene(ax=1585), VIEW),
                   lambda: vision.measure(*scene(ax=1585, dy=2), VIEW, idle=idle),
                   lambda: vision.measure(*scene(), VIEW, idle=idle, anchor=anchor),
                   lambda: vision.measure(*scene(ax=1585), VIEW, idle=idle, anchor=self.anchor),
                   lambda: vision.check_motion(base, moved(12), self.before),
                   lambda: vision.baseline([first, first, self.before]),
                   lambda: idle.add(*scene(), VIEW, entry[0], clock=lambda: 11.)):
            with self.assertRaises(ValueError):
                fn()

    def test_fit_rejects_stale_repeated_active_or_unsettled_pair_and_changed_view(self):
        for change in (dict(session='x'), dict(activeCommandId='c'), dict(nearFrameId='b0'),
                       dict(frameId='a0'), dict(decidedAt=12.), dict(fault=True)):
            idle = vision.IdleReference('s', NEW, 9.)
            with self.subTest(change=change), self.assertRaises(ValueError):
                for i in range(4):
                    p = mock_pair(i, 10+i/10)
                    if i == 3:
                        p.update(change)
                    idle.add(self.side, self.near, VIEW, p, clock=lambda: p['decidedAt'])
            self.assertFalse(idle.ready)
        for kw in (dict(ax=1586), dict(dy=3), dict(mark=(32, 6))):
            idle = vision.IdleReference('s', NEW, 9.)
            with self.subTest(kw=kw), self.assertRaises(ValueError):
                for i in range(4):
                    p = mock_pair(i, 10+i/10)
                    idle.add(*scene(**kw), VIEW, p, clock=lambda: p['decidedAt'])
            self.assertFalse(idle.ready)

    def test_independent_check_requires_disjoint_pairs_and_bound_reference(self):
        idle, entry = self.fitted()
        for change in (lambda c,e: c.pop(), lambda c,e: e.pop(),
                       lambda c,e: e[0].update(frameId=c[0]['frameId']),
                       lambda c,e: e[3].update(nearFrameId=c[1]['nearFrameId']),
                       lambda c,e: e[0].update(extClock=c[-1]['extClock']),
                       lambda c,e: c[0].update(idleScore=.98),
                       lambda c,e: c[0]['features'].update(span=67.1),
                       lambda c,e: e[2]['features']['idleReference'].update(boot='other')):
            c, e = deepcopy(idle.pairs), deepcopy(entry)
            change(c, e)
            with self.assertRaises(ValueError):
                vision.verify_idle_entry(c, e, 's', NEW, 9.)
        with self.assertRaises(ValueError):
            vision.verify_idle_entry(idle.pairs, entry, 's', NEW, 10.)

    def test_only_span_window_center_is_rounded(self):
        idle = vision.IdleReference('s', NEW, 9.)
        readings = [dict(self.before, span=span) for span in (67.84, 68.93, 68.37, 68.40, 67.06, 66.99)]
        with patch.object(vision, '_raw', side_effect=readings):
            for i in range(4):
                p = mock_pair(i, 10+i/10)
                idle.add(self.side, self.near, VIEW, p, clock=lambda: p['decidedAt'])
            accepted = vision.measure(self.side, self.near, VIEW, idle=idle)
            self.assertEqual(accepted['idleReference']['span'], 68)
            self.assertEqual(accepted['span'], 67.06)
            with self.assertRaisesRegex(ValueError, 'start_pose'):
                vision.measure(self.side, self.near, VIEW, idle=idle)

    def test_powered_capture_keeps_calibration_private_and_latches_active_fault(self):
        loop = faults.TrackingFaultTests()
        loop.setUp()
        self.addCleanup(loop.doCleanups)
        with self.assertRaisesRegex(ValueError, 'invalid_m3_observation_mode'):
            faults.capture(loop.plan, loop.root, 's', loop.stop, loop.box, measure_m3=True,
                           gripper_gate=loop.gate, active_mailbox=loop.active, sample_idle_after=1.)
        loop.plan['controllerProfile'] = M3_SAMPLE_PROFILE
        loop.req = trial_request(NEW, sampling=True)
        with patch.multiple(faults, _views=scene, _read=lambda: self.before, baseline=vision.baseline):
            rows = loop.collect(anchor_box=(1569, 719, 1598, 752), powered=True)
        calibration = json.loads((loop.root/'idle-reference.json').read_bytes())
        self.assertEqual([p['frameId'] for p in calibration], ['side1','side2','side3','side4'])
        self.assertIsNone(rows[0]['previousPair'])
        self.assertEqual([p['frameId'] for p in rows[:4]], ['side5','side6','side7','side8'])
        vision.verify_idle_entry(calibration, loop.snapshots[:4], 's', NEW, 1.)
        self.assertTrue(all(p['fault'] and p['evidenceOnly'] for p in rows[4:]))

    def test_new_start_and_independent_anchor_only(self):
        self.assertEqual((self.ref['sideX'], self.ref['sideY']), (771, 601))
        self.assertEqual(self.ref['sideMode'], vision.START)
        vision.check_motion(self.ref, self.before, self.before)
        end = self.registered()
        self.assertEqual((end['sideMode'], end['anchorFrameId']), (vision.REGISTERED, 'a2'))
        for fn in (lambda: vision.baseline([self.before]*2),
                   lambda: vision.baseline([end]*4),
                   lambda: vision.summarize(self.ref, [self.before]*4),
                   lambda: vision.summarize(self.ref, [end]*2),
                   lambda: vision.check_motion(self.before, end),
                   lambda: vision.check_motion(self.ref, self.before, end),
                   lambda: vision.measure(self.side, self.near, WIDE_SIDE_VIEW),
                   lambda: vision.FixedAnchor(self.side, 'x', end)):
            with self.assertRaises(ValueError):
                fn()

    def test_previous_starts_and_profiles_are_rejected(self):
        for profile, source in ((first, _views), (returning, previous_scene)):
            old, near = source()
            other = profile.measure(old, near, VIEW)
            template = profile.FixedAnchor(old, 'prior', other)
            for fn in (lambda: vision.measure(old, near, VIEW),
                       lambda: vision.baseline([other]*4),
                       lambda: profile.baseline([self.before]*4),
                       lambda: vision.measure(self.side, self.near, VIEW, anchor=template),
                       lambda: profile.measure(old, near, VIEW, anchor=self.anchor)):
                with self.subTest(profile=profile.__name__), self.assertRaises(ValueError):
                    fn()
        # 이전 구도와 현재 기준점·턱 위치를 섞어도 승인하지 않는다.
        for changes in (dict(dx=77, dy=-6, ax=1667, ay=730), dict(dx=77, dy=-6),
                        dict(dx=5, dy=4, ax=1589, ay=739), dict(dx=5, dy=4),
                        dict(ax=1667, ay=730), dict(dx=2), dict(dy=-2), dict(mark=(34, 3)),
                        dict(ax=1583), dict(ay=737)):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                vision.measure(*scene(**changes), VIEW)
        with self.assertRaisesRegex(ValueError, 'scene_unstable'):
            vision.baseline([vision.measure(*scene(dx=x, mark=(32-x, 3)), VIEW) for x in (-1, 0, 1)])

    def test_invisible_marker_or_jaws_and_low_contrast(self):
        for idx, rect in ((0, (790, 583, 820, 625)), (0, (1572, 720, 1603, 755)),
                          (1, (50, 0, 140, 145)), (1, (212, 55, 261, 129))):
            pair = scene()
            pair[idx].paste((225, 225, 225), rect)
            with self.subTest(rect=rect), self.assertRaises(ValueError):
                vision.measure(*pair, VIEW, anchor=self.anchor)
        pixels = np.array(self.side)
        zone = pixels[680:788, 1524:1630]
        zone[zone[:, :, 0] == 225] = 194
        side = Image.fromarray(pixels)
        with self.assertRaisesRegex(ValueError, 'anchor_contrast'):
            vision.FixedAnchor(side, 'low', vision.measure(side, self.near, VIEW))

    def test_anchor_fingers_and_marker_must_remain_valid(self):
        s = self.registered()
        for change in (dict(colorAnchorX=1584.5), dict(anchorX=False), dict(anchorY=737),
                       dict(anchorScore=.989), dict(anchorMargin=.009), dict(anchorFrameId='other'),
                       dict(markY=float('nan')), dict(markX=812), dict(span=s['span']+8.01),
                       dict(leftY=113), dict(rightY=107), dict(gap=134)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                vision.check_motion(self.ref, dict(s, **change), s)
        with self.assertRaisesRegex(ValueError, 'anchor_replaced'):
            vision.check_motion(self.ref, dict(s, anchorX=1584.1), self.before)
        with self.assertRaisesRegex(ValueError, 'anchor_replaced'):
            vision.summarize(self.ref, [s, s, dict(s, anchorFrameId='other'), s])

    def test_single_jump_and_cumulative_limits(self):
        s = self.registered()
        for dx, dy, reason in ((0, 70, 'jump'), (69, 0, 'range'), (0, 138, 'range'),
                               (60, 40, 'jump'), (0, -4, 'reverse_motion')):
            with self.subTest(dx=dx, dy=dy), self.assertRaisesRegex(ValueError, reason):
                vision.check_motion(self.ref, self.registered(dx, dy), s)
        last = self.before
        for dy in (55, 100, 133):
            last = vision.check_motion(self.ref, self.registered(dy=dy), last)
        with self.assertRaisesRegex(ValueError, 'range'):
            vision.check_motion(self.ref, self.registered(dy=135), last)

    def test_reverse_limit_tracks_highest_y_and_rejects_invalid_peak(self):
        last = self.before
        for dy in (40, 38, 37):
            last = vision.check_motion(self.ref, self.registered(dy=dy), last)
        self.assertEqual(last['peakY'], 641)
        with self.assertRaisesRegex(ValueError, 'reverse_motion'):
            vision.check_motion(self.ref, self.registered(dy=36), last)
        for bad in (True, float('nan'), 637, 1080):
            with self.assertRaisesRegex(ValueError, 'peak_invalid'):
                vision.check_motion(self.ref, self.registered(dy=37), dict(last, peakY=bad))
        s = self.registered()
        with self.assertRaisesRegex(ValueError, 'reverse_motion'):
            vision.check_motion(self.ref, dict(s, markY=s['markY']-4))

    def test_raw_and_anchor_corrected_reversals_each_use_their_own_peak(self):
        ref = dict(self.ref, markX=802.85, markY=603.75, anchorY=735.75)
        s = self.registered()
        def moved(y, mark, anchor):
            return dict(s, sideY=ref['sideY']+y, markX=ref['markX'],
                        markY=ref['markY']+mark, anchorY=ref['anchorY']+anchor)
        peak = vision.check_motion(ref, moved(20, 20, -.3))
        with self.assertRaisesRegex(ValueError, 'reverse_motion'):
            vision.check_motion(ref, moved(16.5, 15.5, .3), peak)
        # 한 값만 정확히 4px 역전한다. 중간 관측으로 누적 최고점이 지워져서도 안 된다.
        for key, anchor, y, mark in (('peakY', .25, 16, 18), ('peakMarkY', .25, 18, 16),
                                     ('peakRelativeY', -.25, 16.5, 18),
                                     ('peakRelativeMarkY', -.25, 18, 16.5)):
            with self.subTest(key=key):
                peak = vision.check_motion(ref, moved(20, 20, anchor))
                middle = vision.check_motion(ref, moved(18, 18, 0), peak)
                self.assertEqual(middle[key], peak[key])
                vision.check_motion(ref, moved(y+.01, mark+.01, -anchor), middle)
                with self.assertRaisesRegex(ValueError, 'reverse_motion'):
                    vision.check_motion(ref, moved(y, mark, -anchor), middle)
                del middle[key]
                with self.assertRaisesRegex(ValueError, 'peak_invalid'):
                    vision.check_motion(ref, moved(20, 20, 0), middle)

    def test_post_off_comparison_checks_all_pairs_without_arrival_claim(self):
        for dy in (0, 3, 4, 90):
            end = vision.summarize(self.ref, [self.registered(dy=dy)]*4)
            self.assertEqual(end['motion'], 'down' if dy >= 4 else 'unresolved')
            self.assertEqual((end['deltaX'], end['deltaY']), (0, dy))
            self.assertFalse(end['physicalArrivalVerified'])
            self.assertEqual(json.loads(json.dumps(end, allow_nan=False)), end)
        with self.assertRaisesRegex(ValueError, 'scene_unstable'):
            vision.summarize(self.ref, [self.registered()]*3+[self.registered(dy=2)])
        with self.assertRaisesRegex(ValueError, 'tracking_range'):
            vision.summarize(self.ref, [self.registered(dy=134)]*3+[self.registered(dy=135)])

    def test_feedback_checks_fresh_bound_images_and_latches_abort(self):
        req = trial_request(NEW, sampling=True)
        for cause in ('jump', 'stale', 'binding', 'expired'):
            gate = GripperDispatchGate(threading.Event(), threading.Event())
            current = dict(mock_pair(2, 10.1), features=self.before,
                           previousPair=dict(mock_pair(1, 10.), features=self.before))
            now = 10.2
            feedback = MeasurementFeedback(req, 's', lambda: current, faults.mailbox(), gate,
                                           9.2, self.ref, clock=lambda: now, sleep=lambda _: gate.paused.set())
            feedback.guard(req)
            self.assertEqual(feedback(req, 10.2), 'continue')
            now = 10.53
            current = dict(mock_pair(3, 10.4, ack=10.2), features=self.registered(dy=9),
                           activeCommandId=req['commandId'])
            self.assertEqual(feedback(req, 10.2), 'continue')
            self.assertEqual(feedback.trace[-1]['delta']['deltaY'], 9)
            now = 11.1 if cause == 'expired' else 10.7
            current = dict(mock_pair(4, 10.4 if cause == 'stale' else 10.6, ack=10.2),
                           features=self.registered(dy=90 if cause == 'jump' else 11),
                           activeCommandId=trial_request(NEW)['commandId'] if cause == 'binding' else req['commandId'])
            with self.subTest(cause=cause):
                self.assertEqual(feedback(req, 10.2), 'cancel')
                original = feedback.abort
                current = dict(mock_pair(5, 10.62, ack=10.2), features=self.registered(dy=12),
                               activeCommandId=req['commandId'])
                self.assertEqual(feedback(req, 10.2), 'cancel')
                self.assertEqual(feedback.abort, original)
            feedback.close()

    def test_capture_selects_sample_only_and_preserves_fault(self):
        # 기존 합성 촬영 루프의 카메라 입력과 제출 기준을 이 자세로만 바꾼다.
        for matching in (True, False):
            loop = faults.TrackingFaultTests()
            loop.setUp()
            self.addCleanup(loop.doCleanups)
            loop.plan['controllerProfile'] = M3_SAMPLE_PROFILE
            loop.req = trial_request(NEW, sampling=matching)
            with patch.multiple(faults, _views=scene, _read=lambda: self.before, baseline=vision.baseline):
                if not matching:
                    with self.assertRaisesRegex(ValueError, 'm3_unbound_frame'):
                        loop.collect(failure='normal')
                    continue
                rows = loop.collect(anchor_box=(1569, 719, 1598, 752))
            self.assertEqual(rows[0]['features']['sideMode'], vision.START)
            self.assertEqual(rows[1]['trackingFailure']['commandId'], loop.req['commandId'])
            self.assertTrue(all(v['fault'] and v['evidenceOnly'] and not v['trainingEligible']
                                and not v['controlEligible'] for v in rows[1:]))
            self.assertEqual([r['activeCommandId'] for r in rows[-4:]], [None]*4)
