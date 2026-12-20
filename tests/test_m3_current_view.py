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
from tests import test_m3_sample_trial as trial, test_m3_tracking_fault as faults
from tests.test_m3_sample_registration import textured
from tests.test_m3_sample_vision import VIEW
from tests.test_m3_trial import NEW, sample


def pair(i):
    p = sample(i, 10+i/10)
    del p['features']
    return p


class CurrentViewTests(unittest.TestCase):
    def fit(self, dy=0, dx=0, *, anchor_dx=0):
        side, near = textured(dy)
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
        side, near = textured(-1)
        entry = [dict(pair(i), features=vision.measure(side, near, VIEW, idle=idle)) for i in range(4, 8)]
        def verify():
            return vision.verify_idle_entry(idle.pairs, entry, 's', NEW, 9., current_view=True)
        ref = verify()
        self.assertEqual((ref['sideY'], ref['firstFrameId']), (600, pair(0)['frameId']))
        with self.assertRaises(ValueError):
            vision.verify_idle_entry(idle.pairs, entry, 's', NEW, 9.)
        for changed in (dict(firstGraySha256='x'*64), dict(cornerDrift=.5),
                        dict(tracked=0), dict(quadrants=[0, 300, 50, 90])):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                with patch.dict(entry[1]['features']['background'], changed):
                    verify()
        with self.assertRaises(ValueError):
            verify_reused = dict(entry[0], nearFrameId=idle.pairs[1]['nearFrameId'])
            vision.verify_idle_entry(idle.pairs, [verify_reused]+entry[1:], 's', NEW, 9., current_view=True)
        self.assertEqual(verify(), ref)

    def test_current_view_checks_actual_anchor_without_extrapolating_corners(self):
        # 고정점이 5px 오른쪽이면 두 점으로 추정한 배율과 모서리는 이전 정합 한도를 모두 넘는다.
        side, near = textured()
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

    def test_changed_pose_before_baseline_and_camera_rotation_afterwards_block(self):
        # 합성 장면의 표식은 604px에서 시작하므로 +1이면 603.75px에서 1.25px 벗어난다.
        for dx, dy in ((4, 0), (0, 1), (0, 2), (0, 5), (0, 24), (0, -9)):
            with self.subTest(dx=dx, dy=dy), self.assertRaises(ValueError):
                self.fit(dy, dx)
        idle = self.fit()
        side, near = textured()
        for degrees in (.1, -.4):
            rot = cv2.getRotationMatrix2D((1584, 736), degrees, 1.)
            moved = Image.fromarray(cv2.warpAffine(np.asarray(side), rot, side.size))
            with self.assertRaises(ValueError):
                vision.measure(moved, near, VIEW, idle=idle)
        with self.assertRaises(ValueError):
            vision.measure(*textured(2), VIEW, idle=idle)

    def test_movement_is_never_warped_or_refitted(self):
        idle = self.fit()
        side, near = textured()
        start = vision.measure(side, near, VIEW, idle=idle)
        ref = vision.baseline([start]*4)
        anchor = vision.FixedAnchor(side, 'dispatch', start)
        def moved(dy):
            return vision.measure(*textured(dy), VIEW, idle=idle, anchor=anchor)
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

    def test_start_spacing_uses_spatial_evidence_and_keeps_original_readings(self):
        side, near = textured()
        idle = vision.IdleReference('s', NEW, 9., current_view=True)
        raw = vision._raw(side, near, VIEW)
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
             patch.multiple(faults, _views=textured, _read=lambda: start, baseline=vision.baseline):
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
