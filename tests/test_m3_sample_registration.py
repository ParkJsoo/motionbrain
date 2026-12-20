"""전용 하강의 고정 변환, 두 좌표계의 취소와 이전 미시작 증거를 장비 없이 검증한다."""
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
from learning.m3_sample_registration import Registration, _check_matrix, _consensus, verify_registration
from learning.m3_trial import trial_request, verify_registered_entry
from tests import test_m3_tracking_fault as faults
from tests.test_m3_sample_trial import FRESH, fresh
from tests.test_m3_sample_vision import scene, VIEW
from tests.test_m3_trial import NEW, sample


def textured(dy=0):
    side, near = scene(dy=dy)
    pixels = np.array(side)
    rng = np.random.default_rng(42)
    for start in (0, 1700):
        texture = rng.integers(110, 225, size=(1080, 200), dtype=np.uint8)
        pixels[:, start:start+200] = cv2.GaussianBlur(texture, (5, 5), 1.)[:, :, None]
    # 카메라 점상 분포를 모사한다. 이상적인 계단 경계는 왕복 보간만으로도 정합이 거부된다.
    zone = pixels[670:800, 1510:1640]
    zone[:] = cv2.GaussianBlur(zone, (7, 7), .75)
    return Image.fromarray(pixels), near


def transform(image, scale, degrees):
    matrix = cv2.getRotationMatrix2D((960, 540), degrees, scale)
    pixels = cv2.warpAffine(np.asarray(image), matrix, image.size, borderMode=cv2.BORDER_REPLICATE)
    return Image.fromarray(pixels)


class RegistrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.side, cls.near = textured()

    def registration(self):
        return Registration([self.side]*4, {}, 's', NEW)

    def test_small_camera_change_is_frozen_and_larger_change_is_rejected(self):
        current = transform(self.side, 1.002, .05)
        reg = self.registration()
        image, source = reg.apply(current, 'first')
        matrix = np.asarray(reg.record['matrix'])
        self.assertAlmostEqual(np.linalg.norm(matrix[:, 0]), 1.002, delta=.0002)
        self.assertAlmostEqual(np.degrees(np.arctan2(matrix[1, 0], matrix[0, 0])), -.05, delta=.005)
        with patch('learning.m3_sample_registration._consensus', side_effect=AssertionError):
            image, changed = reg.apply(transform(textured(20)[0], 1.002, .05), 'next')
            self.assertEqual(changed['registrationSha256'], source['registrationSha256'])
            self.assertGreater(changed['sideY']-source['sideY'], 18)
            self.assertAlmostEqual(vision._raw(image, self.near, VIEW)['sideY'], 621, delta=1)
            with self.assertRaises(ValueError):
                reg.apply(self.side, 'drift')
            pivot = cv2.getRotationMatrix2D((1585, 736), .4, 1.)
            rotated = Image.fromarray(cv2.warpAffine(np.asarray(current), pivot, current.size))
            with self.assertRaises(ValueError):
                reg.apply(rotated, 'pivot')
        for scale, degrees in ((1.007, 0), (1., .18)):
            with self.assertRaises(ValueError):
                self.registration().apply(transform(self.side, scale, degrees), 'outside')
        with self.assertRaises(ValueError):
            Registration([scene()[0]]*4, {}, 's', NEW)

    def test_invalid_transform_or_background_fails_closed(self):
        identity = np.eye(2, 3)
        for matrix in ([[1, .001, 0], [0, 1, 0]], [[1, 0, 7], [0, 1, 0]],
                       [[1, 0, 0], [0, float('nan'), 0]]):
            with self.assertRaises(ValueError):
                _check_matrix(np.array(matrix))
        shifted = identity.copy()
        shifted[0, 2] = 1
        with self.assertRaisesRegex(ValueError, 'disagreement'):
            _consensus([identity]*3+[shifted])
        with self.assertRaises(ValueError):
            self.registration().apply(scene()[0], 'covered')

    def test_corrected_and_original_peaks_and_endpoint_must_both_pass(self):
        reg = self.registration()
        idle = vision.IdleReference('s', NEW, 9.)
        for i in range(4):
            pair = sample(i, 10+i/10)
            im, source = reg.apply(self.side, pair['frameId'])
            idle.add(im, self.near, VIEW, pair, source=source, clock=lambda: pair['decidedAt'])
        verify_registration(reg.record, {}, idle.pairs, 's', NEW)
        start = vision.measure(im, self.near, VIEW, idle=idle, source=source)
        base = vision.baseline([start]*4)
        anchor = vision.FixedAnchor(im, 'a7', start)
        def frame(y):
            image, raw = reg.apply(textured(y)[0], 'moving')
            return vision.measure(image, self.near, VIEW, idle=idle, anchor=anchor, source=raw)
        high = vision.check_motion(base, frame(20), start)
        for key in ('sideY', 'markY'):
            for original in (True, False):
                reverse = frame(17)
                (reverse['sourceSide'] if original else reverse)[key] -= 1
                with self.assertRaisesRegex(ValueError, 'reverse_motion'):
                    vision.check_motion(base, reverse, high)
        end = frame(4)
        self.assertEqual(vision.summarize(base, [end]*4)['motion'], 'down')
        end['sourceSide']['sideY'] -= 1
        self.assertEqual(vision.summarize(base, [end]*4)['motion'], 'unresolved')
        end['sourceSide']['registrationSha256'] = '0'*64
        with self.assertRaisesRegex(ValueError, 'reference_changed'):
            vision.check_motion(base, end)
        with self.assertRaises(ValueError):
            verify_registration(reg.record, {}, idle.pairs, 'other', NEW)
        with self.assertRaises(ValueError):
            verify_registration(reg.record, {'different': True}, idle.pairs, 's', NEW)
        changed = deepcopy(reg.record)
        changed['matrix'][0][2] += .5
        with self.assertRaises(ValueError):
            verify_registration(changed, {}, idle.pairs, 's', NEW)

    def test_capture_uses_same_binding_and_latches_loss(self):
        loop = faults.TrackingFaultTests()
        loop.setUp()
        self.addCleanup(loop.doCleanups)
        loop.plan.update(controllerProfile=M3_SAMPLE_PROFILE, sampleRegistration={})
        loop.req = trial_request(NEW, sampling=True)
        before = vision.measure(self.side, self.near, VIEW)
        with patch.object(Registration, 'load', return_value=self.registration()), patch.multiple(
                faults, _views=textured, _read=lambda: before, baseline=vision.baseline):
            rows = loop.collect(anchor_box=(1569, 719, 1598, 752), powered=True)
        cal = json.loads((loop.root/'idle-reference.json').read_bytes())
        record = json.loads((loop.root/'registration.json').read_bytes())
        verify_registration(record, {}, cal, 's', NEW)
        vision.verify_idle_entry(cal, loop.snapshots[:4], 's', NEW, 1.)
        self.assertTrue(all(p['features']['sourceSide']['registrationSha256'] == digest(record)
                            for p in rows[:4]))
        self.assertTrue(all(p['fault'] and not p['controlEligible'] for p in rows[4:]))
        with self.assertRaisesRegex(ValueError, 'idle_required'):
            faults.capture(loop.plan, loop.root, 's', loop.stop, loop.box)


class RegisteredEntryTests(unittest.TestCase):
    def test_both_prearm_stops_and_order_are_mandatory(self):
        from tests.test_m3_sample_trial import SampleTests
        case = SampleTests()
        case.setUp()
        self.addCleanup(case.doCleanups)
        def reading(t):
            result = fresh(FRESH, t)
            for k in ('initialCapability', 'capability'):
                result[k]['profile'] = M3_SAMPLE_PROFILE
            return result
        def saved(t, session, **extra):
            raw = json.dumps(dict(session=session, after=[], verifiedOff=False, disarmed=False,
                trainingEligible=False, autonomous=False, measurementVerified=False,
                outputWindowVerified=False, sampleStatus='incomplete',
                captureExit='capture_process_failed', error='ValueError', **extra)).encode()
            return dict(prior=dict(case.proof, current=reading(t)), request=case.request, events_raw=raw,
                        post=dict(read=reading(t+200), eventsSha256=hashlib.sha256(raw).hexdigest(),
                                  snapshotSha256=digest(case.rows), armAttempted=False, dispatchAttempted=False))
        first, second = saved(1200, 's'), saved(2000, 't', idleBoundary=42.)
        def verify(a, b):
            return verify_registered_entry(case.rows, case.res, dict(case.proof, current=reading(2600)),
                                           first=a, second=b)
        self.assertEqual(verify(first, second), case.request)
        for bad in (saved(1400, 't', idleBoundary=42.), saved(2000, 's', idleBoundary=42.),
                    saved(2000, 't', idleBoundary=True), saved(2000, 't'),
                    saved(2000, 't', idleBoundary=42., armAttempt=43.),
                    dict(second, post=dict(second['post'], dispatchAttempted=True))):
            with self.assertRaises(ValueError):
                verify(first, bad)
        with self.assertRaises(ValueError):
            verify(saved(1200, 's', idleBoundary=1.), second)
        self.assertFalse(case.port.mock_calls)
