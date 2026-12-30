import unittest
from dataclasses import replace
from unittest.mock import Mock

import numpy as np

from learning import vlm_temporal as temporal


class TemporalTest(unittest.TestCase):
    def setUp(self):
        rgb = np.full((240, 320, 3), 230, np.uint8)
        rgb[120:160, 140:180] = [235, 38, 110]
        rgb[35:112, 100:120] = rgb[35:112, 200:220] = 20
        self.frames = tuple(temporal.GripperFrame(
            'session', 'boot', i, 1 + .2*i, 1.1 + .2*i, 90_000 + 200_000*i, 100_000 + 200_000*i, rgb.copy()
        ) for i in range(5))
        self.side = np.full((540, 320, 3), 230, np.uint8)
        self.side[325:445, 130:170] = [235, 38, 110]
        self.ref = self.side[-300:].copy()
        self.ref[-1, 0] = 228
        self.scores = Mock(return_value=np.array([1., 0., 0.]))

    def read(self, previous=None, current=None):
        return temporal.read_window(
            self.frames[:-1] if previous is None else previous,
            self.frames[-1] if current is None else current, self.side, self.ref,
            self.scores, inverse_temperature=7.)

    def test_stable_and_short_history(self):
        for n in range(5):
            r = self.read(self.frames[4-n:4])
            self.assertEqual(r.reason, 'history_missing' if n < 2 else 'confirmed_opening')
            self.assertEqual(r.pose, 'unknown' if n < 2 else 'near_space')

    def test_onset_motion_persistence_and_blind_spot(self):
        for i, reason in enumerate(('partial_occlusion', 'history_motion',
                                    'occlusion_persists', 'outline_change'), 1):
            self.frames[-i].rgb[120:160, 140:150] = 230
            result = self.read()
            self.assertEqual(result.reason, reason)
            self.assertEqual(result.pose, 'unknown')
            if i == 3:
                self.assertEqual(self.read(self.frames[1:4]).reason, 'outline_change')
        self.frames[0].rgb[120:160, 140:150] = 230
        self.assertEqual(self.read().reason, 'confirmed_opening')

    def test_translation_and_missing_outline_are_not_labelled_occlusion(self):
        self.frames[-1].rgb[120:160, 140:180] = 230
        self.frames[-1].rgb[120:160, 146:186] = [235, 38, 110]
        self.assertEqual(self.read().reason, 'outline_change')
        self.frames[-2].rgb.fill(230)
        self.assertEqual(self.read().reason, 'history_visibility')

    def test_reject_out_of_order_duplicate_and_stale_evidence(self):
        current = self.frames[-1]
        for invalid in (dict(session='other'), dict(boot='other'), dict(index=7),
                        dict(requested_us=700_000), dict(requested_us=650_000),
                        dict(earliest=1.7)):
            self.assertEqual(self.read(current=replace(current, **invalid)).reason, 'history_order')
        self.assertEqual(self.read(self.frames[1:3][::-1]).reason, 'history_order')
        for stale in (dict(latest=2.16), dict(captured_us=1_250_001)):
            self.assertEqual(self.read(current=replace(current, **stale)).reason, 'history_stale')
        with self.assertRaises(ValueError):
            self.read(current=replace(current, latest=np.nan))
        with self.assertRaises(ValueError):
            self.read(current=replace(current, captured_us=890_000))
        with self.assertRaises(ValueError):
            self.read(previous=self.frames)

    def test_stale_earlier_pair_cannot_supply_an_occlusion(self):
        for frame in self.frames[-3:]:
            frame.rgb[120:160, 140:150] = 230
        old = replace(self.frames[0], earliest=.5)
        self.assertEqual(self.read((old, *self.frames[1:4])).reason, 'outline_change')
        self.assertEqual(self.read((old, *self.frames[2:4])).reason, 'history_order')
        self.frames[1].rgb[120:160, 140:150] = 230
        self.assertEqual(self.read((old, *self.frames[1:4])).reason, 'confirmed_opening')

    def test_original_decisions_and_failures_are_preserved(self):
        self.scores.return_value = None
        self.assertEqual(self.read(()).reason, 'roi_missing')
        self.scores.assert_called_once_with()
        self.scores.reset_mock()
        top = self.frames[-1].rgb
        top[112:155, 100:120] = top[112:155, 200:220] = 20
        self.assertEqual(self.read(()).source, 'opencv')
        self.ref.fill(230)
        self.assertEqual(self.read(()).pose, 'invalid')
        self.scores.assert_not_called()
