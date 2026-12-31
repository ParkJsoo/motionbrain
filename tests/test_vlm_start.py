"""VLM 시작 검사와 새 관측 경계. 장비나 모델 가중치가 필요 없다."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock

import numpy as np
from PIL import Image

from learning import vlm_start as screen
from learning.instruction_guard import APPROACH
from learning.open_side_approach import LEGACY_SIDE_VIEW
from tests.test_v2_execution import PLAN


def screened_plan():
    return dict(PLAN, taskInstruction=APPROACH, maxActions=1, profiles={'wrist/up': {}},
                external=dict(deviceUniqueId='id', viewConfigurationId=LEGACY_SIDE_VIEW),
                vlmStart=dict(version='single_pillar_v1', modelDir='/example/model'))


class StartTests(unittest.TestCase):
    def setUp(self):
        self.rgb = np.zeros((640, 640, 3), dtype=np.uint8)
        self.rgb[300:420, 250:290] = [255, 0, 90]
        self.target = dict(phrase='pink block', xyxy=[250, 300, 290, 420])

    def test_only_registered_single_approach(self):
        self.assertEqual(screen.validate(screened_plan()), Path('/example/model'))
        for change in (dict(maxActions=True), dict(maxActions=2), dict(taskInstruction='기다려'),
                       dict(profiles={'gripper/close': {}}), dict(phase1M3Pilot=True), dict(tableGrip={}),
                       dict(pickTrial={}), dict(external={}), dict(controllerProfile='other'),
                       dict(vlmStart=dict(version=screen.VERSION, modelDir='dir')),
                       dict(vlmStart=dict(**screened_plan()['vlmStart'], bypass=True))):
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, 'invalid_vlm_start'):
                screen.validate(dict(screened_plan(), **change))

    def test_hand_over_target_and_ambiguous_objects_block(self):
        target = self.target
        for boxes, reason in [([target], 'scene_matches'),
                              ([target, dict(target, phrase='human hand')], 'hand_detected'),
                              ([target, dict(target, phrase='cup')], 'unexpected_object'),
                              ([dict(target, xyxy=[0, 0, 40, 125])], 'target_mismatch'),
                              ([], 'target_missing_or_ambiguous'),
                              ([target, target], 'target_missing_or_ambiguous')]:
            with self.subTest(boxes=boxes):
                self.assertEqual(screen.inspect_scene(self.rgb, lambda _: boxes)['reason'], reason)
        for image in (np.rot90(self.rgb), np.zeros_like(self.rgb)):
            self.assertEqual(screen.inspect_scene(image, lambda _: [target])['reason'],
                             'target_missing_or_ambiguous')

    def run_screen(self, mode):
        with tempfile.TemporaryDirectory() as folder, redirect_stdout(io.StringIO()):
            root = Path(folder)
            now = 1.
            stop = threading.Event()
            camera = Mock(lock=threading.Lock(), frames=[])
            def update():
                nonlocal now
                now += .1
                camera.frames.append(dict(frameId=len(camera.frames), sourceEarliest=now-.01))

            def detect(_):
                nonlocal now
                now += 2
                if mode == 'cancel':
                    stop.set()
                if mode == 'failed':
                    raise ValueError('model_failure')
                if mode == 'timeout':
                    now += 11
                return [] if mode == 'empty' else [self.target]

            def read(_, frame, config):
                nonlocal now
                if mode == 'stale':
                    now += .7
                image = Image.new('RGB', (1920, 1080))
                if not frame['frameId'] or mode != 'changed':
                    image.paste(Image.fromarray(self.rgb).resize((960, 960)), (420, 90))
                return image
            camera.check.side_effect = update
            until = 5 if mode in ('brief', 'budget') else 20
            passed = screen.screen_start(screened_plan(), root, camera, stop, until, read, detect,
                                         executing=mode != 'brief', clock=lambda: now)
            row = json.loads((root/'vlm-start.json').read_bytes())
            self.assertFalse(row['controlEligible'])
            self.assertEqual(passed, mode in ('pass', 'brief'))
            return row

    def test_slow_inference_requires_a_new_frame(self):
        row = self.run_screen('pass')
        self.assertGreater(row['recheckSourceEarliest'], row['answeredAt'])
        self.assertNotEqual(row['frameId'], row['recheckFrameId'])
        self.assertEqual(self.run_screen('brief')['reason'], 'scene_matches')
        self.assertEqual(self.run_screen('budget')['reason'], 'insufficient_capture_budget')
        for mode, reason in [('cancel', 'screen_expired'), ('timeout', 'screen_expired'),
                             ('empty', 'target_missing_or_ambiguous'), ('changed', 'scene_changed')]:
            self.assertEqual(self.run_screen(mode)['reason'], reason)
        for mode, error in [('failed', 'model_failure'), ('stale', 'stale_vlm_start_frame')]:
            with self.assertRaisesRegex(ValueError, error):
                self.run_screen(mode)
