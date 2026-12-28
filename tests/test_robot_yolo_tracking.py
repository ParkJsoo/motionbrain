from dataclasses import asdict, replace
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from learning import robot_yolo as data
from learning.robot_scale_check import recheck, scaled_view, unpad
from learning.robot_yolo_tracking import PillarTracker, localize
from learning.yolo_tracking import Box
from tools import replay_robot_yolo_tracking as replay


class PillarTrackingTest(unittest.TestCase):
    def setUp(self):
        self.image = np.full((640, 640, 3), 190, np.uint8)
        self.image[180:300, 240:280] = (107, 30, 200)
        self.image[215:234, 240:280] = 20
        self.pillar = Box('pink_pillar', 240, 180, 40, 120, .82)
        self.other = Box('gripper', 285, 104, 140, 120, .89)
        self.false = replace(self.pillar, x=450, score=.96)

    def test_jaw_gap_color_localization_and_higher_score_distractor(self):
        candidate = replace(self.pillar, x=227, y=167, h=110)
        self.assertEqual(localize(self.image, candidate), self.pillar)
        detections = [self.other, self.false, candidate]
        self.assertIn(self.false, replay.top_one(detections))
        boxes, source = PillarTracker().step(0, 0., self.image, detections)
        self.assertEqual(boxes, [self.pillar, self.other])
        self.assertEqual(source, 'yolo_color')

    def test_distinct_pillars_or_truncated_silhouette_do_not_produce_a_track(self):
        tracker = PillarTracker()
        tracker.step(0, 0., self.image, [self.pillar])
        self.image[:, 450:490] = self.image[:, 240:280]
        boxes, source = tracker.step(1, .1, self.image, [self.pillar, self.false])
        self.assertEqual((boxes, source), ([], 'ambiguous_or_rejected'))
        self.assertEqual(tracker.step(2, .2, self.image, [self.other])[0], [self.other])
        self.image[:, :40] = self.image[:, 240:280]
        self.assertIsNone(localize(self.image, replace(self.pillar, x=0)))

    def test_confident_box_survives_adjacent_pink_finger_without_expansion(self):
        self.image[172:222, 208:246] = (107, 30, 200)
        sure = replace(self.pillar, score=.90)
        before = PillarTracker(prefer_yolo=False)
        self.assertEqual(before.step(0, 0., self.image, [sure])[0], [])
        tracker = PillarTracker()
        self.assertEqual(tracker.step(0, 0., self.image, [sure, self.other]),
                         ([sure, self.other], 'yolo'))
        with patch('learning.robot_yolo_tracking.propagate') as flow:
            weak = replace(sure, score=float(np.nextafter(np.float32(.90), np.float32(0))))
            self.assertEqual(tracker.step(1, .1, self.image, [weak])[0], [])
            self.assertEqual(tracker.step(2, .2, self.image, [])[0], [])
            flow.assert_not_called()

    def test_high_score_needs_current_color_and_does_not_override_ambiguity(self):
        tracker = PillarTracker()
        sure = replace(self.pillar, score=.96)
        self.assertEqual(tracker.step(0, 0., self.image, [self.false])[0], [])
        self.image[:, 450:490] = self.image[:, 240:280]
        self.assertEqual(tracker.step(1, .1, self.image, [sure, self.false])[0], [])
        self.assertEqual(tracker.step(2, .2, self.image, [sure, self.pillar]),
                         ([sure], 'yolo'))
        with patch('learning.robot_yolo_tracking.propagate', return_value=sure) as flow:
            boxes, source = tracker.step(3, .3, self.image, [self.other])
            flow.assert_called_once()
            self.assertEqual((boxes, source), ([replace(sure, score=None), self.other], 'flow_color'))

    def test_top_one_and_tracking_keep_all_gripper_candidates(self):
        grippers = [self.other, replace(self.other, x=30, score=.7)]
        raw = [self.pillar, self.false, *grippers]
        self.assertEqual(replay.top_one(raw), [self.false, *grippers])
        self.assertEqual(replay.top_one(grippers), grippers)
        self.assertEqual(PillarTracker().step(0, 0., self.image, raw)[0], [self.pillar, *grippers])

    def test_weak_color_requires_a_continuous_track_and_never_extends_flow(self):
        tracker = PillarTracker(recover=True)
        weak = replace(self.pillar, score=.55)
        self.assertFalse(tracker.step(0, 0., self.image, [weak])[0])
        tracker.step(1, .1, self.image, [self.pillar])
        with patch('learning.robot_yolo_tracking.propagate') as flow:
            for i, t in enumerate([.3, .5, .7], 2):
                self.assertEqual(tracker.step(i, t, self.image, [weak]), ([weak], 'weak_color'))
            self.assertEqual(tracker.step(5, .8, self.image, []), ([], 'missing'))
            flow.assert_not_called()
        tracker.step(6, .9, self.image, [self.pillar])
        self.assertFalse(tracker.step(8, 1., self.image, [weak])[0])
        tracker.step(9, 1.1, self.image, [self.pillar])
        self.assertFalse(tracker.step(10, 1.46, self.image, [weak])[0])

    def test_weak_candidates_cannot_override_strong_rejections_or_change_object(self):
        tracker = PillarTracker(recover=True)
        weak = replace(self.pillar, score=.60)
        tracker.step(0, 0., self.image, [self.pillar])
        self.assertFalse(tracker.step(1, .1, self.image, [self.false, weak])[0])
        tracker.step(2, .2, self.image, [self.pillar])
        self.image[:, 450:490] = self.image[:, 240:280]
        self.assertFalse(tracker.step(3, .3, self.image, [replace(self.false, score=.61)])[0])
        tracker.step(4, .4, self.image, [self.pillar])
        self.assertFalse(tracker.step(5, .5, self.image * 0, [weak])[0])

    def test_gripper_recovery_checks_overlap_and_expires_at_the_original_anchor(self):
        tracker = PillarTracker(recover=True)
        near = replace(self.other, score=.55, x=300)
        watch = replace(near, x=100, score=.64)
        self.assertFalse(tracker.step(0, 0., self.image, [near])[0])
        tracker.step(1, .1, self.image, [self.other])
        self.assertFalse(tracker.step(2, .2, self.image, [near])[0])
        for i, t in enumerate([.3, .6, .8], 3):
            tracker.step(i, t, self.image, [self.other])
        for i, t in enumerate([1., 1.3], 6):
            self.assertEqual(tracker.step(i, t, self.image, [watch, near])[0], [near])
        self.assertFalse(tracker.step(8, 1.31, self.image, [near])[0])
        for bad in ([near, replace(near, x=280)], [replace(near, score=.549)], [watch], []):
            tracker = PillarTracker(recover=True)
            for i in range(3):
                tracker.step(i, i/4, self.image, [self.other])
            self.assertFalse(tracker.step(3, .6, self.image, bad)[0])
            self.assertFalse(tracker.step(4, .7, self.image, [near])[0])

    def test_opposite_halves_of_one_anchor_cannot_form_a_weak_gripper_track(self):
        tracker = PillarTracker(recover=True)
        left = replace(self.other, w=70, score=.60)
        right = replace(left, x=left.x+left.w)
        for i in range(3):
            tracker.step(i, i/4, self.image, [self.other])
        self.assertEqual(tracker.step(3, .6, self.image, [left])[0], [left])
        self.assertFalse(tracker.step(4, .7, self.image, [right])[0])
        self.assertFalse(tracker.step(5, .8, self.image, [left])[0])

    def test_new_gripper_location_must_earn_its_own_confirmation_time(self):
        tracker = PillarTracker(recover=True)
        for i in range(3):
            tracker.step(i, i/4, self.image, [self.other])
        watch = replace(self.other, y=12)
        for i, t in enumerate([.6, .8, 1.], 3):
            tracker.step(i, t, self.image, [watch])
        self.assertFalse(tracker.step(6, 1.1, self.image, [replace(watch, score=.60)])[0])

    def test_decimal_limits_are_inclusive_without_extending_the_window(self):
        for at, expected in [(1.1, 'local_color'), (1.100000001, 'missing')]:
            tracker = PillarTracker(use_flow=False)
            tracker.step(0, .6, self.image, [self.pillar])
            tracker.step(1, .85, self.image, [])
            self.assertEqual(tracker.step(2, at, self.image, [])[1], expected)
        for at, expected in [(.55, 'local_color'), (.550000001, 'missing')]:
            tracker = PillarTracker(use_flow=False)
            tracker.step(0, .2, self.image, [self.pillar])
            self.assertEqual(tracker.step(1, at, self.image, [])[1], expected)

    def test_actual_optical_flow_and_fresh_color_follow_translation(self):
        # Textured object and jaw, with the hue mask unchanged on the pillar.
        rng = np.random.default_rng(73)
        self.image[180:300, 240:280, 2] = rng.integers(150, 240, (120, 40))
        self.image[215:234, 240:280] = 20
        tracker = PillarTracker()
        tracker.step(0, 0., self.image, [self.pillar, self.other])
        moved = cv2.warpAffine(self.image, np.float32([[1, 0, 6], [0, 1, 3]]), (640, 640))
        boxes, source = tracker.step(1, .13, moved, [self.other])
        self.assertEqual(source, 'flow_color')
        self.assertEqual(boxes, [replace(self.pillar, x=246, y=183, score=None), self.other])

    def test_flow_alone_or_color_alone_cannot_fill_a_gap_in_combined_mode(self):
        with patch('learning.robot_yolo_tracking.propagate') as move:
            for frame, proposal in [(self.image, None), (self.image * 0, self.pillar)]:
                tracker = PillarTracker()
                tracker.step(0, 0., self.image, [self.pillar])
                move.return_value = proposal
                self.assertEqual(tracker.step(1, .1, frame, []), ([], 'missing'))
                self.assertEqual(tracker.step(2, .2, self.image, []), ([], 'missing'))

    def test_expiry_uses_last_detection_and_resets_on_failure_or_discontinuity(self):
        tracker = PillarTracker(use_flow=False)
        self.assertEqual(tracker.step(0, 0., self.image, []), ([], 'missing'))
        tracker.step(1, .1, self.image, [self.pillar])
        for i, timestamp in [(2, .3), (3, .6)]:
            boxes, source = tracker.step(i, timestamp, self.image, [])
            self.assertEqual(source, 'local_color')
            self.assertIsNone(boxes[0].score)
        self.assertEqual(tracker.step(4, .61, self.image, []), ([], 'missing'))
        tracker.step(5, .7, self.image, [self.pillar])
        self.assertEqual(tracker.step(7, .8, self.image, []), ([], 'missing'))
        tracker.step(8, .9, self.image, [self.pillar])
        self.assertEqual(tracker.step(9, 1.30, self.image, []), ([], 'missing'))
        for index, seconds in [(9, 2.), (10, 1.), (10, np.nan)]:
            with self.assertRaises(ValueError):
                tracker.step(index, seconds, self.image, [])
        self.assertEqual(tracker.step(10, 1.4, self.image, [self.pillar])[0], [self.pillar])

    def test_misses_and_empty_runs_are_different_from_position_errors(self):
        truth = [[self.pillar, self.other]] * 6
        predictions = [[self.pillar, self.false], [], [], [self.false], [], [self.pillar]]
        stats = replay.summarize(truth, predictions)['classes']['pink_pillar']
        self.assertEqual([stats[k] for k in ('emptyFrames', 'gapRuns', 'longestGap',
                                            'multipleFrames', 'hits', 'missed', 'extra')],
                         [3, 2, 2, 1, 2, 4, 2])


class ScaleCheckTest(unittest.TestCase):
    def setUp(self):
        self.image = np.full((640, 640, 3), 190, np.uint8)
        self.image[180:300, 240:280] = (107, 30, 200)
        self.p = Box('pink_pillar', 240, 180, 40, 120, .51)
        self.g = Box('gripper', 300, 200, 140, 100, .52)
        self.p2 = Box('pink_pillar', 248, 194, 36, 108, .88)
        self.g2 = Box('gripper', 302, 212, 126, 90, .61)
        self.verifier = Mock()
        self.verifier.filter.side_effect = lambda im, boxes: boxes

    def test_single_extra_call_both_classes_and_no_reuse_as_history(self):
        detect = Mock(return_value=[self.p2, self.g2])
        initial = []
        output, extra = recheck(self.image, [self.p, self.g], initial, self.verifier, detect)
        self.assertEqual(initial, [])
        self.assertEqual(output, [replace(self.p, score=.88), replace(self.g, score=.61)])
        self.assertEqual(extra, detect.return_value)
        detect.assert_called_once()
        np.testing.assert_array_equal(detect.call_args.args[0], scaled_view(self.image))
        self.assertEqual(unpad(self.g2), output[1])

    def test_do_not_run_on_existing_box_missing_evidence_or_rejected_shape(self):
        detect = Mock()
        for raw, existing in [([self.p, self.g], [self.g, self.p]), ([], []),
                              ([replace(self.g, score=.49)], []), ([replace(self.p, x=20)], [])]:
            self.assertEqual(recheck(self.image, raw, existing, self.verifier, detect),
                             (existing, None))
        self.verifier.filter.return_value = []
        self.verifier.filter.side_effect = None
        self.assertEqual(recheck(self.image, [self.g], [], self.verifier, detect), ([], None))
        detect.assert_not_called()

    def test_reject_padding_ambiguity_weak_overlap_and_class_change(self):
        for extra in ([], [self.p2], [self.g2, self.g2], [replace(self.g2, score=.54)],
                      [replace(self.g2, x=323)], [replace(self.g2, y=12)]):
            output, _ = recheck(self.image, [self.g], [self.p], self.verifier, lambda im: extra)
            self.assertEqual(output, [self.p])
        self.verifier.filter.side_effect = [[self.g], []]
        output, _ = recheck(self.image, [self.g], [], self.verifier, lambda im: [self.g2])
        self.assertEqual(output, [])


class ReplayTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        (self.root / 'crops').mkdir()
        labels = data.parse_boxes(b'0 .25 .5 .1 .25\n1 .75 .5 .2 .25')
        self.rows = []
        for i in range(2):
            frame = np.full((640, 640, 3), i, np.uint8)
            frame[240:400, 128:192] = (100, 30, 221)
            png = cv2.imencode('.png', frame)[1].tobytes()
            (self.root / 'crops' / f'{i:04}.png').write_bytes(png)
            self.rows.append(dict(index=i, elapsed=i/10, sha256=data.sha(png),
                                  sourceSha256=data.sha(str(i).encode()),
                                  truth=[asdict(b) for b in labels]))
        self.doc = dict(rows=self.rows, frames=2, classes=data.CLASSES, size=640, crop=data.CROP)

    def test_bad_sequence_or_changed_pixels_fail(self):
        for fields in (dict(index=0), dict(elapsed=0), dict(elapsed=float('inf')),
                       dict(sourceSha256=self.rows[0]['sourceSha256']), dict(truth=[]),
                       dict(sha256=data.sha(b'changed'))):
            second = dict(self.rows[1], **fields)
            with self.assertRaises(ValueError):
                list(replay.frames(self.root, dict(self.doc, rows=[self.rows[0], second])))
        with self.assertRaises(ValueError):
            list(replay.frames(self.root, dict(self.doc, frames=3)))

    def test_all_comparisons_share_one_forward_per_frame_and_keep_raw_predictions(self):
        data.write(self.root / 'manifest.json', self.doc)
        (self.root / 'model.onnx').write_bytes(b'net')
        data.write(self.root / 'trained.json',
                   dict(sha256=data.sha(b'net'), plan=dict(classes=data.CLASSES,
                                                           nms=data.NMS, score=data.SCORE)))
        raw = np.zeros((1, 25200, 7), np.float32)
        raw[0, :2] = [[160, 320, 64, 160, 1, .90, 0], [480, 320, 128, 160, 1, 0, .8]]
        out = self.root / 'run'
        with patch.object(replay, 'runtime') as create:
            net = create.return_value
            net.info = dict(provider='CPUExecutionProvider')
            weak = raw.copy()
            weak[0, :2, 4] = .71
            net.session.run.side_effect = [[raw], [raw], [weak]]
            result = replay.replay(self.root, self.root, out, 'ort-cpu')
            self.assertEqual(net.session.run.call_count, 3)
            self.assertEqual(result['results']['raw']['bothWithoutExtras'], 1)
            self.assertEqual(result['yoloPriority'], .9)
            self.assertEqual(result['sources']['combined']['yolo'], 1)
            self.assertEqual(result['sources']['colorFirst']['yolo_color'], 1)
            self.assertFalse(result['controlEligible'])
            records = [json.loads(s) for s in data.read(out / 'predictions.jsonl',
                                                       result['predictionsSha256']).splitlines()]
            self.assertFalse(records[1]['boxes']['raw'])
            self.assertEqual(result['results']['recovered']['bothWithoutExtras'], 1)
            self.assertEqual(len(records[1]['boxes']['recovered']), 1)
            self.assertEqual(records[1]['sources']['recovered'], 'weak_color')
            self.assertEqual(len(records[1]['boxes']['lowerCutoff']), 2)
            self.assertEqual(records[1]['sources']['local'], 'local_color')
            self.assertIsNone(records[1]['boxes']['local'][0]['score'])
            with self.assertRaises(FileExistsError):
                replay.replay(self.root, self.root, out, 'ort-cpu')

    def test_optional_gripper_checks_are_independent_and_reject_train_overlap(self):
        data.write(self.root / 'manifest.json', self.doc)
        (self.root / 'model.onnx').write_bytes(b'net')
        data.write(self.root / 'trained.json',
                   dict(sha256=data.sha(b'net'), plan=dict(classes=data.CLASSES, source={},
                                                           nms=data.NMS, score=data.SCORE)))
        raw = np.zeros((1, 25200, 7), np.float32)
        raw[0, :2] = [[160, 320, 64, 160, 1, .9, 0], [480, 320, 128, 160, 1, 0, .8]]
        with patch.object(replay, 'runtime') as create, patch.object(replay, 'GripperVerifier') as fit:
            net = create.return_value
            net.info = dict(provider='CPUExecutionProvider')
            net.session.run.return_value = [raw]
            fit.return_value.training_hashes = set()
            fit.return_value.info = {}
            fit.return_value.filter.side_effect = lambda im, boxes: [b for b in boxes if b.label == 'pink_pillar']
            result = replay.replay(self.root, self.root, self.root / 'run', 'ort-cpu', self.root)
            self.assertEqual(net.session.run.call_count, 3)
            self.assertEqual(result['results']['recovered']['bothWithoutExtras'], 2)
            self.assertEqual(result['scaleCheckCalls'], 0)
            for name in ('verified', 'cameraOnly', 'scaleCheck'):
                self.assertEqual(result['results'][name]['bothWithoutExtras'], 0)
                self.assertEqual(result['results'][name]['classes']['pink_pillar']['hits'], 2)
            fit.return_value.training_hashes.add(self.rows[0]['sourceSha256'])
            with self.assertRaisesRegex(ValueError, 'overlaps'):
                replay.replay(self.root, self.root, self.root / 'bad', 'ort-cpu', self.root)

    def test_secondary_forward_does_not_seed_the_next_frame(self):
        data.write(self.root / 'manifest.json', self.doc)
        (self.root / 'model.onnx').write_bytes(b'net')
        data.write(self.root / 'trained.json',
                   dict(sha256=data.sha(b'net'), plan=dict(classes=data.CLASSES, source={},
                                                           nms=data.NMS, score=data.SCORE)))
        raw = np.zeros((1, 25200, 7), np.float32)
        raw[0, :2] = [[160, 320, 64, 160, 1, .52, 0], [480, 320, 128, 160, 1, 0, .52]]
        scaled = np.zeros_like(raw)
        scaled[0, :2] = [[176, 320, 57.6, 144, 1, .8, 0], [464, 320, 115.2, 144, 1, 0, .8]]
        with patch.object(replay, 'runtime') as create, patch.object(replay, 'GripperVerifier') as fit:
            net = create.return_value
            net.info = dict(provider='CPUExecutionProvider')
            net.session.run.side_effect = [[raw], [raw], [scaled], [np.zeros_like(raw)]]
            fit.return_value.training_hashes = set()
            fit.return_value.info = {}
            fit.return_value.filter.side_effect = lambda im, boxes: boxes
            result = replay.replay(self.root, self.root, self.root / 'retry', 'ort-cpu', self.root)
            self.assertEqual(net.session.run.call_count, 4)
            self.assertEqual(result['scaleCheckCalls'], 1)
            self.assertEqual(result['results']['verified']['bothWithoutExtras'], 0)
            self.assertEqual(result['results']['scaleCheck']['bothWithoutExtras'], 1)
            self.assertEqual(result['results']['scaleCheck']['classes']['pink_pillar']['hits'], 1)

    def test_geometry_only_times_secondary_forward_and_preserves_boxes(self):
        data.write(self.root / 'manifest.json', self.doc)
        (self.root / 'model.onnx').write_bytes(b'net')
        data.write(self.root / 'trained.json',
                   dict(sha256=data.sha(b'net'), plan=dict(classes=data.CLASSES, source={},
                                                           nms=data.NMS, score=data.SCORE)))
        out = self.root / 'geometry'
        for flags in (dict(geometry_only=True), dict(fast_prediction=True)):
            with self.assertRaises(ValueError):
                replay.replay(self.root, self.root, out, 'ort-cpu', **flags)
            self.assertFalse(out.exists())
        raw = np.zeros((1, 25200, 7), np.float32)
        raw[0, 0] = [480, 320, 128, 160, 1, 0, .52]
        scaled = np.zeros_like(raw)
        scaled[0, 0] = [464, 320, 115.2, 144, 1, 0, .8]
        with patch.object(replay, 'runtime') as create, patch.object(replay, 'GripperVerifier') as fit, \
                patch.object(data, 'dataset', return_value=({'train': []}, {})), \
                patch.object(replay, 'GripperGeometry') as geometry, \
                patch.object(replay, 'perf_counter_ns', side_effect=range(0, 100_000_000, 1_000_000)):
            net = create.return_value
            net.info = dict(provider='CPUExecutionProvider')
            net.session.run.side_effect = [[raw], [raw], [scaled], [np.zeros_like(raw)]]
            fit.return_value.training_hashes = set()
            fit.return_value.info = {}
            fit.return_value.filter.side_effect = lambda im, boxes: boxes
            geometry.return_value.refine_frame.side_effect = lambda im, boxes, props: boxes
            result = replay.replay(self.root, self.root, out, 'ort-cpu', self.root, ['jaw'],
                                   geometry_only=True)
        fit.assert_called_once()
        self.assertEqual(set(result['results']), {'verified', 'scaleCheck', 'geometry'})
        self.assertNotIn('combined', result)
        self.assertEqual(result['results']['scaleCheck'], result['results']['geometry'])
        self.assertEqual(result['scaleCheckCalls'], 1)
        self.assertEqual(net.session.run.call_count, 4)
        rows = [json.loads(line) for line in data.read(out / 'predictions.jsonl').splitlines()]
        times = [row['pipelineMs'] for row in rows]
        self.assertEqual([t['forward'] for t in times], [2., 1.])
        for t in times:
            self.assertEqual(t['total'], t['input'] + t['forward'] + t['postprocess'])
        self.assertEqual(result['processingFps'], 2000 / sum(t['total'] for t in times))

    def test_cli_keeps_serial_default_and_parallel_opt_in(self):
        base = ['replay', '--dataset', 'data', '--model', 'model', '--output', 'out',
                '--engine', 'coreml']
        for args, expected in [([], 0), (['--opencv-parallel', '--fast-prediction'], 2)]:
            with patch('sys.argv', base + args), patch('cv2.setNumThreads') as threads, \
                    patch('cv2.ocl.setUseOpenCL'), patch('builtins.print'), \
                    patch.object(replay, 'replay', return_value={'results': {}}) as run:
                replay.main()
                threads.assert_called_once_with(expected)
                self.assertEqual(run.call_args.kwargs['fast_prediction'], bool(args))
