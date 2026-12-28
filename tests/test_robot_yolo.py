from contextlib import redirect_stdout
import importlib.util
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from learning import robot_yolo as data
from learning.robot_gripper_verifier import GripperVerifier, synthetic_watch
from tools import train_robot_yolo as cli

LABELS = b'0 .25 .5 .125 .25\n1 .75 .5 .25 .25\n'


class DatasetTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        (self.root / 'raw').mkdir()
        (self.root / 'labels').mkdir()
        self.rows = []
        for i, name in enumerate(data.SPLITS):
            image = np.full((640, 640, 3), i, np.uint8)
            png = cv2.imencode('.png', image)[1].tobytes()
            (self.root / 'raw' / (name + '.png')).write_bytes(png)
            (self.root / 'labels' / (name + '.txt')).write_bytes(LABELS)
            self.rows.append(dict(name=name, session=name, split=name, view='side',
                                  sha256=data.sha(png), sourceSha256=data.sha(name.encode()),
                                  labelSha256=data.sha(LABELS)))
        self.save()

    def save(self, **options):
        doc = dict(labels=data.CLASSES, crop=data.CROP, size=640, rows=self.rows, **options)
        (self.root / 'manifest.json').write_text(json.dumps(doc))

    def test_multiple_training_views_need_an_exact_list(self):
        png = cv2.imencode('.png', np.full((640, 640, 3), 100, np.uint8))[1].tobytes()
        (self.root / 'raw/wide_train.png').write_bytes(png)
        (self.root / 'labels/wide_train.txt').write_bytes(LABELS)
        self.rows.append(dict(self.rows[0], name='wide_train', session='extra', view='wide',
                              sha256=data.sha(png), sourceSha256=data.sha(b'extra')))
        self.save()
        with self.assertRaisesRegex(ValueError, 'explicit declaration'):
            data.dataset(self.root)
        self.save(trainingViews=['side'])
        with self.assertRaisesRegex(ValueError, 'declared list'):
            data.dataset(self.root)
        self.save(trainingViews=['side', 'wide'])
        self.assertEqual(len(data.dataset(self.root)[0]['train']), 2)

    def test_gripper_verifier_requires_annotations_and_matching_manifest(self):
        with self.assertRaisesRegex(ValueError, 'camera regions'):
            GripperVerifier(self.root, data.dataset(self.root)[1])
        self.rows[0]['cameraBackground'] = [0, 0, 96, 64]
        self.save()
        with self.assertRaisesRegex(ValueError, 'training dataset'):
            GripperVerifier(self.root, dict(data.dataset(self.root)[1], frames={}))

    def test_gripper_verifier_refuses_missing_opencv_features(self):
        self.rows[0]['cameraBackground'] = [0, 0, 96, 64]
        self.save()
        _, source = data.dataset(self.root)
        for feature in ('HOGDescriptor', 'ml'):
            with self.subTest(feature=feature), patch.object(cv2, feature, None, create=True):
                with self.assertRaisesRegex(RuntimeError, 'opencv-python-headless==4.12.0.88'):
                    GripperVerifier(self.root, source)

    @unittest.skipUnless(callable(getattr(cv2, 'HOGDescriptor', None))
                         and callable(getattr(getattr(cv2, 'ml', None), 'SVM_create', None)),
                         'requires OpenCV HOG and SVM')
    def test_gripper_verifier_uses_only_training_labels(self):
        self.rows[0]['cameraBackground'] = [0, 0, 96, 64]
        image = np.zeros((640, 640, 3), np.uint8)
        for i in range(400, 560, 10):
            cv2.line(image, (i, 240), (i-35, 399), (200, 200, 200), 4)
        patch = synthetic_watch(np.random.default_rng(3))
        image[:64, :96] = patch
        png = cv2.imencode('.png', image)[1].tobytes()
        (self.root/'raw/train.png').write_bytes(png)
        self.rows[0]['sha256'] = data.sha(png)
        self.save()
        _, source = data.dataset(self.root)
        v = GripperVerifier(self.root, source)
        self.assertEqual((v.info['positive'], v.info['camera'], v.info['watches']), (2, 1, 1))
        self.assertIn(data.sha(image.tobytes()), v.training_hashes)
        self.assertNotIn(self.rows[1]['sha256'], v.training_hashes)
        pillar, jaw = data.parse_boxes(LABELS)
        watch = data.Box('gripper', 0, 0, 96, 64)
        self.assertEqual(v.filter(image, [watch, pillar, jaw]), [pillar, jaw])
        self.assertEqual(v.filter(image, []), [])
        self.assertEqual(GripperVerifier(self.root, source, watches=False).info['watches'], 0)
        np.testing.assert_array_equal(patch, synthetic_watch(np.random.default_rng(3)))

    def test_background_is_train_only_and_separate_from_targets(self):
        for bad in ([130, 260, 160, 300], [2, 0, 1, 8], [-3, 4, 8, 12], [0, 1, 4, None]):
            self.rows[0]['cameraBackground'] = bad
            self.save()
            with self.assertRaises(ValueError):
                data.dataset(self.root)
        self.rows[0]['cameraBackground'] = [70, 30, 100, 60]
        self.save()
        backgrounds = {}
        groups, _ = data.dataset(self.root, backgrounds=backgrounds)
        self.assertEqual(backgrounds, {'train': data.Box('camera_background', 70, 30, 30, 30)})
        self.assertEqual(len(groups['train'][0][2]), 2)
        self.rows[2]['cameraBackground'] = [10, 30, 50, 120]
        self.save()
        with self.assertRaisesRegex(ValueError, 'training only'):
            data.dataset(self.root)

    def test_new_test_pool_rejects_any_previous_session_or_image(self):
        ids = {}
        data.dataset(self.root, identities=ids)
        self.assertEqual(len(ids['wide']), 4)
        for identity in ids['wide']:
            with self.assertRaisesRegex(ValueError, 'external test overlaps'):
                data.fresh_tests(self.root, {'val': {identity}})
        tests, _ = data.fresh_tests(self.root, {'train': ids['train']})
        self.assertEqual(tuple(tests), data.TEST_SPLITS)

    def test_session_leak_and_duplicate_source(self):
        groups, source = data.dataset(self.root)
        self.assertEqual(source['sessions']['train'], 1)
        self.assertEqual(data.baseline(groups['train']), data.parse_boxes(LABELS))
        self.rows[1]['session'] = 'train'
        self.save()
        with self.assertRaisesRegex(ValueError, 'crosses splits'):
            data.dataset(self.root)
        self.rows[1].update(session='val', sourceSha256=self.rows[0]['sourceSha256'])
        self.save()
        with self.assertRaisesRegex(ValueError, 'duplicate image'):
            data.dataset(self.root)

    def test_same_pixels_with_different_file_encoding(self):
        png = cv2.imencode('.png', np.zeros((640, 640, 3), np.uint8),
                           [cv2.IMWRITE_PNG_COMPRESSION, 9])[1].tobytes()
        (self.root / 'raw/val.png').write_bytes(png)
        self.rows[1]['sha256'] = data.sha(png)
        self.save()
        with self.assertRaisesRegex(ValueError, 'duplicate decoded'):
            data.dataset(self.root)

    def test_session_identity_and_required_digests_cannot_be_ambiguous(self):
        for session in (1, 'train ', ' val', ''):
            self.rows[1]['session'] = session
            self.save()
            with self.assertRaisesRegex(ValueError, 'sample identity'):
                data.dataset(self.root)
        self.rows[1]['session'] = 'val'
        for digest in (None, '', 'z'*64):
            self.rows[1]['labelSha256'] = digest
            self.save()
            with self.assertRaisesRegex(ValueError, 'invalid SHA-256'):
                data.dataset(self.root)

    def test_label_integrity_and_invalid_boxes(self):
        (self.root / 'labels/train.txt').write_bytes(LABELS + b'\n')
        with self.assertRaisesRegex(ValueError, 'input changed'):
            data.dataset(self.root)
        for bad in (LABELS.splitlines()[0], LABELS * 2, LABELS.replace(b'.5', b'nan'),
                    LABELS.replace(b'.75', b'.99'), LABELS.replace(b'.125', b'0')):
            with self.assertRaises(ValueError):
                data.parse_boxes(bad)

    def test_validation_to_test_is_bound_to_frozen_model_data_and_predictions(self):
        output = self.root / 'fit'
        output.mkdir()
        plan = dict(source=data.dataset(self.root)[1], classes=data.CLASSES,
                    nms=data.NMS, score=data.SCORE)
        (output / 'model.onnx').write_bytes(b'model')
        data.write(output / 'trained.json', dict(plan=plan, sha256=data.sha(b'model')))
        val = self.root / 'val'
        with patch.object(cli, 'runtime') as runtime, redirect_stdout(io.StringIO()):
            net = runtime.return_value
            net.info = dict(provider='CPUExecutionProvider')
            net.session.run.return_value = [np.zeros((1, 25200, 7), np.float32)]
            cli.evaluate(self.root, output, val, 'ort-cpu')
            result = cli.evaluate(self.root, output, self.root / 'test', 'ort-cpu', val)
            self.assertEqual(list(result['results']), ['test', 'wide', 'december'])
            self.assertEqual(result['results']['test']['model']['both'], 0)
            self.assertFalse(result['controlEligible'])
            with self.assertRaisesRegex(ValueError, 'external test overlaps'):
                cli.evaluate(self.root, output, self.root / 'overlap', 'ort-cpu', val, self.root)
            with self.assertRaisesRegex(ValueError, 'reference threshold'):
                cli.evaluate(self.root, output, self.root / 'bad', 'ort-cpu', val,
                             reference_threshold=.1)
            net.session.run.return_value[0][0, :2] = [
                [160, 320, 80, 160, 1, .6, 0], [480, 320, 160, 160, 1, 0, .9]]
            dual = cli.evaluate(self.root, output, self.root / 'dual', 'ort-cpu', val,
                                reference_threshold=.65)
            self.assertEqual(dual['results']['wide']['model']['both'], 1)
            self.assertEqual(dual['results']['wide']['atReference']['both'], 0)
            with self.assertRaises(FileExistsError):
                cli.evaluate(self.root, output, val, 'ort-cpu')
            (val / 'predictions.jsonl').write_bytes(b'')
            with self.assertRaisesRegex(ValueError, 'input changed'):
                cli.evaluate(self.root, output, self.root / 'retry', 'ort-cpu', val)
            (output / 'model.onnx').write_bytes(b'other model')
            with self.assertRaisesRegex(ValueError, 'input changed'):
                cli.evaluate(self.root, output, self.root / 'other', 'ort-cpu')


class DetectionTest(unittest.TestCase):
    def test_decoder_keeps_cross_class_overlap_and_rejects_invalid_outputs(self):
        raw = np.zeros((1, 25200, 7), np.float32)
        raw[0, :4] = [[16, 16, 16, 16, 1, .9, 0], [16, 16, 16, 16, 1, .7, 0],
                      [16, 16, 16, 16, .5, 0, .5], [120, 120, 16, 16, .3, .7, 0]]
        self.assertEqual([b.label for b in data.decode(raw)], list(data.CLASSES))
        self.assertEqual(data.decode(np.zeros_like(raw)), [])
        for bad in (raw[0], raw.astype(np.float16), raw * 2, np.full_like(raw, np.nan)):
            with self.assertRaises(ValueError):
                data.decode(bad)

    def test_probabilities_on_discarded_rows_still_validated(self):
        raw = np.zeros((1, 25200, 7), np.float32)
        raw[0, 0] = [40, 50, 30, 20, .25, 1, 0]
        self.assertEqual(data.decode(raw)[0].score, .25)
        for column, value in ((4, -.01), (5, 1.00001), (6, -.01), (6, np.nan)):
            invalid = raw.copy()
            invalid[0, -1, column] = value
            with self.assertRaises(ValueError):
                data.decode(invalid)

    def test_duplicate_miss_and_threshold_tie(self):
        truth = data.parse_boxes(LABELS)
        boxes = [data.Box(b.label, b.x, b.y, b.w, b.h, .7) for b in truth]
        duplicate = data.Box(data.CLASSES[0], 12, 12, 32, 32, .4)
        summary = data.score([truth] * 2, [boxes + [duplicate], boxes[:1]])
        self.assertEqual(summary['both'], 1)
        self.assertEqual(summary['bothWithoutExtras'], 0)
        self.assertEqual(summary['classes']['pink_pillar']['extra'], 1)
        self.assertEqual(summary['classes']['gripper']['missed'], 1)
        self.assertEqual(data.calibrate([truth], [boxes + [duplicate]])['threshold'], .45)
        with self.assertRaises(ValueError):
            data.score([truth], [])


@unittest.skipUnless(importlib.util.find_spec('torch') and importlib.util.find_spec('onnx'),
                     'optional training dependencies')
class HeadTest(unittest.TestCase):
    def test_fingers_are_training_only_and_preserve_other_labels_and_draws(self):
        from learning import robot_yolo_head as head
        regions = data.parse_boxes(LABELS) + [data.Box('camera_background', 40, 40, 80, 80)]
        original = np.full((640, 640, 3), 170, np.uint8)
        def variants(enabled):
            geom, band, fingers = (np.random.default_rng(i) for i in (42, 43, 44))
            samples = list(head.augmented(original, regions, geom, band, fingers if enabled else None))
            return samples, (geom.random(), band.random())

        before, draws = variants(False)
        after, new_draws = variants(True)
        self.assertEqual(draws, new_draws)
        self.assertEqual(len(after), 3)
        self.assertTrue((original == 170).all())
        for i, ((a, first), (b, second)) in enumerate(zip(before, after)):
            self.assertEqual(first, second)
            if i != 1:
                np.testing.assert_array_equal(a, b)
                continue
            changed = (a != b).any(axis=2)
            self.assertTrue(changed.any())
            self.assertFalse(changed[int(first[0].y + .5*first[0].h):].any())
            for box in first[1:]:
                self.assertFalse(changed[int(box.y):int(np.ceil(box.y+box.h)),
                                         int(box.x):int(np.ceil(box.x+box.w))].any())
            np.testing.assert_array_equal(b, variants(True)[0][1][0])

    def test_synthetic_fingers_never_paint_over_a_protected_region(self):
        from learning import robot_yolo_head as head
        frame = np.full((640, 640, 3), 200, np.uint8)
        pillar, gripper = data.parse_boxes(LABELS)
        block = data.Box('gripper', 0, 0, 640, 640)
        result = head.fingertip_overlap(frame, [pillar, block], np.random.default_rng(1))
        np.testing.assert_array_equal(frame, result)
        with self.assertRaises(ValueError):
            head.fingertip_overlap(frame, [gripper], np.random.default_rng(1))

    def test_occlusion_changes_only_second_variant_without_perturbing_random_sequence(self):
        from learning import robot_yolo_head as head
        boxes = data.parse_boxes(LABELS)
        original = np.full((640, 640, 3), 170, np.uint8)
        plain_rng = np.random.default_rng(23)
        masked_rng = np.random.default_rng(23)
        plain = list(head.augmented(original, boxes, plain_rng))
        masked = list(head.augmented(original, boxes, masked_rng, np.random.default_rng(24)))
        self.assertEqual(plain_rng.random(), masked_rng.random())
        self.assertTrue((original == 170).all())
        for i, ((first, a), (second, b)) in enumerate(zip(plain, masked)):
            self.assertEqual(a, b)
            if i < 2:
                np.testing.assert_array_equal(first, second)
            else:
                y, _ = np.where((first != second).any(axis=2))
                self.assertGreater(y.min(), a[0].y)
                self.assertLess(y.max(), a[0].y + a[0].h)

    def test_camera_sampling_respects_budget_and_target_cells(self):
        from learning import robot_yolo_head as head
        positive = np.zeros(400, bool)
        positive[0] = True
        rng = np.random.default_rng(5)
        region = data.Box('camera_background', 0, 0, 64, 64)
        ids = head.background_cells(positive, 32, 12, rng, region)
        self.assertEqual(len(set(ids)), 12)
        self.assertNotIn(0, ids)
        self.assertTrue({1, 20, 21}.issubset(ids))
        image = np.zeros((640, 640, 3), np.uint8)
        boxes = data.parse_boxes(LABELS) + [region]
        for _, transformed in head.augmented(image, boxes, rng):
            scale = transformed[0].w / boxes[0].w
            self.assertAlmostEqual(transformed[0].x - transformed[2].x, boxes[0].x * scale)
            self.assertEqual(transformed[2].label, region.label)

    def test_targets_decode_back_to_boxes_and_conflicts_fail(self):
        from learning import robot_yolo_head as head
        anchors = np.full((3, 2), 110)
        boxes = data.parse_boxes(LABELS)
        y = head.targets(boxes, anchors, 16).reshape(40, 40, 3, 7)
        self.assertEqual(int(y[..., 4].sum()), 18)
        for j, i, a in np.argwhere(y[..., 4]):
            t = y[j, i, a]
            box = boxes[t[5:].argmax()]
            np.testing.assert_allclose((2*t[:2] - .5 + [i, j])*16,
                                       [box.x + box.w/2, box.y + box.h/2])
            np.testing.assert_allclose((2*t[2:4])**2 * anchors[a], [box.w, box.h], rtol=1e-6)
        with self.assertRaisesRegex(ValueError, 'conflicting'):
            head.targets(boxes * 2, anchors, 16)

    def test_three_scales_receive_finite_gradient_updates(self):
        from learning import robot_yolo_head as head
        boxes = data.parse_boxes(LABELS)
        features = [np.ones((1, ch, 640//s, 640//s), np.float32)
                    for ch, s in zip(head.CHANNELS, head.STRIDES)]
        rng = np.random.default_rng(21)
        with self.assertRaisesRegex(ValueError, 'no matching anchor'):
            head.sample(features, boxes, np.ones((3, 3, 2)), rng)
        cache = [head.sample(features, boxes, np.full((3, 3, 2), 110), rng)]
        logs = []
        with patch.object(head, 'EPOCHS', 2):
            heads = head.fit(cache, logs.append)
        self.assertEqual([row['updates'] for row in logs], [1, 1])
        self.assertEqual(len(heads), 3)
        for layer in heads:
            self.assertTrue(layer.bias.detach().view(3, 7)[:, 4].ne(-4).any())
