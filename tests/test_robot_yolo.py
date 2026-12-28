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

    def save(self):
        doc = dict(labels=data.CLASSES, crop=data.CROP, size=640, rows=self.rows)
        (self.root / 'manifest.json').write_text(json.dumps(doc))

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
