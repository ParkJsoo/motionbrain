import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from tools import compare_tabletop_detectors as bench
from tools import grounding_dino as dino


def item(label, box):
    return dict(label=label, xyxy=box)


class DetectorComparisonTest(unittest.TestCase):
    def test_one_detection_cannot_cover_two_instances(self):
        gold = [('pen', [0, 0, 8, 8])] * 2
        shared = item('pen', [0, 0, 4, 8])
        self.assertEqual(bench.matched(gold, [shared]), 1)
        self.assertEqual(bench.matched(gold, [item('pen', [0, 0, 3, 8])]), 0)

    def test_reassignment_for_overlapping_ground_truth(self):
        gold = [('pencil', [0, 0, 10, 10]), ('pencil', [5, 0, 15, 10])]
        pred = [item('pencil', [2, 0, 12, 10]), item('pencil', [0, 0, 9, 10])]
        self.assertEqual(bench.matched(gold, pred), 2)
        self.assertEqual(bench.matched(gold, pred[::-1]), 2)

    def test_location_class_and_complete_set_are_separate(self):
        a, b = [10, 10, 20, 20], [30, 30, 40, 40]
        scene = dict(gold={'mug': [a], 'pen': [b]}, queries=[
            dict(kind='name', targets=['mug'], command='컵'),
            dict(kind='pair', targets=['mug', 'pen'], command='둘 다'),
            dict(kind='absent', targets=['hammer'], command='망치')])
        pred = [item('mug', a), item('hammer', b)]
        score = bench.score(scene, pred)
        for key, expected in dict(located=2, classified=1, possible=2, exact=1, partial=1, falsePick=1).items():
            self.assertEqual(score[key], expected)
        duplicate = bench.score(scene, pred + [item('mug', b)])
        self.assertEqual(duplicate['wrong'], 2)
        none = bench.score(scene, [])
        self.assertEqual((none['held'], none['miss']), (1, 2))
        replay = bench.score(scene, pred, {'컵': ['hammer'], '둘 다': [], '망치': []})
        self.assertEqual((replay['wrong'], replay['miss'], replay['held']), (1, 1, 1))

    def test_replay_rejects_strings_unknown_and_duplicate_classes(self):
        box = [0, 0, 10, 10]
        scene = dict(gold={'pen': [box]}, queries=[dict(kind='name', targets=['pen'], command='볼펜')])
        for bad in ['pencil', ['unknown'], ['pen', 'pen'], [None], None]:
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                bench.score(scene, [item('pen', box)], {'볼펜': bad})

    def test_nms_clipping_and_ambiguous_phrase(self):
        result = dict(boxes=[[-1, 0, 9.1, 10], [0, 0, 10, 10], [13.1, 0, 22, 14], [21, 2, 23, 9]],
                      scores=[.9, .8, .6, .5], text_labels=['pencil pen', 'pen', 'mug', 'hammer'])
        first, second = dino.reduce_boxes(result, (20, 10))
        self.assertEqual(len(dino.reduce_boxes(result, (20, 10), suppress=False)), 3)
        self.assertEqual((first['label'], first['xyxy']), (None, [0, 0, 10, 10]))
        self.assertEqual((second['label'], second['xyxy']), ('mug', [13, 0, 20, 10]))
        result['scores'][0] = float('nan')
        with self.assertRaises(ValueError):
            dino.reduce_boxes(result, (20, 10))

    def test_dataset_contract(self):
        raw = bench.DATA.read_bytes()
        self.assertEqual(hashlib.sha256(raw).hexdigest(), bench.DATA_SHA)
        scenes = json.loads(raw)
        self.assertEqual(len({s['sha256'] for s in scenes}), 7)
        self.assertEqual(sum(len(x) for s in scenes for x in s['gold'].values()), 23)
        self.assertEqual(sum(len(s['queries']) for s in scenes), 56)
        self.assertEqual(set(bench.CLASSES), {name for s in scenes for name in s['gold']})

    @patch.object(bench, 'load_dino')
    @patch.object(bench.yolo, 'read_image', return_value=('modified', None))
    def test_different_photo_stops_before_inference(self, read_image, load):
        with self.assertRaisesRegex(ValueError, 'different input'):
            bench.evaluate(Path('.'), None, None)
        load.assert_not_called()

    def test_config_digest_before_model_loading(self):
        with tempfile.TemporaryDirectory() as tmp:
            for name in dino.CONFIG_FILES:
                (Path(tmp) / name).write_bytes(b'{}')
            with self.assertRaisesRegex(ValueError, 'configuration'):
                dino.verify_dino(Path(tmp))
