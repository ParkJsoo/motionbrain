import io
import json
import os
from dataclasses import asdict
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock

import cv2
import numpy as np

from learning.yolo_scoring import score_mot, score_presence
from learning.yolo_tracking import Box, Tracker, match
from tools import replay_yolo_tracking as runner


class TrackingTest(unittest.TestCase):
    def setUp(self):
        self.gray = np.zeros((120, 160), np.uint8)
        self.left = Box('cup', 10, 5, 50, 70, .85)
        self.right = Box('cup', 80, 5, 50, 70, .7)
        self.tracker = Tracker()

    def test_greedy_is_class_aware_and_one_to_one(self):
        near = Box('cup', 12, 5, 50, 70)
        other = Box('bottle', 10, 5, 50, 70)
        self.assertEqual(match({1: near, 2: self.left}, {8: self.left, 9: other}, .5), {2: 8})
        self.assertEqual(match({1: self.left}, {8: self.right}, .5), {})

    def test_ids_survive_reordering_but_not_misses_or_discontinuities(self):
        t = self.tracker
        self.assertEqual(t.step(0, self.gray, [self.left, self.right]), {1: self.left, 2: self.right})
        self.assertEqual(t.step(1, self.gray, [self.right, self.left]), {1: self.left, 2: self.right})
        self.assertEqual(t.step(2, self.gray, []), {})
        self.assertEqual(t.step(3, self.gray, [self.left]), {3: self.left})
        self.assertEqual(t.step(6, self.gray, [self.left]), {4: self.left})
        self.assertEqual(t.step(7, self.gray[:, :100], [self.left]), {5: self.left})
        with self.assertRaises(ValueError):
            t.step(7, self.gray, [])
        with self.assertRaises(ValueError):
            t.step(6, self.gray, [])

    def test_no_optical_fallback_without_evidence(self):
        t = self.tracker
        with self.assertRaises(ValueError):
            t.step(0, self.gray, None)
        t.step(0, self.gray, [self.left])
        self.assertEqual(t.step(1, self.gray, None), {})
        with self.assertRaises(ValueError):
            t.step(3, self.gray, None)

    def test_motion_and_expiry(self):
        t = self.tracker
        gray = np.random.default_rng(9).integers(0, 255, self.gray.shape, dtype=np.uint8)
        t.step(0, gray, [self.left])
        shifted = cv2.warpAffine(gray, np.float32([[1, 0, 4], [0, 1, 2]]), (160, 120))
        box = t.step(1, shifted, None)[1]
        self.assertIsNone(box.score)
        self.assertAlmostEqual(box.x, 14, delta=.5)
        self.assertAlmostEqual(box.y, 7, delta=.5)
        for i in range(2, 8):
            self.assertIn(1, t.step(i, shifted, None))
        with self.assertRaises(ValueError):
            t.step(8, shifted, None)
        self.assertEqual(t.step(8, shifted, [self.left]), {1: self.left})

    def test_ids_and_missing_transitions_have_distinct_denominators(self):
        gt = b'1,5,1,1,20,20,1,-1,-1,-1\n2,5,21,1,20,20,1,-1,-1,-1\n3,5,21,1,20,20,1,-1,-1,-1\n4,5,21,1,20,20,1,-1,-1,-1'
        a, b = [asdict(Box('person', x, 0, 20, 20)) for x in (0, 20)]
        rows = [dict(index=1, source='yolo', tracks={1: a, 7: a}),
                dict(index=2, source='flow', tracks={1: b}),
                dict(index=3, source='yolo', tracks={2: b}),
                dict(index=4, source='flow', tracks={})]
        result = score_mot(rows, gt)
        self.assertEqual(result, dict(annotations=4, hits=3, missed=1, extra=1, adjacent=3,
                                      sameId=1, changedId=1, unmatchedTransitions=1,
                                      holdLastHits=3, holdLastExtra=3))
        for invalid in (gt + b'\n' + gt, gt.splitlines()[0], gt.replace(b'20,1,', b'20,0,'),
                        gt.replace(b',5,', b',-1,'), gt.replace(b',-1,-1,-1', b',1,0.9')):
            with self.assertRaises(ValueError):
                score_mot(rows, invalid)

    def test_presence_counts_each_class_once_and_keeps_capture_failure(self):
        rows = [dict(source='captureFailed'), dict(source='yolo', tracks={}),
                dict(source='yolo', tracks={1: asdict(self.left), 2: asdict(self.right)})]
        self.assertEqual(score_presence(rows, 'background', ('cup', 'bottle')),
                         dict(expected='background', captured=2, captureFailed=1,
                              found={'cup': 1, 'bottle': 0}, anyTarget=1))


class ReplayTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        (self.root / 'frames').mkdir()
        self.model = Mock()
        self.model.detect.return_value = []
        raw = cv2.imencode('.jpg', np.zeros((30, 40), np.uint8))[1].tobytes()
        self.slots = [dict(frame=f'frames/{i:06d}.jpg', index=i, ts=10 + i, label='cup',
                           frameBytes=len(raw), ok=True) for i in range(2)]
        for slot in self.slots:
            (self.root / slot['frame']).write_bytes(raw)
        self.save()

    def save(self):
        (self.root / 'manifest.json').write_text(json.dumps(dict(
            schemaVersion='motionbrain.vision_dataset.v1', label='cup',
            requestedFrames=2, capturedFrames=sum(r['ok'] for r in self.slots))))
        (self.root / 'labels.jsonl').write_text('\n'.join(json.dumps(r) for r in self.slots))

    def test_label_never_selects_detector_output(self):
        log = io.StringIO()
        self.model.detect.return_value = [Mock(label='bottle', x=1, y=1, width=4,
                                               height=4, confidence=.9)]
        result = runner.replay(self.root, self.model, None, 1, log)
        self.assertEqual(result['timing']['yoloCalls'], 2)
        self.assertEqual(self.model.detect.call_count, 3)  # One warmup
        self.assertEqual(result['score']['found'], {'cup': 0, 'bottle': 2, 'cell phone': 0})
        self.assertNotIn('cup', log.getvalue())

    def test_all_failed_capture_has_no_timing_or_detector_calls(self):
        for s in self.slots:
            del s['frame']
            s['ok'] = False
        self.save()
        result = runner.replay(self.root, self.model, None, 1, io.StringIO())
        self.assertEqual(result['score']['captureFailed'], 2)
        self.assertIsNone(result['timing'])
        self.model.detect.assert_not_called()

    def test_incomplete_unsafe_or_corrupt_session_fails_closed(self):
        for key, value in [('index', 0), ('frame', '../other.jpg'), ('ts', 9)]:
            old = self.slots[1][key]
            self.slots[1][key] = value
            self.save()
            with self.assertRaises(ValueError):
                runner.session(self.root)
            self.slots[1][key] = old
        self.save()
        (self.root / self.slots[1]['frame']).write_bytes(b'bad')
        with self.assertRaises(ValueError):
            runner.replay(self.root, self.model, None, 1, io.StringIO())
        self.slots.pop()
        self.save()
        with self.assertRaises(ValueError):
            runner.session(self.root)

    def test_mot_inference_cadence_and_independent_truth(self):
        (self.root / 'seqinfo.ini').write_text('[Sequence]\nname=TUD-Campus\nimDir=img1\nimExt=.jpg\n'
                                               'seqLength=3\nframeRate=25\nimWidth=40\nimHeight=30\n')
        (self.root / 'gt').mkdir()
        (self.root / 'img1').mkdir()
        raw = (self.root / self.slots[0]['frame']).read_bytes()
        for i in range(1, 4):
            (self.root / f'img1/{i:06}.jpg').write_bytes(raw)
        gt = self.root / 'gt/gt.txt'
        self.model.detect.return_value = [Mock(label='person', x=1, y=1, width=9,
                                               height=9, confidence=.9)]
        outputs = []
        for x, hits in ((2, 2), (22, 0)):
            gt.write_text(''.join(f'{i},10,{x},2,9,9,1,-1,-1,-1\n' for i in range(1, 4)))
            log = io.StringIO()
            result = runner.replay(self.root, self.model, None, 2, log)
            rows = [json.loads(line) for line in log.getvalue().splitlines()]
            self.assertEqual(result['timing']['yoloCalls'], 2)
            self.assertEqual([r['source'] for r in rows], ['yolo', 'flow', 'yolo'])
            self.assertEqual(result['score']['hits'], hits)
            outputs.append([r['tracks'] for r in rows])
        self.assertEqual(outputs[0], outputs[1])

    def test_frame_budget_is_per_frame_not_mean_fps(self):
        rows = [dict(elapsedMs=80, source='yolo'), dict(elapsedMs=5, source='flow'),
                dict(elapsedMs=5, source='flow')]
        result = runner.timing(rows, 25)
        self.assertGreater(result['processingFps'], 25)
        self.assertEqual(result['overFrameBudget'], 1)
        self.assertEqual(result['simulatedLateFrames'], 2)

    def test_archived_regular_link_allowed_but_special_files_rejected(self):
        link = self.root / 'link'
        link.symlink_to(self.root / 'labels.jsonl')
        self.assertIn(b'cup', runner.read_file(link))
        pipe = self.root / 'pipe'
        os.mkfifo(pipe)
        with self.assertRaisesRegex(ValueError, 'regular input'):
            runner.read_file(pipe)

    def test_unsupported_sequence_cannot_be_scored_as_mot15(self):
        (self.root / 'seqinfo.ini').write_text('[Sequence]\nname=MOT17-02\n')
        with self.assertRaisesRegex(ValueError, 'only MOT15'):
            runner.session(self.root)
