"""No macOS or model dependency. The v4 export itself is tested by the replay."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from learning.yolo_tracking import Box
from services.vision import benchmark_coreml as bench
from services.vision.test_api import crowded_output


class BenchmarkTests(unittest.TestCase):
    def test_conversion_refuses_unknown_graph_before_loading_coremltools(self):
        with self.assertRaisesRegex(ValueError, 'v4'):
            bench.convert(b'other', None)

    def test_plan_counts_unknown_operations_separately(self):
        ops = [SimpleNamespace(operator_name=k) for k in ['const', 'conv', 'cast']]
        plan = Mock()
        plan.model_structure.program.functions = {'main': SimpleNamespace(
            block=SimpleNamespace(operations=ops))}
        usage = SimpleNamespace(preferred_compute_device=object())
        plan.get_compute_device_usage_for_mlprogram_operation.side_effect = [usage, None]
        self.assertEqual(bench.devices(plan), {'object': 1, 'unknown': 1})

    def test_warmup_excluded_and_agreement_is_not_accuracy(self):
        frame = np.zeros((640, 640, 3), np.uint8)
        truth = [Box('pink_pillar', 100, 100, 20, 50), Box('gripper', 220, 130, 60, 40)]
        frames = [('a', frame, truth), ('b', frame, truth)]
        empty = np.zeros((1, 25200, 7), np.float32)
        one = empty.copy()
        one[0, 0] = [250, 150, 60, 40, 1, .01, .9]
        forward = Mock(side_effect=[empty, one, empty])
        with patch.object(bench, 'perf_counter_ns', side_effect=[0, 1_000_000, 4_000_000, 7_000_000]):
            results, stats = bench.measure(frames, forward)
        self.assertEqual(forward.call_count, 3)
        self.assertEqual(stats['inferenceMs'], [1, 3])
        self.assertEqual(stats['inferenceFps'], 500)
        self.assertEqual(stats['p50Ms'], 2)
        self.assertEqual(stats['quality']['classes']['gripper']['missed'], 1)
        self.assertEqual(stats['quality']['bothWithoutExtras'], 0)
        self.assertEqual(bench.agreement(results, results)['boxesAgree'], 2)
        changed = bench.agreement(results, dict(results, a=results['b']))
        self.assertEqual(changed['boxesAgree'], 1)
        self.assertEqual(list(changed['differences']), ['a'])
        with self.assertRaises(ValueError):
            bench.agreement(results, {'a': results['a']})
        with self.assertRaises(ValueError):
            bench.agreement(results, dict(results, a=dict(results['a'], cropSha256='other')))

    def test_offline_scoring_keeps_candidates_beyond_http_limit(self):
        image = np.zeros((640, 640, 3), np.uint8)
        projected, raw = bench.detect(image, crowded_output())
        self.assertEqual(len(raw), 65)
        self.assertEqual(len(projected['boxes']), 65)
        self.assertEqual(projected['boxes'][0]['xywh'], [20, 100, 20, 20])
        self.assertEqual(projected['pillarSource'], 'missing')
        self.assertIsNone(projected['pillar'])

    def test_invalid_warmup_or_late_prediction_aborts(self):
        frame = [('a', np.zeros((640, 640, 3), np.uint8), [])]
        empty = np.zeros((1, 25200, 7), np.float32)
        for outputs in ([empty[:, :1]], [empty, empty[:, :1]]):
            with self.assertRaises(ValueError):
                bench.measure(frame, Mock(side_effect=outputs))
