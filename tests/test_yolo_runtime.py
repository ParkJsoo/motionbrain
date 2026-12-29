from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

from learning.yolo_runtime import COREML, OrtNet, ReplayNet, candidates, float_model, verify_profile
from tools import replay_yolo_tracking as replay
from motionbrain_ros_bridge.vision_detection import decode_dnn_detections


class CandidateTest(unittest.TestCase):
    def setUp(self):
        self.raw = np.zeros((1, 25200, 85), np.float32)

    def decode(self, outputs):
        return decode_dnn_detections(
            outputs, frame_width=320, frame_height=240, input_width=640, input_height=640,
            input_scale=2., pad_x=0, pad_y=80., labels=replay.load_labels(str(replay.LABELS)),
            min_confidence=.2, nms_threshold=.45)

    def test_vector_filter_keeps_scalar_results_including_threshold_and_nms(self):
        # Includes tied labels, overlapping classes, clipped boxes, a float32
        # confidence product just below threshold and a valid low-objectness row.
        for i, (center, obj, prob, label) in enumerate([
                (10., .9, .9, 41), (10., .8, .9, 39), (90., .2, 1., 0),
                (165., .7, .28571428, 1), (250., .1, 1., 2), (638., .75, .85, 67)]):
            self.raw[0, i, :5] = [center, 95., 45., 80., obj]
            self.raw[0, i, 5 + label] = prob
        self.raw[0, 0, 5 + 42] = .9
        original = self.decode(self.raw)
        self.assertEqual([c.label for c in original], ['cup', 'cell phone', 'person'])
        self.assertEqual(self.decode(candidates(self.raw, .2)), original)

    def test_filter_handles_empty_and_dense_detections(self):
        self.assertEqual(candidates(self.raw, .2).shape, (0, 6))
        rng = np.random.default_rng(17)
        values = self.raw[0, :128]
        values[:, :4] = rng.uniform(20, 550, (128, 4))
        values[:, 4:] = rng.uniform(.05, 1., (128, 81))
        self.assertEqual(self.decode(candidates(self.raw, .2)), self.decode(self.raw))

    def test_malformed_heads_do_not_pass_as_empty_predictions(self):
        for bad in (self.raw[0], self.raw[:, :, :84], self.raw.astype(np.float16)):
            with self.assertRaises(ValueError):
                candidates(bad, .2)
        self.raw[0, 0, 4] = np.nan
        with self.assertRaisesRegex(ValueError, 'objectness'):
            candidates(self.raw, .2)
        self.raw[0, 0, 4] = .8
        self.raw[0, 0, 9] = np.inf
        with self.assertRaisesRegex(ValueError, 'candidate'):
            candidates(self.raw, .2)

    def test_no_stale_forward_time_on_flow_frames(self):
        counters = replay.timing([dict(source='yolo', forwardMs=9., elapsedMs=10.),
                                  dict(source='flow', elapsedMs=2.)], 25)
        self.assertEqual(counters['yoloCalls'], 1)
        self.assertEqual(counters['forwardP50Ms'], 9.)
        self.assertEqual(counters['p50Ms'], 6.)


class RuntimeTest(unittest.TestCase):
    def test_profile_requires_coreml_and_complete_runs(self):
        kernel = dict(ts=1, dur=5, cat='Node', name='part_kernel_time', args={'provider': COREML})
        cpu = dict(kernel, args={'provider': 'CPUExecutionProvider'})
        events = [dict(name='model_run', cat='Session', ts=0, dur=10), kernel]
        self.assertEqual(verify_profile(events, 1), dict(runs=1, kernelEvents={COREML: 1}))
        for incomplete in (events[:1], events[1:], events + [cpu], [events[0], cpu]):
            with self.assertRaises(ValueError):
                verify_profile(incomplete, 1)
        with self.assertRaises(ValueError):
            verify_profile(events, 2)

        with self.assertRaisesRegex(ValueError, 'missing Core ML'):
            verify_profile(events + [kernel, dict(events[0], ts=10)], 2)
        with self.assertRaisesRegex(ValueError, 'outside inference'):
            verify_profile([events[0], dict(kernel, dur=20)], 1)

    def test_color_decode_failure_is_not_a_detection_miss_or_reused_timing(self):
        net = ReplayNet(Mock(), 'opencv-fast', .2)
        net.calls, net.forward_ms = 1, 7.
        detector = replay.OpenCvDnnObjectDetector(net, ['person'])
        with patch('cv2.imdecode', return_value=None):
            with self.assertRaisesRegex(ValueError, 'one forward'):
                replay.detect(detector, replay.DetectionConfig(), b'bad', ('person',))
        self.assertEqual(net.calls, 1)

    def test_cpu_fallback_and_provider_absence_refused(self):
        fake = Mock(__version__='test')
        fake.get_available_providers.return_value = ['CPUExecutionProvider']
        with patch.dict('sys.modules', onnx=Mock(), onnxruntime=fake), \
                patch('learning.yolo_runtime.float_model', return_value=b'graph'):
            with self.assertRaisesRegex(RuntimeError, 'unavailable'):
                OrtNet(b'x', 'coreml', Path('.'))
            fake.InferenceSession.assert_not_called()
            fake.get_available_providers.return_value = [COREML, 'CPUExecutionProvider']
            fake.InferenceSession.return_value.get_providers.return_value = ['CPUExecutionProvider']
            with self.assertRaisesRegex(RuntimeError, 'did not initialize'):
                OrtNet(b'x', 'coreml', Path('.'))
            fake.SessionOptions.return_value.add_session_config_entry.assert_called_with(
                'session.disable_cpu_ep_fallback', '1')

    def test_fast_prediction_is_explicit_and_still_requires_coreml(self):
        fake = Mock(__version__='test')
        fake.get_available_providers.return_value = [COREML]
        fake.InferenceSession.return_value.get_providers.return_value = [COREML]
        with patch.dict('sys.modules', onnx=Mock(__version__='test'), onnxruntime=fake), \
                patch('learning.yolo_runtime.float_model', return_value=b'graph'):
            with self.assertRaisesRegex(ValueError, 'Core ML'):
                OrtNet(b'x', 'ort-cpu', Path('.'), fast_prediction=True)
            for fast in (False, True):
                net = OrtNet(b'x', 'coreml', Path('.'), fast_prediction=fast)
                settings = fake.InferenceSession.call_args.kwargs['providers'][0][1]
                expected = 'FastPrediction' if fast else None
                self.assertEqual(settings.get('SpecializationStrategy'), expected)
                self.assertEqual(net.info['settings'], settings)
                self.assertEqual(settings['MLComputeUnits'], 'ALL')
                fake.InferenceSession.return_value.disable_fallback.assert_called()

    def test_incomplete_profile_leaves_no_final_evaluation(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, out = Path(tmp) / 'm.onnx', Path(tmp) / 'out'
            m.write_bytes(b'model')
            args = ['replay', '--model', str(m), '--dataset', tmp, '--output', str(out),
                    '--engine', 'coreml']
            with patch.object(replay, 'MODELS', {replay.digest(b'model'): 'test'}), \
                    patch.object(replay, 'OrtNet', return_value=Mock(info={})), \
                    patch.object(replay, 'replay', return_value=dict(timing=None, score={})), \
                    patch.object(ReplayNet, 'finish', side_effect=ValueError('incomplete')), \
                    patch('sys.argv', args):
                with self.assertRaisesRegex(ValueError, 'incomplete'):
                    replay.main()
                self.assertTrue((out / 'plan.json').exists())
                self.assertFalse((out / 'evaluation.json').exists())
                with self.assertRaises(FileExistsError):
                    replay.main()

    def test_graph_types_and_exact_values_when_onnx_is_installed(self):
        try:
            import onnx
        except ImportError:
            self.skipTest('optional ONNX dependency')
        h = onnx.helper
        data = np.array([.125, .3], dtype=np.float16)
        weight = onnx.numpy_helper.from_array(data, 'weight')
        const = h.make_node('Constant', [], ['c'], value=weight)
        graph = h.make_graph([const, h.make_node('Add', ['x', 'weight'], ['t']),
                              h.make_node('Add', ['t', 'c'], ['y'])], 'test',
                             [h.make_tensor_value_info('x', onnx.TensorProto.FLOAT16, [2])],
                             [h.make_tensor_value_info('y', onnx.TensorProto.FLOAT16, [2])], [weight])
        graph32 = onnx.load_model_from_string(float_model(h.make_model(graph).SerializeToString())).graph
        for value in [*graph32.input, *graph32.output]:
            self.assertEqual(value.type.tensor_type.elem_type, onnx.TensorProto.FLOAT)
        for tensor in (graph32.initializer[0], graph32.node[0].attribute[0].t):
            self.assertEqual(tensor.data_type, onnx.TensorProto.FLOAT)
            np.testing.assert_array_equal(onnx.numpy_helper.to_array(tensor), data.astype(np.float32))
