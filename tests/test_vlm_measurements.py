"""Synthetic saved panels and mock Ollama replies. No devices or network."""
import hashlib
from io import BytesIO
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

from learning import vlm_panel_measurements as vision
from tools import compare_vlm_measurements as paired
from tools import evaluate_local_vlm as vlm


def png(array):
    buffer = BytesIO()
    Image.fromarray(array).save(buffer, format='PNG')
    return buffer.getvalue()


def panel(left, right, rise):
    image = np.full((555, 320, 3), 230, np.uint8)
    image[80:120, 140:180] = (235, 38, 110)
    image[65:130, 120-left:140-left] = 30
    image[65:130, 180+right:200+right] = 30
    image[255+110-rise:255+230-rise, 120:160] = (235, 38, 110)
    return image


class PanelTest(unittest.TestCase):
    def setUp(self):
        self.reference = panel(10, 10, 0)[255:].copy()
        self.reference[0, 0] = 210

    def test_known_geometry_and_shaded_pink_boundary(self):
        im = panel(0, 2, 28)
        im[80:120, 140] = (97, 55, 65)
        self.assertEqual(vision.measure(png(im), self.reference),
                         {'leftPx': 0, 'rightPx': 2, 'risePx': 28})
        self.assertEqual(vision.measure(png(panel(19, 31, 0)), self.reference),
                         {'leftPx': 19, 'rightPx': 31, 'risePx': 0})

    def test_missing_jaw_and_ambiguous_side_are_not_zero(self):
        im = panel(0, 0, 40)
        im[:240, :140] = 230
        im[320:430, 220:260] = (235, 38, 110)
        values = vision.measure(png(im), self.reference)
        self.assertEqual(values, {'leftPx': None, 'rightPx': None, 'risePx': None})
        self.assertEqual(vision.pixel_baseline(values), 'unknown')
        self.assertEqual(paired.prompts(values)['imageWithPixels'].count('null'), 3)

    def test_lower_fragment_cannot_turn_occlusion_into_a_lift(self):
        im = panel(0, 0, 0)
        im[445:455, 120:160] = 30
        values = vision.measure(png(im), self.reference)
        self.assertIsNone(values['risePx'])
        self.assertEqual(vision.pixel_baseline(values), 'unknown')
        with self.assertRaisesRegex(ValueError, 'reference'):
            vision.reference_bottom(im[255:])

    def test_only_augmented_prompt_gets_values_or_relative_descriptions(self):
        values = dict(leftPx=0, rightPx=4, risePx=42)
        for protocol, common in paired.PROTOCOLS.items():
            prompts = paired.prompts(values, protocol)
            self.assertEqual(prompts['image'], common)
            added = prompts['imageWithPixels'].removeprefix(common)
            self.assertIn('Height above resting position: 42', added)
            self.assertEqual('well above' in added, protocol == 'described')
            for label in vlm.STATES:
                self.assertNotIn(label, added)
        for value, description in [(None, 'unmeasured'), (-50, 'uncertain'), (2, 'near'), (5, 'uncertain')]:
            self.assertIn(description, paired.describe('risePx', value))

    def test_bad_reference_or_wrong_layout(self):
        with self.assertRaisesRegex(ValueError, 'table reference'):
            vision.reference_bottom(np.zeros_like(self.reference))
        im = panel(0, 0, 0)
        with self.assertRaisesRegex(ValueError, 'repeated'):
            vision.measure(png(im), im[255:])
        with self.assertRaisesRegex(ValueError, 'RGB'):
            vision.measure(png(im[:-1]), self.reference)

    def test_agreement_can_only_keep_or_abstain(self):
        for state in (*vlm.STATES, 'unknown'):
            for pixel in (*vlm.STATES, 'unknown'):
                for consistent in (True, False, None):
                    row = {'state': state, 'cluesConsistent': consistent}
                    result = paired.agreement_only(row, pixel)
                    self.assertEqual(result, state if consistent and state == pixel else 'unknown')

    def test_conservative_pixel_comparator(self):
        for a, b, rise, expected in [(0, 0, 1, 'unknown'), (0, 0, 7, 'unknown'),
                                     (3, 3, 8, 'air_held'), (8, 9, 3, 'released_standing'),
                                     (0, 14, 35, 'unknown'), (11, 11, -10, 'unknown')]:
            self.assertEqual(vision.pixel_baseline(dict(leftPx=a, rightPx=b, risePx=rise)), expected)


class PairingTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.ref = self.root / 'ref.png'
        self.out = self.root / 'run'
        self.ref.write_bytes(png(panel(10, 10, 0)[255:]))
        (self.root / 'inputs').mkdir()
        self.rows = []
        for i, data in enumerate([panel(0, 1, 20), panel(12, 18, 1)]):
            full = np.zeros((690, 1280, 3), np.uint8)
            full[45:600, 960:] = data
            full[0, 0] = i
            raw = png(full)
            (self.root / 'inputs' / f'{i}.png').write_bytes(raw)
            self.rows.append(dict(id=str(i), className=['air_held', 'released_standing'][i],
                                  inputSha256=hashlib.sha256(raw).hexdigest(), private='secret-marker'))
        self.save()

    def save(self):
        (self.root / 'source-key.json').write_text(json.dumps({'rows': self.rows}))

    def simulate(self, outputs, *, model=vlm.MODEL, record_memory=False):
        def answer(port, path, data=None):
            if path == '/api/tags':
                return {'models': [{'name': model, 'digest': vlm.pinned_digest(model)}]}
            if path == '/api/ps':
                return {'models': [{'name': model, 'digest': vlm.pinned_digest(model),
                                    'size': 1234, 'size_vram': 1200,
                                    'details': {'quantization_level': 'Q4_K_M'}}]}
            if path == '/api/version':
                return {'version': 'test'}
            self.assertEqual(path, '/api/chat')
            requests.append(data)
            state = next(states)
            if state is None:
                raise TimeoutError
            return {'done': True, 'done_reason': 'stop', 'model': model, 'message': {
                'role': 'assistant', 'content': json.dumps(dict(jaws='closed', base='gap', state=state))}}

        states = iter(outputs)
        requests = []
        with patch.object(vlm, 'request', side_effect=answer):
            result = paired.run(19538, self.root, self.ref, self.out, model=model,
                                record_memory=record_memory)
        return result, requests

    def test_controlled_pairs_counterbalance_and_no_truth_leak(self):
        outputs = ['unknown', 'air_held', 'air_held', 'released_standing']
        result, calls = self.simulate(outputs)
        self.assertEqual(len(calls), 4)
        self.assertEqual(result['score']['gained'], ['0'])
        self.assertEqual(result['score']['lost'], ['1'])
        self.assertEqual(result['score']['image']['abstained'], 1)
        self.assertEqual(result['score']['pixelRule']['correct'], 2)
        self.assertEqual(result['score']['agreementOnly'],
                         {'total': 2, 'correct': 1, 'abstained': 1, 'wrong': 0})
        self.assertFalse(result['plan']['controlEligible'])
        self.assertFalse(result['plan']['trainingEligible'])
        for a, b in [(0, 1), (3, 2)]:
            self.assertEqual(calls[a]['messages'][0]['content'], paired.QUESTION)
            self.assertTrue(calls[b]['messages'][0]['content'].startswith(paired.QUESTION + '\nOpenCV'))
            self.assertEqual(calls[a]['messages'][0]['images'], calls[b]['messages'][0]['images'])
        self.assertNotIn('secret-marker', json.dumps(calls))
        for row in self.rows:
            row['className'] = 'table_supported_jaws_closed'
        self.save()
        self.out = self.root / 'changed-truth'
        self.assertEqual(self.simulate(outputs)[1], calls)

    @patch.object(paired, 'loaded_model', side_effect=ValueError('missing snapshot'))
    def test_missing_requested_snapshot_preserves_individual_results_only(self, loaded):
        with self.assertRaisesRegex(ValueError, 'missing snapshot'):
            self.simulate(['unknown'] * 4, record_memory=True)
        loaded.assert_called_once_with(19538, vlm.MODEL)
        self.assertFalse((self.out / 'evaluation.json').exists())
        self.assertEqual(len(list(self.out.glob('*-image*.json'))), 4)

    def test_only_model_changes_between_runs(self):
        states = ['unknown', 'air_held', 'air_held', 'released_standing']
        small, calls = self.simulate(states)
        self.assertNotIn('loadedModel', small)
        self.out = self.root / 'large'
        model = 'qwen2.5vl:7b'
        large, other = self.simulate(states, model=model, record_memory=True)
        self.assertEqual(large['plan']['model'], model)
        self.assertNotEqual(small['plan']['digest'], large['plan']['digest'])
        self.assertEqual(small['plan']['cases'], large['plan']['cases'])
        self.assertEqual([dict(c, model=model) for c in calls], other)
        self.assertEqual(large['loadedModel'],
                         {'sizeBytes': 1234, 'vramBytes': 1200, 'quantization': 'Q4_K_M'})

    @patch.object(vlm, 'request')
    def test_unpinned_model_never_receives_image(self, send):
        with self.assertRaisesRegex(ValueError, 'unsupported'):
            vlm.predict(19538, b'image', model='unlisted')
        send.assert_not_called()
        send.return_value = {'models': [{'name': 'qwen2.5vl:7b', 'digest': vlm.DIGEST}]}
        with self.assertRaisesRegex(ValueError, 'expected local'):
            paired.run(19538, self.root, self.ref, self.out, model='qwen2.5vl:7b')
        send.assert_called_once_with(19538, '/api/tags')

    @patch.object(vlm, 'request')
    def test_wrong_response_model_or_runtime_digest_is_rejected(self, send):
        send.return_value = {'model': vlm.MODEL, 'message': {'content': '{}'}}
        with self.assertRaisesRegex(ValueError, 'unexpected model'):
            vlm.predict(19538, b'image', model='qwen2.5vl:7b')
        send.return_value = {'models': [{'name': vlm.MODEL, 'digest': 'bad'}]}
        with self.assertRaisesRegex(ValueError, 'pinned model'):
            paired.loaded_model(19538, vlm.MODEL)
        for size, vram in [(False, 0), (0, 0), (15, -1), (100, 101)]:
            send.return_value = {'models': [{'name': vlm.MODEL, 'digest': vlm.DIGEST,
                                             'size': size, 'size_vram': vram}]}
            with self.assertRaisesRegex(ValueError, 'memory counters'):
                paired.loaded_model(19538, vlm.MODEL)

    def test_timeout_on_second_arm_no_partial_score_or_retry(self):
        with self.assertRaises(TimeoutError):
            self.simulate(['air_held', None])
        self.assertTrue((self.out / '0-image.json').is_file())
        self.assertEqual(json.loads((self.out / 'failure.json').read_text())['arm'], 'imageWithPixels')
        self.assertFalse((self.out / 'evaluation.json').exists())
        with self.assertRaises(FileExistsError):
            self.simulate([])

    @patch.object(vlm, 'request')
    def test_duplicate_crop_before_model_query(self, send):
        raw = (self.root / 'inputs/0.png').read_bytes()
        with Image.open(BytesIO(raw)) as image:
            image.putpixel((1, 1), (127, 0, 0))
            image.save(self.root / 'inputs/1.png')
        self.rows[1]['inputSha256'] = hashlib.sha256((self.root / 'inputs/1.png').read_bytes()).hexdigest()
        self.save()
        with self.assertRaisesRegex(ValueError, 'duplicate detail'):
            paired.run(19538, self.root, self.ref, self.out)
        send.assert_not_called()
