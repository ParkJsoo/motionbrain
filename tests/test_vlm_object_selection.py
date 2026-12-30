import base64
from io import BytesIO
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image, ImageDraw

from tools import evaluate_local_vlm as vlm
from tools import select_vlm_objects as selection


class SelectionTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / 'never-send-the-filename.png'
        self.image = Image.new('RGB', (400, 300), 'white')
        draw = ImageDraw.Draw(self.image)
        draw.rectangle((30, 20, 69, 219), fill='red')
        draw.rectangle((260, 40, 359, 149), fill='blue')
        self.image.save(self.path)

    def simulate(self, answers, requests):
        replies = iter(answers)

        def request(port, endpoint, payload=None, **kwargs):
            self.assertEqual(port, 11434)
            if endpoint == '/api/tags':
                return {'models': [{'name': vlm.MODEL, 'digest': vlm.DIGEST}]}
            self.assertEqual(endpoint, '/api/chat')
            self.assertEqual(len(payload['messages']), 1)
            requests.append(payload['messages'][0])
            value = next(replies)
            return dict(model=vlm.MODEL, done=True, done_reason='stop',
                        message=dict(role='assistant', content=json.dumps(value)))

        return patch.object(vlm, 'request', side_effect=request)

    def test_classify_once_then_change_query_without_disclosing_scene(self):
        calls = []
        answers = [{'label': 'screwdriver'}, {'label': 'mug'},
                   {'targets': ['screwdriver']}, {'targets': ['mug']},
                   {'targets': ['hammer']}, {'targets': []}, {'targets': ['mug', 'screwdriver']}]
        queries = ['나사 조일 때 쓸 것', '커피 마실 때 쓸 것', '망치', '아무거나', '머그컵과 드라이버']
        with self.simulate(answers, calls):
            data = selection.run(self.path, queries)
        self.assertIs(data['controlEligible'], False)
        self.assertEqual([o['xyxy'] for o in data['objects']], [[30, 20, 70, 220], [260, 40, 360, 150]])
        self.assertEqual([r['ids'] for r in data['results']], [[1], [2], [], [], [1, 2]])
        self.assertEqual([r.get('reason') for r in data['results']],
                         [None, None, 'no_match', 'unsupported_request', None])
        self.assertEqual(data['results'][-1]['status'], 'multiple')
        self.assertEqual(len(calls), 7)
        for message, color in zip(calls[:2], [(255, 0, 0), (0, 0, 255)]):
            self.assertEqual(message['content'], selection.CLASSIFY)
            crop = Image.open(BytesIO(base64.b64decode(message['images'][0])))
            self.assertEqual(crop.getpixel((crop.width//2, crop.height//2)), color)
        for query, message in zip(queries, calls[2:]):
            self.assertNotIn('images', message)
            self.assertEqual(message['content'], selection.INTERPRET + json.dumps(query, ensure_ascii=False))
        self.assertNotIn(self.path.name, str(calls))

    def test_no_target_when_a_candidate_is_unknown(self):
        with self.simulate([{'label': 'pen'}, {'label': 'unknown'}, {'targets': ['pen']}], []):
            row, = selection.run(self.path, ['볼펜'])['results']
        self.assertEqual((row['status'], row['reason'], row['ids']), ('hold', 'uncertain_scene', []))

    def test_identical_objects_do_not_create_an_arbitrary_winner(self):
        objects = [{'id': i, 'label': 'pen'} for i in (1, 2)]
        self.assertEqual(selection.match(objects, ['pen']), {'status': 'multiple', 'ids': [1, 2]})

    def test_padding_does_not_include_a_second_candidate(self):
        im = Image.new('RGB', (720, 400), 'white')
        draw = ImageDraw.Draw(im)
        draw.rectangle((100, 200, 599, 219), fill='red')
        draw.rectangle((300, 242, 333, 260), fill='blue')
        im.save(self.path)
        calls = []
        with self.simulate([{'label': 'pencil'}, {'label': 'eraser'}, {'targets': ['pencil']}], calls):
            selection.run(self.path, ['연필'])
        for call, forbidden in zip(calls[:2], [(0, 0, 255), (255, 0, 0)]):
            crop = Image.open(BytesIO(base64.b64decode(call['images'][0])))
            self.assertFalse(np.any(np.all(np.asarray(crop) == forbidden, axis=2)))

    def test_common_unsupported_modifiers_are_not_sent_as_class_queries(self):
        with patch.object(vlm, 'structured_chat') as chat:
            for text in ['빨간색 물건', '오른쪽 도구', '연필 말고 컵', '망치를 집지 말아 줘',
                         '집지 마', '집지 말고 기다려 줘', '고르지 말라니까']:
                self.assertEqual(selection.interpret(text, 11434, vlm.MODEL), ([], None))
        chat.assert_not_called()

    def test_requests_to_name_a_tool_are_not_prohibitions(self):
        for text in ['종이를 오리는 도구가 뭔지 말해줘', '종이를 자르는 도구가 무엇인지 말해 줘']:
            with self.subTest(text=text), self.simulate([{'targets': ['scissors']}], []):
                self.assertEqual(selection.interpret(text, 11434, vlm.MODEL)[0], ['scissors'])

    @patch.object(vlm, 'request')
    def test_nested_candidate_boxes_are_rejected_before_any_request(self, request):
        im = Image.new('RGB', (400, 300), 'white')
        draw = ImageDraw.Draw(im)
        draw.rectangle((25, 25, 370, 270), outline='black', width=10)
        draw.rectangle((100, 100, 130, 130), fill='red')
        im.save(self.path)
        with self.assertRaisesRegex(ValueError, 'overlap'):
            selection.run(self.path, ['연필'])
        request.assert_not_called()

    @patch.object(vlm, 'request')
    def test_empty_image_and_rejected_inputs_do_not_start_inference(self, request):
        im = Image.new('RGB', (320, 240), 'white')
        im.save(self.path)
        row, = selection.run(self.path, ['연필'])['results']
        self.assertEqual((row['reason'], row['ids']), ('no_candidates', []))
        for queries in [[], [' '], ['연필'] * 33, ['가' * 257]]:
            with self.assertRaises(ValueError):
                selection.run(self.path, queries)
        for port in [True, 0, 65536]:
            with self.assertRaises(ValueError):
                selection.run(self.path, ['연필'], port=port)
        im.convert('RGBA').save(self.path)
        with self.assertRaises(ValueError):
            selection.run(self.path, ['연필'])
        ImageDraw.Draw(im).rectangle((0, 30, 48, 80), fill='black')
        im.save(self.path)
        with self.assertRaisesRegex(ValueError, 'border'):
            selection.run(self.path, ['연필'])
        request.assert_not_called()

    def test_malformed_responses_cannot_emit_a_selection(self):
        labels = [{'label': 'mug'}, {'label': 'pen'}]
        for bad in [{'targets': 'mug'}, {'targets': ['mug', 'mug']}, {'targets': ['unknown']},
                    {'targets': ['mug'], 'ids': [1]}, {'targets': [None]}, {}]:
            with self.subTest(bad=bad), self.simulate(labels + [bad], []):
                with self.assertRaisesRegex(ValueError, 'target classes'):
                    selection.run(self.path, ['머그컵'])
        with self.simulate([{'label': 'mug', 'action': 'pick'}], []):
            with self.assertRaisesRegex(ValueError, 'visual class'):
                selection.run(self.path, ['머그컵'])

    @patch.object(vlm, 'request')
    def test_too_many_objects_fail_before_inference(self, request):
        im = Image.new('RGB', (400, 300), 'white')
        for x in (30, 130, 230):
            for y in (30, 130, 230):
                ImageDraw.Draw(im).rectangle((x, y, x+25, y+25), fill='black')
        im.save(self.path)
        with self.assertRaisesRegex(ValueError, 'too many candidates'):
            selection.run(self.path, ['가위'])
        request.assert_not_called()

    @patch.object(vlm, 'check_model')
    @patch.object(vlm, 'structured_chat', side_effect=TimeoutError)
    def test_timeout_does_not_retry_or_return_ids(self, chat, check):
        with self.assertRaises(TimeoutError):
            selection.run(self.path, ['볼펜'])
        self.assertEqual(chat.call_count, 1)
        check.assert_called_once()

    @patch.object(vlm, 'request', return_value={'models': [{'name': vlm.MODEL, 'digest': 'wrong'}]})
    def test_wrong_model_stops_before_sending_pixels(self, request):
        with self.assertRaisesRegex(ValueError, 'digest'):
            selection.run(self.path, ['연필'])
        request.assert_called_once_with(11434, '/api/tags')

    @patch.object(vlm, 'check_model', side_effect=[None, ValueError('model changed')])
    def test_recheck_fails_instead_of_returning_partial_results(self, check):
        with self.simulate([{'label': 'pen'}, {'label': 'mug'}, {'targets': ['mug']}], []):
            with self.assertRaisesRegex(ValueError, 'model changed'):
                selection.run(self.path, ['컵'])
        self.assertEqual(check.call_count, 2)
