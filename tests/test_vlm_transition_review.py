import base64
import json
import unittest
from io import BytesIO
from unittest.mock import call, patch

from PIL import Image

from tools import vlm_transition_review as review


class TransitionReviewTest(unittest.TestCase):
    def setUp(self):
        self.side = [Image.new('RGB', (480, 640), c) for c in ('red', 'blue')]
        self.top = [Image.new('RGB', (320, 240), c) for c in ('white', 'yellow')]
        self.answer = dict(tip='down', pillar='rose', jaws='same', evidence='Visible change.')

    def test_cameras_and_time_order(self):
        panel = Image.open(BytesIO(review.panel(self.side, self.top)))
        self.assertEqual(panel.size, (976, 896))
        self.assertEqual(panel.getpixel((100, 50)), (255, 255, 255))
        self.assertEqual(panel.getpixel((596, 50)), (255, 255, 0))
        self.assertEqual(panel.getpixel((0, 256)), (255, 0, 0))
        self.assertEqual(panel.getpixel((495, 256)), (0, 0, 0))
        self.assertEqual(panel.getpixel((496, 256)), (0, 0, 255))
        self.assertEqual(Image.open(BytesIO(review.panel(self.side))).size, (976, 640))

    def test_area_limit_counts_only_rendered_rows(self):
        pair = [Image.new('RGB', (960, 960)) for _ in range(2)]
        self.assertEqual(Image.open(BytesIO(review.panel(pair))).size, (1936, 960))
        with self.assertRaises(ValueError):
            review.panel(pair, self.top)

    def test_target_ticks_do_not_overwrite_center_or_source(self):
        panel = Image.open(BytesIO(review.panel(self.side, self.top, target_y=100)))
        for x in (10, 460, 506, 956):
            self.assertEqual(panel.getpixel((x, 356)), (0, 255, 255))
        self.assertEqual(panel.getpixel((240, 356)), (255, 0, 0))
        self.assertEqual(self.side[0].getpixel((10, 100)), (255, 0, 0))

    def test_reject_incompatible_layout(self):
        for sides, tops, y in ((self.side[:1], self.top, None), (self.side, None, 100),
                               (self.side, self.top, 638), (self.side, self.top[:1], None),
                               (self.side, self.side, None), (self.top, self.top, 50),
                               (self.side + self.side, None, None)):
            with self.assertRaises(ValueError):
                review.panel(sides, tops, target_y=y)

    def test_reverse_inconsistency_is_field_specific(self):
        reverse = dict(self.answer, tip='up', pillar='lowered')
        check = review.consistent_changes(self.answer, reverse)
        self.assertEqual(check, dict(tip='down', pillar='rose', jaws='same'))
        reverse.update(tip='down', jaws='unclear')
        self.assertEqual(review.consistent_changes(self.answer, reverse),
                         dict(tip='unclear', pillar='rose', jaws='unclear'))
        for key, options in review.FIELDS.items():
            for value in options:
                other = review.REVERSE.get(value, value)
                self.assertIn(other, options)
                self.assertEqual(review.REVERSE.get(other, other), value)

    def test_response_validation(self):
        for change in (dict(evidence='  '), dict(tip='left'), dict(extra=True), dict(pillar=None)):
            with self.assertRaises(ValueError):
                review.consistent_changes(self.answer, dict(self.answer, **change))

    @patch.object(review.vlm, 'request')
    def test_comparison_model_identity_and_unchanged_inputs(self, request):
        model = 'gemma3:4b-it-q4_K_M'
        tag = {'name': model, 'digest': review.vlm.pinned_digest(model)}
        response = dict(model=model, done=True, done_reason='stop',
                        message=dict(role='assistant', content=json.dumps(self.answer)))
        request.side_effect = [{'models': [tag]}, response, {'models': [tag]}]
        answer, _ = review.review(1234, self.side, self.top, model=model)
        self.assertEqual(answer, self.answer)
        payload = request.call_args_list[1].args[2]
        self.assertEqual(payload['model'], model)
        self.assertEqual(payload['format'], review.schema(review.FIELDS))
        self.assertEqual(payload['options'], review.vlm.OPTIONS)
        message, = payload['messages']
        self.assertEqual(message['content'], review.PROMPT)
        self.assertEqual(base64.b64decode(message['images'][0]), review.panel(self.side, self.top))
        changed = dict(tag, digest='unexpected')
        request.side_effect = [{'models': [tag]}, response, {'models': [changed]}]
        with self.assertRaisesRegex(ValueError, 'digest'):
            review.review(1234, self.side, self.top, model=model)

    @patch.object(review.vlm, 'request')
    def test_no_inference_with_unknown_or_changed_model(self, request):
        with self.assertRaisesRegex(ValueError, 'unsupported'):
            review.review(1234, self.side, model='gemma3:latest')
        request.assert_not_called()
        model = 'gemma3:4b-it-q4_K_M'
        request.return_value = {'models': [dict(name=model, digest='unexpected')]}
        with self.assertRaisesRegex(ValueError, 'digest'):
            review.review(1234, self.side, model=model)
        request.assert_called_once_with(1234, '/api/tags')

    @patch.object(review.vlm, 'check_model')
    @patch.object(review.vlm, 'structured_chat')
    def test_local_model_and_separate_target_question(self, chat, check):
        chat.return_value = (self.answer, '', 10)
        self.assertEqual(review.review(1234, self.side), (self.answer, 10))
        self.assertEqual(check.call_args_list, [call(1234, review.MODEL)] * 2)
        self.assertEqual(chat.call_args.args[2], review.PROMPT)
        target = dict(rose='yes', reached='no', evidence='Below mark.')
        chat.return_value = (target, '', 20)
        self.assertEqual(review.review(1234, self.side, self.top, target_y=40), (target, 20))
        self.assertEqual(chat.call_args.kwargs['schema'], review.schema(review.TARGET_FIELDS))
        self.assertEqual(chat.call_args.args[2], review.TARGET_PROMPT)
