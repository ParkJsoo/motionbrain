import base64
from io import BytesIO
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image, ImageDraw

from tools import evaluate_local_vlm as vlm
from tools import select_vlm_objects as selection
from tools import yolo_selection as yolo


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

    def detection(self, name, score, x=30, y=20, w=40, h=200):
        return SimpleNamespace(label=name, confidence=score, x=x, y=y, width=w, height=h,
                               frame_width=400, frame_height=300)

    def hybrid(self, batches, queries, answers):
        calls = []
        path = self.path.with_suffix('.onnx')
        path.write_bytes(b'model')
        with (patch.dict(yolo.replay.MODELS, {yolo.replay.digest(b'model'): 'yolov5s'}),
              patch.object(yolo.cv2.dnn, 'readNetFromONNX'),
              patch.object(yolo, '_detect', side_effect=batches) as detect,
              self.simulate(answers, calls)):
            result = selection.run(self.path, queries, yolo_model=path)
        self.assertFalse(result['controlEligible'])
        self.assertEqual(detect.call_count, len(batches))
        return result, calls

    def dino(self, rows, texts, replies, screens=(), joint=None):
        messages = []
        with (patch('tools.grounding_dino.load_dino') as load, self.simulate(replies, messages)):
            load.return_value.side_effect = [{'dino': rows}, list(screens), joint]
            out = selection.run(self.path, texts, dino_dir=Path('pinned'))
            self.assertEqual(load.return_value.call_count, 1 + bool(rows) + (joint is not None))
            if rows:
                self.assertTrue(load.return_value.call_args_list[1].kwargs['screens'])
            if joint is not None:
                self.assertTrue(load.return_value.call_args.kwargs['cup_check'])
                self.assertEqual(out['detector']['cupScreenDetections'], joint)
        self.assertFalse(out['controlEligible'])
        self.assertEqual(out['schema'], 'motionbrain.dino_selection.v1')
        return out, messages

    def row(self, phrase, box=(30, 20, 70, 220), score=.7):
        return dict(xyxy=list(box), phrase=phrase, score=score,
                    label=phrase if phrase in selection.CLASSES else None)

    def test_dino_only_reviews_relevant_uncertain_crops_once(self):
        rows = [self.row('mug', (260, 40, 360, 150)), self.row('pencil pen'),
                self.row('hammer', (100, 150, 150, 250), .5)]
        out, messages = self.dino(rows, ['머그컵과 볼펜', '연필', '볼펜'],
                                  [{'targets': ['mug', 'pen']}, {'label': 'pen'},
                                   {'targets': ['pencil']}, {'targets': ['pen']}])
        self.assertEqual([r['ids'] for r in out['results']], [[1, 2], [], [1]])
        self.assertEqual([o['label'] for o in out['objects']], ['pen', 'mug'])
        self.assertIsNone(out['objects'][1]['requestMs'])
        self.assertEqual(len(messages), 4)
        self.assertNotIn('images', messages[0])
        self.assertEqual(messages[1]['content'], selection.CLASSIFY)
        self.assertEqual(base64.b64decode(messages[1]['images'][0]),
                         selection.crop_png(self.image, rows[1]['xyxy']))

    def test_dino_treats_screen_and_empty_scene_as_holds(self):
        for rows in ([], [self.row('mug')]):
            out, calls = self.dino(rows, ['머그컵'], [], screens=[[69, 200, 100, 230]])
            self.assertEqual(out['results'][0]['status'], 'hold')
            self.assertEqual((out['objects'], calls), ([], []))

    def test_dino_rechecks_paper_once_then_confirms_each_requested_crop(self):
        rows = [self.row('pencil pen', score=.40), self.row('eraser', (260, 40, 360, 150))]
        screen = [15, 15, 375, 250]
        out, calls = self.dino(rows, ['가위', '볼펜과 지우개', '볼펜'],
                               [{'targets': ['scissors']}, {'targets': ['pen', 'eraser']},
                                {'surface': 'paper'}, {'label': 'pen'}, {'label': 'eraser'},
                                {'targets': ['pen']}], screens=[screen])
        self.assertEqual([r['ids'] for r in out['results']], [[], [1, 2], [1]])
        self.assertEqual(out['detector']['screens'], [screen])
        checks = out['detector']['screenChecks']
        self.assertEqual(len(checks), 1)
        self.assertEqual(checks[0]['bounds'], [0, 0, 400, 300])
        self.assertEqual(len(calls), 6)
        self.assertEqual(base64.b64decode(calls[2]['images'][0]),
                         selection.crop_png(self.image, checks[0]['bounds']))
        self.assertEqual(base64.b64decode(calls[3]['images'][0]),
                         selection.crop_png(self.image, rows[0]['xyxy']))

    def test_dino_never_releases_an_unconfirmed_or_nested_screen_cup(self):
        box = [30, 20, 70, 220]
        for joint in ([], [self.row('mug', score=.69)], [self.row('mug', (31, 20, 60, 220))],
                      [self.row('mug'), self.row('phone screen')], [self.row('mug phone')]):
            out, calls = self.dino([self.row('mug')], ['머그컵'], [{'targets': ['mug']}],
                                   screens=[box], joint=joint)
            self.assertEqual(out['results'][0]['ids'], [])
            self.assertEqual(out['detector']['candidates'][0]['route'], 'screen')
            self.assertFalse(any('images' in call for call in calls))
        for screens in ([box, [0, 0, 400, 300]], [[0, 0, 400, 300]]):
            out, calls = self.dino([self.row('mug')], ['컵'], [], screens=screens)
            self.assertEqual((out['results'][0]['ids'], calls), ([], []))
        for label in ('unknown', 'mug', 'pen'):
            out, calls = self.dino([self.row('mug')], ['머그컵', '컵'],
                                   [{'targets': ['mug']}, {'label': label}, {'targets': ['mug']}],
                                   screens=[box], joint=[self.row('mug')])
            self.assertEqual([r['ids'] for r in out['results']], [[1], [1]] if label == 'mug' else [[], []])
            self.assertEqual(len(calls), 3)

    def test_dino_shifted_cup_must_clear_all_other_masks(self):
        mug = self.row('mug')
        shifted = self.row('mug', (34, 20, 74, 220))
        edge = self.row('phone screen', (70, 20, 110, 220))
        for screens, joint in (([mug['xyxy']], [shifted, edge]),
                               ([mug['xyxy'], edge['xyxy']], [shifted])):
            out, _ = self.dino([mug], ['컵'], [{'targets': ['mug']}, {'label': 'mug'}],
                               screens=screens, joint=joint)
            self.assertEqual(out['results'][0]['ids'], [])

    def test_dino_joint_screen_also_blocks_the_other_direct_cup(self):
        first = self.row('mug')
        other = self.row('mug', (260, 40, 360, 150))
        for review, direct in ((first, other), (other, first)):
            joint = [self.row('phone screen', direct['xyxy'])]
            out, _ = self.dino([first, other], ['컵', '커피잔'], [{'targets': ['mug']}] * 2,
                               screens=[review['xyxy']], joint=joint)
            self.assertEqual([r['ids'] for r in out['results']], [[], []])

    def test_dino_all_masks_must_agree_and_no_screen_fallback_on_failure(self):
        screens = [[0, 0, 380, 240], [10, 10, 380, 255]]
        out, calls = self.dino([self.row('pen')], ['볼펜', '볼펜'],
                               [{'targets': ['pen']}, {'surface': 'paper'}, {'surface': 'display'},
                                {'targets': ['pen']}], screens=screens)
        self.assertEqual([r['ids'] for r in out['results']], [[], []])
        self.assertEqual(len(calls), 4)
        with self.assertRaisesRegex(ValueError, 'invalid screen check'):
            self.dino([self.row('pen')], ['볼펜'],
                      [{'targets': ['pen']}, {'surface': 'notebook'}], screens=screens)

    def test_dino_duplicate_screen_coordinates_count_once_but_remain_in_output(self):
        mask = [0, 0, 380, 240]
        rows = [self.row('pen', score=.4)]
        out, calls = self.dino(rows, ['볼펜'], [{'targets': ['pen']}, {'surface': 'paper'}, {'label': 'pen'}],
                               screens=[mask] * 9)
        self.assertEqual(out['results'][0]['ids'], [1])
        self.assertEqual(out['detector']['screens'], [mask] * 9)
        self.assertEqual(len(out['detector']['screenChecks']), 1)
        self.assertEqual(len(calls), 3)
        out, calls = self.dino(rows, ['볼펜'], [], screens=[[x, 0, 380, 240] for x in range(9)])
        self.assertEqual((out['results'][0]['ids'], calls), ([], []))

    def test_dino_skips_unsupported_screen_reviews(self):
        for row in (self.row('mug', score=.69), self.row('hammer'), self.row('pen', score=.39),
                    self.row('pen screwdriver')):
            out, calls = self.dino([row], ['전부'], [], screens=[row['xyxy']])
            self.assertEqual((out['results'][0]['ids'], calls), ([], []))

    def test_dino_does_not_replace_class_or_pick_partial_pair(self):
        rows = [self.row('mug'), self.row('pencil', (260, 40, 360, 150), .69)]
        out, calls = self.dino(rows, ['볼펜', '머그컵과 연필', '머그컵'],
                               [{'targets': ['pen']}, {'targets': ['mug', 'pencil']},
                                {'label': 'pen'}, {'targets': ['mug']}])
        self.assertEqual(out['results'][0]['reason'], 'no_match')
        self.assertEqual(out['results'][1]['reason'], 'incomplete_targets')
        self.assertEqual([r['ids'] for r in out['results']], [[], [], [1]])
        self.assertEqual(out['objects'][1]['label'], 'unknown')
        self.assertNotIn('images', calls[1])

    def test_dino_limits_candidates_per_request_and_skips_thin_crops(self):
        rows = [self.row('pen', (i*30, 10, i*30+28, 200), .6) for i in range(9)]
        rows.append(self.row('hammer', (350, 10, 360, 200), .55))
        out, calls = self.dino(rows, ['볼펜', '망치'], [{'targets': ['pen']}, {'targets': ['hammer']}])
        self.assertEqual([r['reason'] for r in out['results']], ['too_many_candidates', 'no_match'])
        self.assertEqual(len(calls), 2)
        self.assertEqual(out['detector']['candidates'][-1]['route'], 'too_small')

    def test_dino_holds_for_nested_boxes_and_unsupported_instructions(self):
        rows = [self.row('mug'), self.row('mug', (32, 50, 65, 90))]
        out, calls = self.dino(rows, ['아무거나', '빨간 컵', '모두', '머그컵'],
                               [{'targets': list(selection.CLASSES)}, {'targets': ['mug']}])
        self.assertEqual(len(calls), 2)
        self.assertEqual([r['reason'] for r in out['results']],
                         ['unsupported_request'] * 3 + ['conflicting_boxes'])

    def test_dino_rejects_mixed_backends_and_bad_input_before_inference(self):
        with (patch.object(vlm, 'request') as req, patch('tools.grounding_dino.load_dino') as load):
            with self.assertRaisesRegex(ValueError, 'choose one'):
                selection.run(self.path, ['컵'], dino_dir=self.path, yolo_model=self.path)
            with self.assertRaises(ValueError):
                selection.run(self.path, [], dino_dir=self.path)
            req.assert_not_called()
            load.assert_not_called()

    def test_dino_failure_after_first_result_never_returns_a_partial_batch(self):
        with (patch('tools.grounding_dino.load_dino') as load,
              patch.object(vlm, 'check_model') as check,
              patch.object(selection, 'interpret', return_value=(['mug'], 1))):
            load.return_value.side_effect = [{'dino': [self.row('mug')]}, []]
            check.side_effect = [None, ValueError('changed model')]
            with self.assertRaisesRegex(ValueError, 'changed model'):
                selection.run(self.path, ['컵'], dino_dir=self.path)

    def test_policy_boundaries_and_exclusions(self):
        cases = [('cup', .70, 'direct'), ('scissors', .699, 'confirm'), ('cup', .2, 'confirm'),
                 ('vase', .499, 'excluded'), ('vase', .5, 'review'), ('vase', .70, 'excluded'),
                 ('bottle', .6, 'excluded'), ('remote', .65, 'excluded'), ('cell phone', .55, 'excluded')]
        for name, score, route in cases:
            with self.subTest(name=name, score=score):
                self.assertEqual(yolo.route(name, score), route)

    def test_screen_rejected_and_direct_class_never_reclassified(self):
        rows = [self.detection('cup', .9, 260, 40, 100, 110), self.detection('tv', .55)]
        result, calls = self.hybrid([rows], ['커피 담을 컵', '아무거나 하나', '뭐든 골라줘'],
                                    [{'targets': ['mug']}])
        self.assertEqual([r['ids'] for r in result['results']], [[2], [], []])
        self.assertEqual(result['objects'][0]['requestMs'], None)
        self.assertFalse(result['detector']['mirrored'])
        self.assertEqual(len(calls), 1)
        self.assertNotIn('images', calls[0])

    @patch.object(vlm, 'check_model')
    def test_screen_containing_cup_excludes_both_before_any_request(self, check):
        rows = [self.detection('cup', .99), self.detection('laptop', .6, 10, 10, 200, 260)]
        result, calls = self.hybrid([rows], ['컵'], [])
        self.assertEqual(result['results'][0]['reason'], 'no_eligible_candidates')
        self.assertEqual([r['route'] for r in result['detector']['candidates']], ['overlap'] * 2)
        self.assertFalse(calls)
        check.assert_not_called()

    def test_mirrored_detection_maps_back_and_confirms_original_crop(self):
        rows = [self.detection('cup', .36, 330.25, 20.25, 39.5, 199.5)]
        result, calls = self.hybrid([[], rows], ['컵'], [{'label': 'mug'}, {'targets': ['mug']}])
        self.assertTrue(result['detector']['mirrored'])
        self.assertEqual(result['objects'][0]['xyxy'], [30, 20, 70, 220])
        self.assertEqual(result['results'][0]['ids'], [1])
        im = Image.open(BytesIO(base64.b64decode(calls[0]['images'][0])))
        self.assertEqual(im.getpixel((im.width//2, im.height//2)), (255, 0, 0))

    def test_higher_scoring_cup_cannot_suppress_screen_in_decoder(self):
        path = self.path.with_suffix('.onnx')
        path.write_bytes(b'model')
        labels = yolo.replay.load_labels(str(yolo.replay.LABELS))
        raw = np.zeros((1, 25200, 85), dtype=np.float32)
        for i, (name, width, score) in enumerate([('cup', 288, .95), ('tv', 320, .80),
                                                    ('cup', 286, .90)]):
            raw[0, i, :5] = (320, 320, width, width, score)
            raw[0, i, 5 + labels.index(name)] = 1.
        with (patch.dict(yolo.replay.MODELS, {yolo.replay.digest(b'model'): 'yolov5s'}),
              patch.object(yolo.cv2.dnn, 'readNetFromONNX') as load,
              self.simulate([{'targets': ['mug']}], [])):
            load.return_value.forward.return_value = raw
            result = selection.run(self.path, ['컵'], yolo_model=path)
        self.assertEqual(result['results'][0]['ids'], [])
        self.assertEqual([c['route'] for c in result['detector']['candidates']], ['overlap'] * 2)
        load.return_value.forward.assert_called_once()

    def test_suppressed_screen_still_masks_cup_at_far_edge(self):
        path = self.path.with_suffix('.onnx')
        path.write_bytes(b'model')
        labels = yolo.replay.load_labels(str(yolo.replay.LABELS))
        raw = np.zeros((1, 25200, 85), dtype=np.float32)
        rows = [('tv', .9, 140, 140, 200, 200), ('laptop', .8, 200, 140, 200, 200),
                ('cup', .95, 270, 125, 40, 50)]
        for i, (name, score, cx, cy, w, h) in enumerate(rows):
            raw[0, i, :5] = (cx*1.6, cy*1.6 + 80, w*1.6, h*1.6, score)
            raw[0, i, 5 + labels.index(name)] = 1.
        with (patch.dict(yolo.replay.MODELS, {yolo.replay.digest(b'model'): 'yolov5s'}),
              patch.object(yolo.cv2.dnn, 'readNetFromONNX') as load,
              self.simulate([{'targets': ['mug']}], [])):
            load.return_value.forward.return_value = raw
            result = selection.run(self.path, ['컵'], yolo_model=path)
        self.assertEqual(result['results'][0]['ids'], [])
        self.assertEqual([c['route'] for c in result['detector']['candidates']], ['excluded', 'overlap'])

    def test_low_score_disagreement_holds_and_review_only_sees_pixels(self):
        for name, expected in [('cup', []), ('toilet', [1])]:
            result, calls = self.hybrid([[self.detection(name, .61)]], ['연필', '컵'],
                                        [{'label': 'pencil'}, {'targets': ['pencil']}, {'targets': ['mug']}])
            self.assertEqual(result['results'][0]['ids'], expected)
            self.assertEqual(calls[0]['content'], selection.CLASSIFY)
            self.assertEqual(len(calls), 3)
            if not expected:
                self.assertEqual(result['results'][1]['reason'], 'uncertain_scene')

    def test_ambiguous_full_vocabulary_response_holds(self):
        result, _ = self.hybrid([[self.detection('cup', .85)]], ['하나만'],
                                [{'targets': list(selection.CLASSES)}])
        self.assertEqual(result['results'][0]['reason'], 'unsupported_request')

    def test_empty_scene_flips_only_once_and_detector_failure_does_not_flip(self):
        result, _ = self.hybrid([[], []], ['컵'], [])
        self.assertEqual(result['results'][0]['reason'], 'no_candidates')
        with self.assertRaisesRegex(ValueError, 'failed'):
            self.hybrid([ValueError('failed')], ['컵'], [])

    def test_invalid_candidate_does_not_trigger_vlm(self):
        for rows in [[self.detection('cup', float('nan'))], [self.detection('cup', .8, w=0)],
                     [self.detection('cup', .9, x=10 + 35*i, w=20) for i in range(9)]]:
            with self.assertRaises(ValueError):
                self.hybrid([rows], ['컵'], [])

    @patch.object(vlm, 'request')
    def test_hybrid_jpeg_and_image_limits_and_wrong_weights(self, request):
        jpg = self.path.with_suffix('.jpg')
        self.image.save(jpg)
        self.assertEqual(yolo.read_image(jpg)[1].size, self.image.size)
        with self.assertRaisesRegex(ValueError, 'pinned'):
            selection.run(jpg, ['컵'], yolo_model=jpg)
        Image.new('RGB', (1920, 1081)).save(self.path)
        with self.assertRaisesRegex(ValueError, '2073600'):
            yolo.read_image(self.path)
        request.assert_not_called()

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
