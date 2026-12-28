"""Offline tests with synthetic panels and a fake loopback server."""
import base64
import hashlib
from io import BytesIO
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from PIL import Image

from tools import evaluate_local_vlm as vlm


def reply(state='air_held'):
    return {'done': True, 'done_reason': 'stop', 'model': vlm.MODEL,
            'message': {'role': 'assistant', 'content': json.dumps(
                {'state': state, 'jaws': 'closed', 'base': 'gap'})}}


TAGS = {'models': [{'name': vlm.MODEL, 'digest': vlm.DIGEST}]}
VERSION = {'version': 'test'}


class LocalVisionTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.out = self.root / 'run'
        self.inputs = self.root / 'inputs'
        self.inputs.mkdir()
        self.rows = []
        for index, state in enumerate(vlm.STATES):
            name = f'{index:02}'
            path = self.inputs / f'{name}.png'
            Image.new('RGB', (8, 8), (index, 10, 20)).save(path)
            self.rows.append({'id': name, 'className': state, 'private': 'never pass this',
                              'inputSha256': hashlib.sha256(path.read_bytes()).hexdigest()})
        self.save_key()

    def save_key(self):
        (self.root / 'source-key.json').write_text(json.dumps({'rows': self.rows}))

    @patch.object(vlm, 'request')
    def test_counts_and_no_label_leakage(self, send):
        send.side_effect = [TAGS, VERSION, reply(), reply('unknown'), reply(), TAGS]
        result = vlm.run(19538, self.out, dataset=self.root)
        self.assertEqual(result['score'], {'total': 3, 'correct': 1, 'abstained': 1, 'wrong': 1, 'inconsistent': 0})
        self.assertFalse(result['plan']['controlEligible'])
        self.assertFalse(result['plan']['trainingEligible'])
        self.assertEqual(result, json.loads((self.out / 'evaluation.json').read_text()))
        for i, call in enumerate(send.call_args_list[2:5]):
            port, endpoint, data = call.args
            self.assertEqual((port, endpoint), (19538, '/api/chat'))
            self.assertNotIn('never pass this', json.dumps(data))
            raw = (self.inputs / f'{i:02}.png').read_bytes()
            self.assertEqual(data['messages'], [{'content': vlm.PROMPT, 'role': 'user',
                                                'images': [base64.b64encode(raw).decode()]}])

    @patch.object(vlm, 'request')
    def test_single_has_no_score_and_does_not_overwrite(self, send):
        send.side_effect = [TAGS, VERSION, reply(), TAGS]
        image = self.inputs / '00.png'
        self.assertIsNone(vlm.run(19538, self.out, image=image)['score'])
        with self.assertRaises(FileExistsError):
            vlm.run(19538, self.out, image=image)
        self.assertEqual(send.call_count, 4)

    @patch.object(vlm, 'request')
    def test_preflight_checks_all_inputs_before_sending(self, send):
        for field, value in [('id', '../00'), ('id', '00'), ('inputSha256', 'bad'), ('className', 'unknown')]:
            with self.subTest(field=field), patch.dict(self.rows[2], {field: value}):
                self.save_key()
                with self.assertRaises(ValueError):
                    vlm.run(19538, self.out, dataset=self.root)
        (self.inputs / '02.png').write_bytes((self.inputs / '01.png').read_bytes())
        self.rows[2]['inputSha256'] = self.rows[1]['inputSha256']
        self.save_key()
        with self.assertRaises(ValueError):
            vlm.run(19538, self.out, dataset=self.root)
        send.assert_not_called()

    @patch.object(vlm, 'request')
    def test_truncated_answer_stops_and_preserves_partial_rows(self, send):
        send.side_effect = [TAGS, VERSION, reply(), dict(reply(), done_reason='length')]
        with self.assertRaisesRegex(ValueError, 'length'):
            vlm.run(19538, self.out, dataset=self.root)
        self.assertTrue((self.out / '00.json').is_file())
        self.assertEqual(json.loads((self.out / 'failure.json').read_text())['id'], '01')
        self.assertFalse((self.out / 'evaluation.json').exists())
        self.assertEqual(send.call_count, 4)

    @patch.object(vlm, 'request')
    def test_clue_conflicts_are_separate_from_label_matches(self, send):
        send.side_effect = [TAGS, VERSION, reply(), reply('unknown'), reply('released_standing'), TAGS]
        result = vlm.run(19538, self.out, dataset=self.root)
        self.assertEqual(result['score']['correct'], 2)
        self.assertEqual(result['score']['inconsistent'], 1)
        self.assertEqual([r['cluesConsistent'] for r in result['rows']], [True, None, False])

    @patch.object(vlm, 'request')
    def test_reject_unexpected_model_before_sending_images(self, send):
        send.return_value = {'models': [{'name': vlm.MODEL, 'digest': '0' * 64}]}
        with self.assertRaises(ValueError):
            vlm.run(19538, self.out, dataset=self.root)
        send.assert_called_once_with(19538, '/api/tags')

    @patch.object(vlm, 'request')
    def test_invalid_outputs_are_not_abstentions(self, send):
        for content in ['{}', 'not json', '{"state":"unknown","state":"air_held","jaws":"closed","base":"gap"}',
                        '{"state":"unknown","jaws":"closed","base":"gap","command":"move"}',
                        '{"state":"unknown","jaws":"closed","base":"invisible"}']:
            response = reply()
            response['message']['content'] = content
            send.return_value = response
            with self.subTest(content=content), self.assertRaises(ValueError):
                vlm.predict(19538, b'image')

    @patch.object(vlm, 'request')
    def test_detail_input_is_cropped_and_bound_to_original(self, send):
        image = self.inputs / '00.png'
        with self.assertRaisesRegex(ValueError, '1280x690'):
            vlm.run(19538, self.out, image=image, detail=True)
        send.assert_not_called()
        original = Image.new('RGB', (1280, 690))
        original.paste('red', (960, 45, 1280, 600))
        original.save(image)
        send.side_effect = [TAGS, VERSION, reply(), TAGS]
        result = vlm.run(19538, self.out, image=image, detail=True)
        msg = send.call_args_list[2].args[2]['messages'][0]
        self.assertEqual(msg['content'], vlm.DETAIL_PROMPT)
        raw = base64.b64decode(msg['images'][0])
        with Image.open(BytesIO(raw)) as crop:
            self.assertEqual(crop.size, (320, 555))
            self.assertEqual(crop.getcolors(), [(320 * 555, (255, 0, 0))])
        self.assertEqual(result['rows'][0]['inputSha256'], hashlib.sha256(image.read_bytes()).hexdigest())
        self.assertEqual(result['rows'][0]['sentSha256'], hashlib.sha256(raw).hexdigest())

    @patch.object(vlm, 'request')
    def test_detail_rejects_same_sent_panel_despite_different_headers(self, send):
        for i, row in enumerate(self.rows):
            image = Image.new('RGB', (1280, 690))
            image.putpixel((0, 0), (i, 0, 0))
            path = self.inputs / (row['id'] + '.png')
            image.save(path)
            row['inputSha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
        self.save_key()
        with self.assertRaisesRegex(ValueError, 'duplicate detail'):
            vlm.run(19538, self.out, dataset=self.root, detail=True)
        send.assert_not_called()

    @patch.object(vlm, 'request')
    def test_reject_model_change(self, send):
        wrong = {'models': [{'name': vlm.MODEL, 'digest': '0' * 64}]}
        send.side_effect = [TAGS, VERSION, reply(), wrong]
        with self.assertRaises(ValueError):
            vlm.run(19538, self.out, image=self.inputs / '00.png')
        self.assertFalse((self.out / 'evaluation.json').exists())

    @patch.object(vlm, 'HTTPConnection')
    def test_loopback_only_and_no_redirect(self, client):
        conn = client.return_value
        conn.getresponse.return_value.status = 307
        with self.assertRaisesRegex(ValueError, '307'):
            vlm.request(19538, '/api/chat', {'test': True})
        client.assert_called_once_with('127.0.0.1', 19538, timeout=60)
        conn.request.assert_called_once()
        conn.close.assert_called_once()
