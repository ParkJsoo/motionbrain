"""In-memory requests with a tiny fixed-output graph, never a camera or trained weights."""
import asyncio
import io
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

import httpx
import numpy as np
from fastapi.testclient import TestClient
from onnx import TensorProto, helper, numpy_helper
from PIL import Image

from learning import robot_yolo as yolo
from services.vision import api
from services.vision.engine import Engine

HEADERS = {'X-Frame-Id': 'record:51', 'Content-Type': 'image/png'}


def image(size=(640, 640), fmt='PNG'):
    out = io.BytesIO()
    Image.new('RGB', size, (80, 90, 120)).save(out, fmt)
    return out.getvalue()


def crowded_output():
    # The last candidate lives in preview padding but is visible on full frames.
    rows = np.zeros((1, 25200, 7), dtype=np.float32)
    for i in range(64):
        rows[0, i] = [30 + 60*(i % 10), 110 + 60*(i // 10), 20, 20, 1, .01, .98]
    rows[0, 64] = [30, 20, 20, 20, 1, .01, .98]
    return rows


def graph(root, rows=None):
    if rows is None:
        rows = np.zeros((1, 25200, 7), dtype=np.float32)
        rows[0, :2] = [[320, 220, 40, 100, 1, .91, .01], [240, 100, 80, 60, 1, .1, .99]]
    node = helper.make_node('Constant', [], ['output0'], value=numpy_helper.from_array(rows))
    net = helper.make_graph([node], 'fixture',
                            [helper.make_tensor_value_info('images', TensorProto.FLOAT, [1, 3, 640, 640])],
                            [helper.make_tensor_value_info('output0', TensorProto.FLOAT, list(rows.shape))])
    raw = helper.make_model(net, opset_imports=[helper.make_opsetid('', 17)], ir_version=9).SerializeToString()
    receipt = dict(sha256=yolo.sha(raw), plan=dict(classes=yolo.CLASSES, score=yolo.SCORE,
                                                   nms=yolo.NMS, controlEligible=False))
    (root / 'model.onnx').write_bytes(raw)
    (root / 'trained.json').write_text(json.dumps(receipt))


class VisionTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        graph(self.root)
        self.engine = Engine(self.root, 'ort-cpu')
        self.client = self.enterContext(TestClient(api.create_app(lambda: self.engine)))

    def post(self, body, **headers):
        return self.client.post('/v1/detect', content=body, headers=HEADERS | headers)

    def test_contract_and_projection(self):
        self.assertTrue(self.client.get('/readyz').json()['ready'])
        info = self.client.get('/v1/model').json()
        self.assertEqual(info['provider'], 'CPUExecutionProvider')
        raw = image()
        first = self.post(raw).json()
        self.assertEqual(first['modelSha256'], info['modelSha256'])
        self.assertEqual(first['imageSha256'], yolo.sha(raw))
        self.assertEqual(first['boxes'][0]['xywh'], [300, 170, 40, 100])
        self.assertIsNone(first['pillar'])  # No pink support for the mock candidate.
        self.assertFalse(first['controlEligible'])
        second = self.post(image((1920, 1080), 'JPEG'),
                           **{'Content-Type': 'image/jpeg', 'X-Frame-Id': 'other'}).json()
        self.assertEqual(second['sourceFrameId'], 'other')
        self.assertEqual(second['detectionSourceFrameId'], 'other')
        self.assertEqual(second['boxes'][0]['xywh'], [870, 345, 60, 150])
        self.assertEqual(second['imageSize'], [1920, 1080])
        self.assertGreater(second['timingMs']['total'], 0)
        self.assertEqual(self.client.post('/actions').status_code, 404)

    def test_preview_geometry_and_explicit_profile(self):
        headers = {'X-Frame-Profile': 'external-preview-v1', 'Content-Type': 'image/jpeg'}
        raw = image((640, 480), 'JPEG')
        self.assertEqual(self.client.get('/v1/model').json()['previewSize'], [640, 480])
        self.assertEqual(self.post(raw, **{'Content-Type': 'image/jpeg'}).status_code, 422)
        self.assertEqual(self.post(image(fmt='JPEG'), **headers).status_code, 422)
        self.assertEqual(self.post(raw, **{'X-Frame-Profile': 'unknown'}).status_code, 400)
        result = self.post(raw, **headers).json()
        self.assertEqual(result['imageSize'], [640, 480])
        self.assertEqual(result['imageSha256'], yolo.sha(raw))
        self.assertFalse(result['controlEligible'])
        self.assertEqual(result['boxes'][0]['xywh'], [300, 90, 40, 100])
        self.assertEqual(result['boxes'][1]['xywh'], [200, 0, 80, 50])
        rows = np.zeros((1, 25200, 7), dtype=np.float32)
        rows[0, :2] = [[320, 20, 40, 20, 1, .91, .01], [240, 550, 80, 60, 1, .1, .99]]
        with patch.object(self.engine.model, 'forward', return_value=rows) as forward:
            result = self.post(raw, **headers).json()
        tensor = forward.call_args.args[0]
        self.assertTrue(np.allclose(tensor[0, :, :80], 114/255))
        self.assertTrue(np.allclose(tensor[0, :, 560:], 114/255))
        self.assertFalse(np.allclose(tensor[0, :, 80:560], 114/255))
        self.assertEqual(result['pillarSource'], 'missing')
        self.assertEqual(len(result['boxes']), 1)
        self.assertEqual(result['boxes'][0]['xywh'], [200, 440, 80, 40])

    def test_preview_truncated_pillar_is_only_a_candidate(self):
        for top in (0, 190, 380):
            with self.subTest(top=top):
                img = Image.new('RGB', (640, 480))
                img.paste((200, 30, 107), (300, top, 340, top+100))
                out = io.BytesIO()
                img.save(out, 'PNG')
                rows = np.zeros((1, 25200, 7), dtype=np.float32)
                rows[0, 0] = [320, 80+top+50, 40, 100, 1, .91, .01]
                with patch.object(self.engine.model, 'forward', return_value=rows):
                    result = self.post(out.getvalue(), **{'X-Frame-Profile': 'external-preview-v1'}).json()
                self.assertEqual(result['boxes'][0]['xywh'], [300, top, 40, 100])
                if top == 190:
                    self.assertEqual(result['pillar'], result['boxes'][0])
                else:
                    self.assertIsNone(result['pillar'])
                    self.assertEqual(result['pillarSource'], 'ambiguous_or_rejected')

    def test_response_contracts(self):
        schema = self.client.get('/openapi.json').json()
        for path, verb in [('/healthz', 'get'), ('/readyz', 'get'), ('/v1/model', 'get'), ('/v1/detect', 'post')]:
            response = schema['paths'][path][verb]['responses']['200']
            self.assertIn('$ref', response['content']['application/json']['schema'])
        detection = schema['components']['schemas']['Detection']
        self.assertEqual(detection['properties']['boxes']['maxItems'], 64)
        self.assertEqual(detection['properties']['controlEligible']['const'], False)
        self.assertEqual(self.post(image(), **{'X-Frame-Id': 'a'*121}).status_code, 422)

    def test_too_many_boxes_rejects_only_that_frame(self):
        rows = crowded_output()
        with patch.object(self.engine.model, 'forward', return_value=rows):
            rejected = self.post(image())
            self.assertEqual(rejected.status_code, 422)
            self.assertEqual(rejected.json()['detail'], 'too_many_detections')
            self.assertEqual(self.client.get('/readyz').json(), {'ready': True, 'busy': False})
            result = self.post(image((640, 480)), **{'X-Frame-Profile': 'external-preview-v1'})
            self.assertEqual(len(result.json()['boxes']), 64)
        self.assertEqual(self.post(image()).status_code, 200)

    def test_bad_upload_and_recovery(self):
        self.assertEqual(self.post(b'').status_code, 400)
        self.assertEqual(self.post(b'not png').status_code, 422)
        self.assertEqual(self.post(image((320, 240))).status_code, 422)
        self.assertEqual(self.post(image(), **{'Content-Type': 'image/jpeg'}).status_code, 422)
        self.assertEqual(self.post(b'{}', **{'Content-Type': 'application/json'}).status_code, 415)
        self.assertEqual(self.post(image(), **{'X-Frame-Id': 'a/b'}).status_code, 422)
        self.assertEqual(self.client.post('/v1/detect').status_code, 422)
        with patch.object(api, 'MAX_BYTES', 10):
            self.assertEqual(self.post(image()).status_code, 413)
            self.assertEqual(self.post(iter([b'a'*8, b'b'*8])).status_code, 413)
        self.assertEqual(self.post(image()).status_code, 200)

    def test_reject_incomplete_corrupt_and_transparent_png(self):
        raw = image()
        corrupt = bytearray(raw)
        corrupt[-16] ^= 1  # IDAT CRC
        hidden = io.BytesIO()
        Image.new('RGB', (640, 640), 'pink').save(hidden, 'PNG', transparency=(255, 192, 203))
        for invalid in (raw[:-20], raw[:-1], bytes(corrupt), raw + raw, hidden.getvalue()):
            self.assertEqual(self.post(invalid).status_code, 422)
        self.assertEqual(self.post(raw).status_code, 200)

    def test_bad_hash_or_contract_not_ready(self):
        path = self.root / 'trained.json'
        receipt = json.loads(path.read_bytes())
        for bad in [dict(receipt, sha256='0'*64), dict(receipt, plan=dict(receipt['plan'], classes=[]))]:
            path.write_text(json.dumps(bad))
            with TestClient(api.create_app(lambda: Engine(self.root, 'ort-cpu'))) as client:
                self.assertEqual(client.get('/healthz').status_code, 200)
                ready = client.get('/readyz')
                self.assertEqual(ready.status_code, 503)
                self.assertEqual(ready.json()['reason'], 'startup_failed')
                self.assertEqual(client.get('/v1/model').status_code, 503)
                self.assertEqual(client.post('/v1/detect', headers=HEADERS, content=image()).status_code, 503)

    def test_runtime_failure_closes_gate(self):
        with patch.object(self.engine.model, 'forward', side_effect=RuntimeError('private')):
            response = self.post(image())
            self.assertEqual(response.status_code, 503)
            self.assertNotIn('private', response.text)
        ready = self.client.get('/readyz')
        self.assertEqual(ready.status_code, 503)
        self.assertEqual(ready.json(), {'detail': 'model_unavailable', 'reason': 'inference_failed'})
        self.assertEqual(self.post(image()).status_code, 503)


class BackpressureTests(unittest.IsolatedAsyncioTestCase):
    async def test_cancel_during_upload_releases_capacity(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        graph(root)
        app = api.create_app(lambda: Engine(root, 'ort-cpu'))
        entered = asyncio.Event()

        async def stalled():
            yield b'partial'
            entered.set()
            await asyncio.Event().wait()

        async with app.router.lifespan_context(app), httpx.AsyncClient(
                transport=httpx.ASGITransport(app=app), base_url='http://test') as client:
            task = asyncio.create_task(client.post('/v1/detect', headers=HEADERS, content=stalled()))
            await asyncio.wait_for(entered.wait(), 2)
            self.assertTrue((await client.get('/readyz')).json()['busy'])
            task.cancel()
            with self.assertRaises(asyncio.CancelledError):
                await task
            self.assertFalse((await client.get('/readyz')).json()['busy'])
            self.assertEqual((await client.post('/v1/detect', headers=HEADERS, content=image())).status_code, 200)

    async def test_disconnected_request_does_not_release_running_model(self):
        entered, finish = threading.Event(), threading.Event()

        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        graph(root)

        class Blocked(Engine):
            def predict(self, *args):
                entered.set()
                finish.wait(3)
                return super().predict(*args)

        app = api.create_app(lambda: Blocked(root, 'ort-cpu'))
        async with app.router.lifespan_context(app), httpx.AsyncClient(
                transport=httpx.ASGITransport(app=app), base_url='http://test') as client:
            async def submit():
                return await client.post('/v1/detect', headers=HEADERS, content=image())

            task = asyncio.create_task(submit())
            try:
                self.assertTrue(await asyncio.to_thread(entered.wait, 2))
                task.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await task
                self.assertTrue((await client.get('/readyz')).json()['busy'])
                self.assertEqual((await submit()).status_code, 429)
            finally:
                finish.set()
            async with asyncio.timeout(2):
                while (await client.get('/readyz')).json()['busy']:
                    await asyncio.sleep(.005)
            self.assertEqual((await submit()).status_code, 200)
