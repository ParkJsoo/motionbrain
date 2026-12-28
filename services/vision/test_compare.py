import unittest

import httpx

from services.vision.compare import compare, request, summarize


class ComparisonTests(unittest.TestCase):
    def test_disagreement_and_missing(self):
        first = dict(label='pink_pillar', xywh=[0, 0, 10, 10], score=.99)
        other = dict(first, label='gripper')
        a = dict(boxes=[first, other], pillar=first, pillarSource='yolo', cropSha256='same',
                 timingMs={'http': 20, 'inference': 8})
        b = dict(a, boxes=[other, dict(first, score=.98)])
        self.assertTrue(compare(a, b)['boxesAgree'])
        self.assertAlmostEqual(compare(a, b)['scoreDelta'], .01)
        c = dict(a, boxes=[dict(first, xywh=[5, 0, 10, 10])], pillar=None, pillarSource='missing')
        counts = compare(a, c)
        self.assertFalse(counts['boxesAgree'])
        self.assertFalse(counts['pillarAgrees'])
        self.assertEqual((counts['cpuUnmatched'], counts['coremlUnmatched']), (2, 1))
        self.assertEqual(summarize([a, c])['missing'], dict(pink_pillar=0, gripper=1))
        self.assertEqual(summarize([a, c])['sequentialFps'], 50)
        with self.assertRaises(ValueError):
            compare(a, dict(a, cropSha256='different'))

    def test_wrong_frame_fails_without_retry(self):
        calls = []

        def stale(req):
            calls.append(req)
            return httpx.Response(200, json={'sourceFrameId': 'previous'})

        with httpx.Client(transport=httpx.MockTransport(stale), base_url='http://test') as client:
            with self.assertRaises(ValueError):
                request(client, 'model', 'next', b'input')
        self.assertEqual(len(calls), 1)
