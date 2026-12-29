import copy
import multiprocessing
import time
import unittest
from unittest.mock import patch

from PIL import Image

from learning.yolo_advice import AdviceBuffer, advise
from tests.test_sequence_approach import policy, scene


def publish(buffer, frame, row):
    buffer.publish(frame, row, time.time() - time.monotonic())


class AdviceTest(unittest.TestCase):
    def setUp(self):
        self.frame = dict(frameIndex=1, frameId='s:1', pixelSha256='hash',
                          sourceEarliest=10., sourceLatest=10.01, stdoutReadAt=10.125)
        self.row = dict(mode='follow', controlEligible=False, status='processed', index=1,
                        frameId='s:1', sourceEarliest=10., stdoutReadAt=10.125,
                        delivery=dict(writtenAt=10.25, checkedAt=10.251, clockDrift=.00001),
                        readToDetectionMs=125., boxes=[
                            dict(label='pink_pillar', x=228, y=368, w=40, h=120),
                            dict(label='gripper', x=240, y=255, w=125, h=105)])
        self.vote = dict(frameId='s:1', action='wrist/down', modelAction='wrist/down',
                         eligibleActions=['wrist/down'], decidedAt=10.25, candidateVerifiedOffAt=9.,
                         features=scene(), extClock=dict(sourceEarliest=10., sourceLatest=10.01,
                                                        availableAt=10.125),
                         nearClock=dict(sourceEarliest=10., sourceLatest=10.1, availableAt=10.2))
        self.plan = dict(maxAge=.69, maxSkew=.69)
        self.model = policy()
        self.side = Image.new('RGB', (1920, 1080), 'white')

    def assess(self):
        before = copy.deepcopy(self.vote)
        result = advise(self.model, self.vote, self.frame, self.row, self.side, self.plan)
        self.assertEqual(before, self.vote)
        self.assertFalse(result['controlEligible'])
        return result

    def test_same_jaw_point_and_menu_with_remeasured_depth_at_cutoff(self):
        self.assertEqual(self.model.decide(self.vote['features'], eligible=['wrist/down'])['action'],
                         'wrist/down')
        with patch.object(self.model, 'decide', wraps=self.model.decide) as decide:
            result = self.assess()
        self.assertEqual(result['supportedAction'], 'wrist/down')
        self.assertEqual(decide.call_args.kwargs, dict(eligible=['wrist/down']))
        self.assertEqual(decide.call_args.args[0], dict(scene(), sx=2, sy=-122, sideBox=[762,642,60,180]))

    def test_dissent_cannot_replace_the_primary_vote(self):
        with patch.object(self.model, 'decide', return_value=dict(action='hold', reason='unverified')):
            result = self.assess()
        self.assertEqual(result['status'], 'disagree')
        self.assertIsNone(result['supportedAction'])

    def test_completion_without_on_time_delivery_is_not_live_support(self):
        self.row.pop('delivery')
        self.assertEqual(self.assess()['status'], 'excluded')
        result = advise(self.model, self.vote, self.frame, self.row, self.side, self.plan, historical=True)
        self.assertEqual((result['status'], result['timing']), ('support', 'completion_only'))
        for key, value in [('writtenAt',10.25001), ('writtenAt',10.249), ('checkedAt',10.52),
                           ('checkedAt',10.1), ('clockDrift',60.)]:
            self.row['delivery'] = dict(writtenAt=10.25, checkedAt=10.251, clockDrift=0.)
            self.row['delivery'][key] = value
            with self.subTest(key=key, value=value):
                self.assertEqual(self.assess()['status'], 'excluded')

    def test_missing_expired_foreign_or_late_cannot_supply_a_candidate(self):
        with patch.object(self.model, 'decide') as decide:
            for k, value in [('readToDetectionMs', 125.001), ('readToDetectionMs', -1),
                             ('readToDetectionMs', float('nan')), ('readToDetectionMs', True),
                             ('frameId', 's:0'), ('index', 2), ('sourceEarliest', 9.),
                             ('stdoutReadAt', 10.), ('mode', 'replay'), ('status', 'superseded'),
                             ('status', 'staleAfter'), ('controlEligible', True)]:
                with self.subTest(field=k, value=value), patch.dict(self.row, {k:value}):
                    self.assertEqual(self.assess()['status'], 'excluded')
            for k, value in [('action','hold'), ('modelAction','hold'), ('candidateVerifiedOffAt',10.),
                             ('activeCommandId','active'), ('closeCommandId','closed'),
                             ('decidedAt',10.51), ('decidedAt',10.7), ('eligibleActions',[])]:
                with self.subTest(field=k), patch.dict(self.vote, {k:value}):
                    self.assertEqual(self.assess()['status'], 'excluded')
            with patch.dict(self.vote['nearClock'], sourceEarliest=9.1):
                self.assertEqual(self.assess()['reason'], 'pair_not_fresh')
            self.row = None
            self.assertEqual(self.assess()['reason'], 'not_available')
            decide.assert_not_called()

    def test_no_vote_from_missing_duplicate_or_misaligned_boxes(self):
        a,b = self.row['boxes']
        with patch.object(self.model, 'decide') as decide:
            for boxes in ([a], [b], [a,a], [a,b,b], [a,dict(b,h=0)], [a,dict(b,x=-1)],
                          [dict(a,x=250),b], [dict(a,y=float('nan')),b]):
                self.row['boxes'] = boxes
                self.assertEqual(self.assess()['status'], 'excluded')
            decide.assert_not_called()

    def test_spawn_delivery_is_pixel_bound_and_never_falls_back(self):
        ctx = multiprocessing.get_context('spawn')
        buf = AdviceBuffer(ctx)
        self.assertIsNone(buf.snapshot(self.frame))
        job = ctx.Process(target=publish, args=(buf, self.frame, self.row))
        job.start()
        job.join(10)
        self.assertEqual(job.exitcode, 0)
        self.assertEqual(buf.snapshot(self.frame)['boxes'], self.row['boxes'])
        self.assertIsNone(buf.snapshot(dict(self.frame, pixelSha256='different')))
        self.assertIsNone(buf.snapshot(dict(self.frame, frameId='other:1')))
        publish(buf, dict(self.frame, frameIndex=9), dict(self.row, frameId='s:9', index=9))
        self.assertIsNone(buf.snapshot(self.frame))
