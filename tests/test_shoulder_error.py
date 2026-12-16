import copy
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from learning.shoulder_error import matrix, read_leg, return_errors, train
from learning.shoulder_route_data import audit_leg
from tests.test_shoulder_route_data import entry, leg
from tools.train_shoulder_error import collect


class ShoulderErrorTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        before, result, after = leg(entry(), 217.25)
        after['state']['shoulderAngle']['angleDeg'] = 217.65
        result.update(startPoseChecks=[dict(shoulderDeg=218., offConfirmedAt=9.98)],
                      offConfirmedAt=9., selectionRole='supervised_empty_m4_calibration',
                      trainingEligible=False)
        action = result['action']
        action['startHostBounds'].update(earliest=10., latest=10.01)
        action['outputOffHostBounds'].update(earliest=10., latest=11.1)
        for snap in (before, after):
            snap['state'].update(schemaVersion='collection.v1', outputProof=dict(
                schemaVersion='driver_cursor.v1', bootId='a'*32, sequenceBefore=snap['cursor'],
                sequenceAfter=snap['cursor'], stable=True))
        self.leg = before, result, after
        session = 'b'*32
        self.capture = self.root/'captures'/session
        self.capture.mkdir(parents=True)
        clock = dict(sourceEarliest=9.8, sourceLatest=9.85, availableAt=9.88)
        vote = dict(decidedAt=9.90, candidateVerifiedOffAt=9., frameId=session+':1', nearFrameId='near:1', extClock=clock, nearClock=clock,
                    features=dict(sx=1, sy=2, nx=3, ny=4, gap=100))
        self.measure = dict(actionResult=result, request=action['request'], direction='down',
                            admission=dict(acceptedAt=9.99, pairs=[dict(vote, session=session)]),
                            postSensorStart=dict(shoulderDeg=217.7, offConfirmedAt=12.),
                            postSensorEnd=dict(shoulderDeg=217.65, offConfirmedAt=15.))
        plan = dict(controllerBootId='a'*32, controllerProfile=before['cap']['profile'],
                    maxActions=1, scene={}, external={}, gripperBootId='near')
        for name, obj in [('before',before), ('after',after), ('measurement',self.measure), ('plan',plan)]:
            (self.root/(name+'.json')).write_text(json.dumps(obj))
        digest = hashlib.sha256((self.root/'plan.json').read_bytes()).hexdigest()
        (self.root/'seal.json').write_text(json.dumps(dict(planSha256=digest)))
        (self.capture/'actions.jsonl').write_text(json.dumps(result))
        (self.capture/'decisions.jsonl').write_text(json.dumps(vote))

    def test_short_move_preserved_without_approving_return(self):
        with self.assertRaisesRegex(ValueError, 'motion_unverified'):
            audit_leg(*self.leg)
        row = read_leg(self.root)
        self.assertAlmostEqual(row['targets']['deltaDeg'], -.35)
        self.assertAlmostEqual(row['targets']['errorDeg'], .4)
        self.assertFalse(row['controlEligible'])
        self.assertFalse(row['sourceTrainingEligible'])
        before = matrix([row], 'poseView')
        row['targets']['endDeg'] = 999
        self.assertTrue((before == matrix([row], 'poseView')).all())

    def test_rejects_changed_sources_and_late_pose(self):
        self.measure['admission']['acceptedAt'] = 10.1
        (self.root/'measurement.json').write_text(json.dumps(self.measure))
        with self.assertRaisesRegex(ValueError, 'pose_time'):
            read_leg(self.root)
        (self.capture/'actions.jsonl').write_text('{}')
        data = collect([self.root])
        self.assertEqual(data['rows'], [])
        self.assertIn('capture_action_changed', data['excluded'][0]['reason'])

    def test_rejects_late_frame(self):
        vote = self.measure['admission']['pairs'][-1]
        vote['decidedAt'] = 10.2
        (self.root/'measurement.json').write_text(json.dumps(self.measure))
        (self.capture/'decisions.jsonl').write_text(json.dumps(vote))
        with self.assertRaisesRegex(ValueError, 'invalid_start_view'):
            read_leg(self.root)

    def test_cursor_and_plan(self):
        after = self.leg[-1]
        after['state']['outputProof']['stable'] = False
        (self.root/'after.json').write_text(json.dumps(after))
        self.assertIn('cursor', collect([self.root])['excluded'][0]['reason'])
        (self.root/'plan.json').write_text('{}')
        with self.assertRaisesRegex(ValueError, 'plan_changed'):
            read_leg(self.root)

    def test_return_error_distinct_from_target_error(self):
        down = read_leg(self.root)
        up = copy.deepcopy(down)
        up['inputs']['startDeg'] = 217.4
        up['inputs']['command']['targetDegrees'] = 218.2
        up['targets']['endDeg'] = 218.1
        down.update(ordinal=2, commandId='down', outputWindow=[8,14])
        result, = return_errors([down, up])
        self.assertAlmostEqual(result['returnErrorDeg'], .25)
        self.assertAlmostEqual(result['driftBeforeReturnDeg'], -.1)
        down['outputWindow'][0] += 1
        self.assertEqual(return_errors([up,down]), [])

    def test_distinct_boot_evaluation_and_duplicates(self):
        row = read_leg(self.root)
        self.assertIsNone(train([row])['heldOutBootMAE'])
        with self.assertRaisesRegex(ValueError, 'duplicate_command'):
            train([row, row])
        other = copy.deepcopy(row)
        other['bootId'] = 'd'*32
        other['targets']['errorDeg'] = .1
        result = train([row,other])
        self.assertEqual(result['evaluationRows'], 2)
        self.assertAlmostEqual(result['heldOutBootMAE']['poseView'], .3)
        other['context']['scene'] = dict(object='changed')
        with self.assertRaisesRegex(ValueError, 'mixed_contract'):
            train([row,other])
