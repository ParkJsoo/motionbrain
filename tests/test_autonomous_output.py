"""다섯 축의 양안 자율 명령을 저장 모델과 모의 제어기로 대조한다."""
from contextlib import closing, redirect_stdout
from copy import deepcopy
import hashlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from learning.action_execution import BoundedActionExecutor, SEQUENCE_PROFILE
from learning.attended_collection_profile import ATTENDED_60_1000, validate_command
from learning.autonomous_output import LiveApproachCatalog
from learning.dual_view_policy import ACTIONS, PoseRejected
from learning.open_side_approach import LEGACY_SIDE_VIEW
from learning.wrist_response_measurement import ELBOW_COMMAND
from tests.test_action_execution import FakeClock, FakePort
from tests.test_relative_response_policy import artifact
from tools import run_dual_view_policy as runner


BOOT = 'a'*32


def profile(label, magnitude=153, ms=1000):
    motor, sign = ACTIONS[label]
    if motor == 4:
        return dict(command=dict(kind='shoulder', motor=4, pwm=0, percent=100,
                                 targetDegrees=200+sign*4, durationMs=ms), motorDefaultSpeed=magnitude)
    return dict(command=dict(kind='pulse', motor=motor, pwm=sign*magnitude,
                             percent=0, targetDegrees=0, durationMs=ms))


class OutputLimitsTest(unittest.TestCase):
    def test_all_directions_at_both_limits_keep_sign_pose_and_closure_stop(self):
        self.assertEqual(len(ACTIONS), 10)
        for label in ACTIONS:
            joint, direction = label.split('/')
            for percent, pwm, ms in ((60, 153, 1000), (70, 178, 1200), (100, 255, 1500)):
                with self.subTest(label=label, pwm=pwm):
                    entry = profile(label, pwm, ms)
                    menu = LiveApproachCatalog({label: entry})
                    check = menu.review()[label]
                    self.assertEqual((check['plannedPwmMagnitude'], check['violations']), (pwm, []))
                    if joint != 'shoulder':
                        manual = validate_command(ATTENDED_60_1000, dict(
                            joint=joint, direction=direction, percent=percent, durationMs=ms))
                        self.assertEqual(manual['expectedPwm'], entry['command']['pwm'])
                    if label == 'gripper/close':
                        with self.assertRaisesRegex(PoseRejected, 'return_path_unavailable'):
                            menu.request(label, 200, BOOT, 'id')
                    else:
                        cid = menu.command_id(label, 'b'*32)
                        self.assertEqual(menu.request(label, 200, BOOT, cid),
                                         dict(entry['command'], bootId=BOOT, commandId=cid))

    def test_rejects_either_violation_on_every_axis(self):
        for label in ACTIONS:
            for pwm, ms, reason in ((152, 1000, 'pwm'), (153, 999, 'duration'), (255, 1501, 'duration')):
                with self.subTest(label=label, pwm=pwm, ms=ms):
                    entry = profile(label, pwm, ms)
                    menu = LiveApproachCatalog({label: entry})
                    self.assertEqual(menu.review()[label]['violations'], ['autonomous_'+reason+'_out_of_range'])
                    with self.assertRaises(PoseRejected):
                        menu.validate(dict(entry['command'], bootId=BOOT, commandId='forged'))

    def test_m4_uses_scaled_limit_not_percent_or_raw_default(self):
        for label in ('shoulder/up', 'shoulder/down'):
            for speed in (None, True, 100, 203, 204, 255, 256):
                entry = profile(label, speed)
                entry['command']['percent'] = 75
                menu = LiveApproachCatalog({label: entry})
                if speed in (204, 255):
                    cid = menu.command_id(label, 'b'*32)
                    self.assertEqual(cid, f'auto-m4-{speed}-' + 'b'*32)
                    request = menu.request(label, 200, BOOT, cid)
                    for invalid in ('test', 'auto-m4-205-'+'b'*32):
                        with self.assertRaisesRegex(PoseRejected, 'shoulder_speed_binding_required'):
                            menu.request(label, 200, BOOT, invalid)
                    self.assertEqual(menu.review()[label]['plannedPwmMagnitude'], speed*75//100)
                    with self.assertRaisesRegex(PoseRejected, 'direction_mismatch'):
                        menu.request(label, request['targetDegrees'], BOOT, 'test')
                else:
                    with self.assertRaises(PoseRejected):
                        menu.request(label, 200, BOOT, 'test')

    def test_m4_uses_fresh_exact_speed_even_with_same_integer_pwm(self):
        label = 'shoulder/down'
        entry = profile(label, 204)
        entry['command']['percent'] = 75
        menu = LiveApproachCatalog({label: entry})
        for speed in (None, 204, 205):
            with self.subTest(speed=speed), tempfile.TemporaryDirectory() as tmp:
                clock = FakeClock()
                port = FakePort(clock)
                cid = menu.command_id(label, 'b'*32)
                req = menu.request(label, 200, BOOT, cid)
                if speed:
                    port.m4_preflight_evidence = dict(schemaVersion='motionbrain.m4_preflight.v1',
                        request=req, verified=True, fullStatusReceipt=dict(status=200, json=dict(
                            shoulderAngle=dict(motorDefaultSpeed=speed))))
                with closing(BoundedActionExecutor(Path(tmp)/'db', port, menu, clock=clock)) as core:
                    core.propose(req)
                    guard = Mock(side_effect=ValueError('stop before mock submission'))
                    result = core.confirm(cid, confirmed_request=req, dispatch_guard=guard)
                    self.assertEqual(guard.call_count, int(speed == 204))
                    self.assertEqual(result['executionState'], 'not_sent')
                    self.assertFalse(result['dispatchAttempted'])
                    self.assertFalse(port.posts or port.cancels)

    def test_sequence_v1_incompatible_elbow_cannot_be_fixed_by_relabeling(self):
        plan = dict(controllerProfile=SEQUENCE_PROFILE, poseAwareCandidates=True,
                    asyncActionLookup=True, responsePolicy={})
        label = 'elbow/down'
        menu = runner.live_catalog(plan, {label: profile(label, 178)})
        with self.assertRaisesRegex(PoseRejected, 'sequence_v1_elbow_down_incompatible'):
            menu.request(label, 200, BOOT, 'seq-m3-'+'b'*32)
        valid = 'base/left'
        menu = runner.live_catalog(plan, {valid: profile(valid)})
        self.assertEqual(menu.request(valid, 200, BOOT, 'test')['pwm'], 153)


class PlanTest(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.model = self.root/'model.json'
        self.file = self.root/'plan.json'
        self.plan = dict(profiles={}, helper=__file__, helperSha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                         external=dict(viewConfigurationId=LEGACY_SIDE_VIEW), maxAge=.69, maxSkew=.69,
                         maxActions=1, seconds=10, responsePolicy=dict(artifact=str(self.model)))
        self.enterContext(patch.object(runner, 'capture_parent', side_effect=AssertionError))
        self.enterContext(patch.object(runner, 'BoundedActionHTTP', side_effect=AssertionError))
        self.enterContext(patch.object(runner, 'BoundedActionExecutor', side_effect=AssertionError))

    def bind(self):
        data = artifact()
        for label, entry in self.plan['profiles'].items():
            data['responses'][label].update(entry)
        self.model.write_text(json.dumps(data))
        self.plan['responsePolicy']['sha256'] = hashlib.sha256(self.model.read_bytes()).hexdigest()

    def check(self, *options):
        self.file.write_text(json.dumps(self.plan))
        with redirect_stdout(io.StringIO()) as output:
            code = runner.main(['--plan', str(self.file), *options])
        return code, json.loads(output.getvalue())

    def test_mixed_plan_stops_before_capture_and_never_substitutes(self):
        self.plan['profiles'] = {'elbow/down': profile('elbow/down', 95, 550),
                                 'wrist/up': profile('wrist/up', 178)}
        self.bind()
        before = deepcopy(self.plan)
        for flags in ((), ('--execute',)):
            code, report = self.check(*flags)
            self.assertEqual((code, report['commissioned']), (1, []))
            self.assertFalse(report['autonomousOutput']['compatible'])
            self.assertEqual(self.plan, before)
        self.assertFalse(report['autonomousOutput']['directions']['shoulder/down']['registered'])
        self.plan['profiles']['elbow/down'] = profile('elbow/down', 178)
        with self.assertRaisesRegex(ValueError, 'response_profile_mismatch'):
            self.check()
        self.bind()
        code, report = self.check()
        self.assertEqual((code, report['commissioned']), (0, ['elbow/down', 'wrist/up']))

    def test_m4_speed_must_be_bound_to_response_model(self):
        self.plan['profiles'] = {'shoulder/up': profile('shoulder/up', 200)}
        self.bind()
        self.assertEqual(self.check()[0], 0)
        self.plan['profiles']['shoulder/up']['motorDefaultSpeed'] = 201
        with self.assertRaisesRegex(ValueError, 'response_shoulder_speed_mismatch'):
            self.check()

    def test_measurement_exception_needs_explicit_mode_and_exact_command(self):
        self.plan.update(profiles={'elbow/down': profile('elbow/down', 95, 550)},
                         elbowResponseMeasurement=ELBOW_COMMAND.copy(), useDevicePoseLimits=True,
                         ackAlignedGripperCapture=True, asyncActionLookup=True, refreshExpiredDispatch=True)
        self.bind()
        with self.assertRaisesRegex(ValueError, 'requires_explicit_mode'):
            self.check()
        code, report = self.check('--measure-elbow-response')
        self.assertEqual(code, 0)
        self.assertIsNone(report['autonomousOutput'])
        self.plan['elbowResponseMeasurement']['durationMs'] += 1
        with self.assertRaisesRegex(ValueError, 'invalid_elbow_response_measurement_plan'):
            self.check('--measure-elbow-response')
