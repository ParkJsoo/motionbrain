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

    def test_v2_full_scale_commands_and_legacy_binding_cannot_mix(self):
        from learning.action_execution import canonical_request
        from learning.dual_view_policy import shoulder_drive_limit
        for label in ('shoulder/up', 'shoulder/down'):
            for percent in range(1, 101):
                entry = profile(label, 255)
                entry['command']['percent'] = percent
                menu = LiveApproachCatalog({label: entry})
                menu.sequence_v2 = True
                cid = menu.command_id(label, 'b'*32)
                req = canonical_request(dict(entry['command'], commandId=cid, bootId=BOOT))
                self.assertEqual(cid, 'auto-m4-255-' + 'b'*32)
                self.assertEqual(menu.review()[label]['plannedPwmMagnitude'], percent*255//100)
                if percent < 60:  # 일반 명령 범위와 기존 양안 접근 계획은 별개다.
                    with self.assertRaisesRegex(PoseRejected, 'pwm_out_of_range'):
                        menu.request(label, 200, BOOT, cid)
                    continue
                self.assertEqual(menu.request(label, 200, BOOT, cid), req)
                status = dict(motorDefaultSpeed=255)
                evidence = dict(schemaVersion='motionbrain.m4_preflight.v1', verified=True, request=req,
                                fullStatusReceipt=dict(status=200, json=dict(shoulderAngle=status)))
                menu.validate_preflight_output(req, evidence)
                self.assertEqual(shoulder_drive_limit(req, evidence), percent*255//100)
                status['motorDefaultSpeed'] = 204
                with self.assertRaises(ValueError):
                    menu.validate_preflight_output(req, evidence)
                with self.assertRaises(ValueError):
                    menu.validate(dict(req, commandId='auto-m4-204-' + 'b'*32))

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


class VisualDescentTest(unittest.TestCase):
    label = 'shoulder/down'

    def setUp(self):
        self.entry = profile(self.label, 204, 1500)
        self.entry['command'].update(percent=75, targetDegrees=214.5)
        self.menu = LiveApproachCatalog({self.label: self.entry, 'wrist/up': profile('wrist/up', 178, 1200)})
        self.menu.sequence_v2 = True
        self.menu.timings = {self.label: dict(visualServo=True, maxStartDeltaDeg=1.)}
        self.cid = self.menu.command_id(self.label, '01234567' + 'b'*24)

    def request(self, angle):
        return self.menu.request(self.label, angle, BOOT, self.cid)

    def test_old_and_new_servo_plans_keep_pwm_without_rebinding_defaults(self):
        from learning.action_execution import canonical_request, SEQUENCE_V2
        from learning.joint_timing import check_joint_timing, VISUAL_SERVO, servo_profiles
        plan = dict(controllerProfile=SEQUENCE_V2, responsePolicy={}, maxActions=1, jointTiming=VISUAL_SERVO)
        self.assertEqual(servo_profiles()[self.label]['motorDefaultSpeed'], 255)
        for speed, percent, other in [(255, 60, 75), (204, 75, 60)]:
            profiles = servo_profiles(speed=speed)
            menu = LiveApproachCatalog(profiles)
            menu.sequence_v2 = True
            menu.timings = check_joint_timing(plan, profiles)
            cid = menu.command_id(self.label, 'b'*32)
            self.assertEqual(cid, f'auto-m4-{speed}-d3e970a1' + 'b'*24)
            req = menu.request(self.label, 217.7, BOOT, cid)
            self.assertEqual((req['percent'], menu.review()[self.label]['plannedPwmMagnitude']), (percent, 153))
            with self.assertRaises(ValueError):
                canonical_request(dict(req, percent=other))
            profiles[self.label]['command']['percent'] = other
            with self.assertRaisesRegex(ValueError, 'visual_servo_profile_mismatch'):
                check_joint_timing(plan, profiles)

    def test_grid_limits_and_measured_start_envelope(self):
        self.assertEqual(self.cid, 'auto-m4-204-d3e970a1'+'b'*24)
        for i in range(33):
            target = 214.5+i/8
            self.assertEqual(self.request(target+.8)['targetDegrees'], target)
        for angle, target in ((215., 214.5), (217.7, 216.875), (219.19, 218.375), (219.5, 218.5)):
            self.assertEqual(self.request(angle)['targetDegrees'], target)
        self.assertEqual(self.menu.profiles[self.label][0], self.entry['command'])
        for angle in (True, None, float('nan'), 214.5, 214.99, 219.51):
            self.assertNotIn(self.label, self.menu.eligible_at(angle))
            with self.assertRaises(PoseRejected):
                self.request(angle)
        self.menu.profiles[self.label] = (self.entry['command'], 216., 218.)
        for angle in (215.9, 218.1):
            with self.assertRaisesRegex(PoseRejected, 'outside_demonstrated_start_pose'):
                self.request(angle)

    def test_fixed_target_until_next_proposal_and_both_preflight_reads(self):
        request = self.request(217.70)
        saved = deepcopy(request)
        for angle in (217.4, 217.8, 217.875):
            self.assertNotEqual(self.request(angle), request)
            self.assertEqual(self.menu.request_at_pose(self.label, angle, BOOT, self.cid, request), request)
        for angle in (216., 216.875, 217.36, 217.88):
            with self.assertRaises(PoseRejected):
                self.menu.request_at_pose(self.label, angle, BOOT, self.cid, request)
        for boot, cid in (('d'*32, self.cid), (BOOT, self.cid[:-1]+'c')):
            with self.assertRaises(PoseRejected):
                self.menu.request_at_pose(self.label, 217.7, boot, cid, request)
        full, compact = dict(motorDefaultSpeed=204, angleDeg=217.8), dict(angleDeg=217.4)
        evidence = dict(schemaVersion='motionbrain.m4_preflight.v1', verified=True, request=request,
                        fullStatusReceipt=dict(status=200, json=dict(shoulderAngle=full)),
                        collectionStatusReceipt=dict(status=200, json=dict(shoulderAngle=compact)))
        self.menu.validate_preflight_output(request, evidence)
        for sample in (full, compact):
            for angle in (216., 217.36, 217.88, None):
                with patch.dict(sample, angleDeg=angle), self.assertRaises(PoseRejected):
                    self.menu.validate_preflight_output(request, evidence)
        self.assertEqual(request, saved)

    def test_dynamic_and_fixed_ids_never_cross_profiles(self):
        request = self.request(215.)
        legacy = LiveApproachCatalog({self.label: self.entry})
        legacy.sequence_v2 = True
        old_id = legacy.command_id(self.label, 'b'*32)
        for nonce in ('b'*31, 'b'*33, 'G'*8+'a'*24):
            with self.assertRaises(ValueError):
                self.menu.command_id(self.label, nonce)
        with self.assertRaises(PoseRejected):
            legacy.command_id(self.label, 'd3e970a1'+'a'*24)
        with self.assertRaises(PoseRejected):
            legacy.validate(request)
        legacy_request = legacy.request(self.label, 215., BOOT, old_id)
        self.assertEqual(legacy.request_at_pose(self.label, 215., BOOT, old_id, legacy_request), legacy_request)
        for change in (dict(commandId=old_id), dict(commandId=self.cid[:-1]), dict(commandId=self.cid+'a'),
                       dict(commandId=self.cid[:-1]+'G'), dict(targetDegrees=214.375), dict(targetDegrees=218.625),
                       dict(targetDegrees=215.0625), dict(durationMs=1400), dict(percent=76)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.menu.validate(dict(request, **change))
        wrist_id = self.menu.command_id('wrist/up', 'c'*32)
        wrist = self.menu.request('wrist/up', 217., BOOT, wrist_id)
        self.assertEqual(self.menu.request_at_pose('wrist/up', 217., BOOT, wrist_id, wrist), wrist)

    def test_servo_requires_exact_approved_profile(self):
        request = self.request(216.)
        for change in (dict(visualServo=1), dict(maxStartDeltaDeg=1.1), dict(maxStartDeltaDeg=True),
                       dict(nextTargetDegrees=216.125)):
            with patch.dict(self.menu.timings[self.label], change), self.assertRaises(PoseRejected):
                self.menu.validate(request)
        for attr, value in (('sequence_v2', False), ('sequence_mode', True), ('default_speed', 205)):
            with patch.object(self.menu, attr, value), self.assertRaises(PoseRejected):
                self.menu.validate(request)
        for change in (dict(targetDegrees=215.), dict(durationMs=1200), dict(percent=80)):
            with patch.dict(self.menu.profiles[self.label][0], change), self.assertRaises(PoseRejected):
                self.menu.validate(request)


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

    def test_legacy_mixed_plan_cannot_move_another_axis_before_incompatible_shoulder(self):
        shoulder = profile('shoulder/up', 255)
        shoulder['command']['percent'] = 60
        self.plan['profiles'] = {'wrist/up': profile('wrist/up', 178), 'shoulder/up': shoulder}
        self.bind()
        for name in ('dual_view_timer_v1', SEQUENCE_PROFILE):
            self.plan['controllerProfile'] = name
            with self.assertRaisesRegex(ValueError, 'legacy_shoulder_percent_unavailable'):
                self.check('--execute')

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
