"""가상 시계에서 M3 제어기·타이머·드라이버 기록을 호스트와 대조한다."""
from copy import deepcopy
import unittest
from unittest.mock import Mock
from urllib.parse import parse_qs

from learning.action_execution import (M3_OUTPUT_PROFILE, M3_RETURN_PROFILE, M3_SAMPLE_PROFILE,
                                       canonical_request, checked_record, selected_output_window, selected_outputs)
from learning.action_port import BoundedActionHTTP
from learning.device_adapter import DeviceReadError
from tests.test_action_port import status as armed_status
from tests.test_bounded_service_native import NativeServiceFixture


PROFILES = {M3_OUTPUT_PROFILE: ("measure-m3-", 1), M3_RETURN_PROFILE: ("return-m3-", -1),
            M3_SAMPLE_PROFILE: ("sample-m3-", 1)}


def request(boot, profile):
    prefix, sign = PROFILES[profile]
    return dict(bootId=boot, commandId=prefix + boot, kind="pulse", pwm=sign*178, motor=3,
                durationMs=1200, percent=0, targetDegrees=0)


class MeasurementCases:
    def check_record(self, case, state="completed", reason="m3_stop_window", elapsed=1100):
        status, record, output = self.run_case("output-" + case, enabled=self.variant)
        self.assertEqual(status["profile"], self.profile)
        self.assertTrue(status["enabled"])
        for field in ("wristSetupWindow", "shoulderCalibrationCutoffMs", "shoulderSpeedBinding"):
            self.assertNotIn(field, status)
        self.assertEqual((status["recordCapacity"], status["recordCount"], status["m3CutoffMs"]), (1, 1, 1100))
        self.assertIs(status["stopOverrun"], elapsed > 1200)
        self.assertIs(status["active"], state == "outcome_unknown")
        req = request(status["bootId"], self.profile)
        self.assertEqual(record["commandId"], req["commandId"])
        self.assertEqual((record["bootId"], output["bootId"]), (status["bootId"], status["bootId"]))
        self.assertEqual((record["state"], record["reason"], record["elapsedMs"]), (state, reason, elapsed))
        self.assertEqual(record["overrunMs"], max(0, elapsed - 1200))
        self.assertEqual((record["motor"], record["requestedPwm"], record["durationMs"]), (3, self.sign*178, 1200))
        self.assertTrue(record["outputOff"])
        self.assertIsNone(record["taskSuccess"])
        self.assertIsNone(record["visuallySettled"])
        self.assertEqual((output["evidence"], output["dropped"]), ("driver_write", 0))
        entries = output["entries"]
        verified = checked_record(record, req)
        self.assertEqual(verified["state"], state)
        if case == "extra-write":
            with self.assertRaises(ValueError):
                selected_output_window(output, verified, 5, 0)
        else:
            window = selected_output_window(output, verified, 5, 0)
            self.assertEqual(window["entries"], entries[5:])
            baseline = dict(output, entries=entries[:5], verifiedOffSequence=5)
            self.assertEqual(selected_outputs(output, verified, baseline, allow_rolled_history=True), window)
        self.assertEqual([e["sequence"] for e in entries], list(range(1, len(entries) + 1)))
        for records, ordinal in ((entries[:5], 0), (entries[-5:], 1)):
            self.assertEqual([(e["motor"], e["pwm"], e["reason"], e["actionOrdinal"]) for e in records],
                             [(m, 0, "forced_off", ordinal) for m in range(1, 6)])
        writes = entries[5:]
        self.assertEqual({e["actionOrdinal"] for e in writes}, {1})
        for e in writes:
            e["offset"] = (e["atMs"] - record["startedAtMs"]) % 2**32
        offsets = [e["offset"] for e in writes]
        self.assertEqual(offsets, sorted(offsets))
        self.assertLessEqual(offsets[-1], elapsed)
        drive = [e for e in writes if e["pwm"]]
        self.assertTrue(all(e["motor"] == 3 and e["reason"] == "driver_write"
                            and 0 < self.sign*e["pwm"] <= 178 and e["offset"] < 1100 for e in drive))
        if state == "completed":
            self.assertEqual(len(writes), 24)
            self.assertEqual([self.sign*e["pwm"] for e in writes[:18]], [*range(10, 171, 10), 178])
            cut = writes[18]
            self.assertEqual((cut["motor"], cut["pwm"], cut["reason"], cut["offset"]), (3, 0, "forced_off", 1100))
        return writes

    def test_host_rejects_relabelled_requests_and_false_completions(self):
        cap, rec, output = self.run_case("output-normal", enabled=self.variant)
        req = request(cap["bootId"], self.profile)
        self.assertEqual(canonical_request(req), req)
        for profile in PROFILES.keys() - {self.profile}:
            with self.subTest(profile=profile), self.assertRaises(ValueError):
                checked_record(rec, request(cap["bootId"], profile))
        other = request(cap["bootId"], M3_RETURN_PROFILE if self.sign > 0 else M3_OUTPUT_PROFILE)
        relabelled = dict(rec, commandId=other['commandId'], requestedPwm=other['pwm'])
        with self.assertRaisesRegex(ValueError, 'unverified_m3_window_outputs'):
            selected_output_window(output, relabelled, 5, 0)
        for edits in (dict(commandId=request("0"*32, self.profile)["commandId"]), dict(commandId=req["commandId"] + "0"),
                      dict(commandId=other["commandId"]), dict(motor=2), dict(pwm=-self.sign*178),
                      dict(pwm=self.sign*177), dict(pwm=self.sign*179), dict(durationMs=1199),
                      dict(durationMs=1201), dict(extra=1), dict(percent=70), dict(targetDegrees=1)):
            with self.subTest(edits=edits), self.assertRaises(ValueError):
                canonical_request(dict(req, **edits))
        for edits in (dict(ordinal=2), dict(targetReached=True), dict(taskSuccess=True), dict(outputOff=False),
                      dict(endedAtMs=2099, elapsedMs=1099), dict(endedAtMs=2201, elapsedMs=1201, overrunMs=1),
                      dict(endedAtMs=2200, elapsedMs=1200, reason="duration_elapsed")):
            with self.subTest(edits=edits), self.assertRaises(ValueError):
                checked_record(dict(rec, **edits), req)
        for case in ("miss", "late-cut", "cancel"):
            with self.subTest(case=case):
                _, other, log = self.run_case("output-" + case, enabled=self.variant)
                forged = dict(other, state="completed", reason="m3_stop_window")
                with self.assertRaises(ValueError):
                    selected_output_window(log, forged, 5, 0)
        for idx, edits in ((0, dict(motor=True)), (4, dict(atMs=1001)), (5, dict(pwm=-self.sign*10)), (6, dict(atMs=1049)),
                           (20, dict(sequence=24)), (22, dict(pwm=self.sign*179)), (23, dict(atMs=2099)),
                           (24, dict(motor=3)), (28, dict(reason="driver_write"))):
            bad = deepcopy(output)
            bad["entries"][idx].update(edits)
            with self.subTest(idx=idx), self.assertRaises(ValueError):
                selected_output_window(bad, rec, 5, 0)
        for index in (0, 9, 22, 23, 28):
            bad = deepcopy(output)
            del bad["entries"][index]
            for seq, item in enumerate(bad["entries"], 1):
                item["sequence"] = seq
            with self.subTest(index=index), self.assertRaises(ValueError):
                selected_output_window(bad, rec, 5, 0)
        baseline = dict(output, entries=deepcopy(output["entries"][:5]), verifiedOffSequence=5)
        baseline["entries"][0]["atMs"] += 1
        with self.assertRaises(ValueError):
            selected_outputs(output, rec, baseline, allow_rolled_history=True)

    def test_host_preflight_binds_profile_id_and_original_five_offs(self):
        capability, _, output = self.run_case("output-normal", enabled=self.variant)
        req = request(capability["bootId"], self.profile)
        original = dict(capability, recordCount=0)
        baseline = dict(output, entries=output["entries"][:5])
        port = BoundedActionHTTP("http://offline.invalid", writes_enabled=True,
                                 token_provider=lambda: "fixture", allow_rolled_history=True)
        port.reader = Mock()
        port.reader.status.return_value = armed_status()
        port.reader.capability.return_value = original
        port.reader.outputs.return_value = baseline
        from tests.test_m3_maintenance import _status
        collection = dict(_status(req["bootId"], 5, 2000), state="ARMED")
        port.transport.get = Mock(return_value=({"status": 200, "json": collection}, None))
        port.opener.open = Mock(side_effect=AssertionError("no network or POST expected"))
        with self.assertRaises(DeviceReadError):
            port.preflight(req)
        port.required_profile = self.profile
        for profile in PROFILES.keys() - {self.profile}:
            with self.subTest(profile=profile), self.assertRaises(DeviceReadError):
                port.preflight(request(req["bootId"], profile))
        self.assertEqual(port.preflight(req)["verifiedOffSequence"], 5)
        self.assertEqual(port.m3_preflight_status, collection)
        port._post = Mock()
        port.submit(req)
        with self.assertRaises(DeviceReadError):
            port.submit(req)
        port.cancel(req)
        submit, cancel = [call.args[0] for call in port._post.call_args_list]
        self.assertEqual((submit.selector, cancel.selector), ("/actions", "/actions/cancel"))
        self.assertEqual(parse_qs(submit.data.decode()), {k: [str(v)] for k, v in req.items()})
        self.assertEqual(parse_qs(cancel.data.decode()), {k: [req[k]] for k in ("commandId", "bootId")})
        for profile in PROFILES.keys() - {self.profile}:
            port.required_profile = profile
            port.reader.capability.return_value = dict(original, profile=profile)
            with self.subTest(profile=profile), self.assertRaises(DeviceReadError):
                port.preflight(req)
        port.required_profile = self.profile
        port.reader.capability.return_value = original
        collection["shoulderAngle"]["sensorFresh"] = False
        with self.assertRaises(DeviceReadError):
            port.preflight(req)
        collection["shoulderAngle"]["sensorFresh"] = True
        with self.assertRaises(DeviceReadError):
            port.preflight(dict(req, commandId="ordinary"))
        with self.assertRaises(DeviceReadError):
            port.submit(req)
        port.allow_rolled_history = False
        with self.assertRaises(DeviceReadError):
            port.preflight(req)
        port.allow_rolled_history = True
        for edits in (dict(profile="dual_view_timer_v1"), dict(recordCount=1), dict(recordCapacity=32),
                      dict(stopOverrun=True), dict(stopOverrun=0), dict(m3CutoffMs=1101),
                      dict(m3CutoffMs=1100.), dict(active=True), dict(bootId="0"*32)):
            port.reader.capability.return_value = dict(original, **edits)
            with self.subTest(edits=edits), self.assertRaises(DeviceReadError):
                port.preflight(req)
        port.reader.capability.return_value = original
        for edits in (dict(pwm=False), dict(motor=2), dict(actionOrdinal=1),
                      dict(atMs=-1), dict(atMs=10), dict(reason="driver_write")):
            malformed = deepcopy(baseline)
            malformed["entries"][0].update(edits)
            port.reader.outputs.return_value = malformed
            with self.subTest(edits=edits), self.assertRaises(DeviceReadError):
                port.preflight(req)
        port.reader.outputs.return_value = output
        with self.assertRaises(DeviceReadError):
            port.preflight(req)
        port.reader.outputs.return_value = baseline
        collection["outputProof"]["sequenceAfter"] = 6
        with self.assertRaises(DeviceReadError):
            port.preflight(req)
        port.opener.open.assert_not_called()

    def test_extra_off_history_and_unowned_driver_writes(self):
        for case in ("dirty", "idle-driver"):
            with self.subTest(case=case):
                status, = self.run_case("output-" + case, enabled=self.variant)
                self.assertEqual((status["active"], status["recordCount"]), (False, 0))

    def test_full_wave_one_ms_ticks_and_clock_rollover(self):
        for case in ("normal", "wrap", "cancel-due"):
            with self.subTest(case=case):
                writes = self.check_record(case)
                self.assertEqual([e["offset"] for e in writes[:18]], list(range(1, 852, 50)))

    def test_recorded_first_nine_writes_then_two_synthetic_cadences(self):
        regular = self.check_record("jitter")
        missed = self.check_record("miss", "outcome_unknown", "output_unconfirmed")
        for writes in (regular, missed):
            self.assertEqual([e["offset"] for e in writes[:9]], [27, 76, 130, 180, 232, 288, 343, 393, 475])
        self.assertEqual(regular[17]["offset"], 1015)
        self.assertEqual([(e["pwm"], e["offset"]) for e in missed if e["pwm"]][-1], (self.sign*160, 1049))

    def test_cutoff_and_stop_reserve_have_distinct_boundaries(self):
        self.assertEqual(self.check_record("peak-before")[17]["offset"], 1099)
        missed = self.check_record("peak-due", "outcome_unknown", "output_unconfirmed")
        self.assertEqual(max(self.sign*e["pwm"] for e in missed), 170)
        late = self.check_record("late-cut", "outcome_unknown", "output_unconfirmed", 1101)
        self.assertEqual(late[18]["offset"], 1101)
        self.assertEqual(self.check_record("stop-at-limit", elapsed=1200)[-1]["offset"], 1200)
        late = self.check_record("stop-late", "timed_out", "deadline_exceeded", 1201)
        self.assertEqual((late[18]["offset"], late[-1]["offset"]), (1100, 1201))
        self.check_record("extra-write", "outcome_unknown", "output_unconfirmed")

    def test_stop_cancel_safety_and_lost_control_lease(self):
        for case in ("pending", "deadman", "override", "stop", "disarm"):
            with self.subTest(case=case):
                self.check_record(case, "cancelled", "operator_override")
        self.check_record("unsafe", "cancelled", "state_changed")
        self.check_record("cancel", "cancelled", "cancelled", 1099)
        partial = self.check_record("cancel-ramp", "cancelled", "cancelled", 376)
        self.assertEqual([self.sign*e["pwm"] for e in partial if e["pwm"]], list(range(10, 81, 10)))
        writes = self.check_record("stall", "cancelled", "state_changed", 275)
        self.assertEqual(next(e["offset"] for e in writes if not e["pwm"]), 249)


class M3OutputNativeTest(MeasurementCases, NativeServiceFixture, unittest.TestCase):
    variants = ("m3_output", "sequence", "dual")
    variant, profile, sign = "m3_output", M3_OUTPUT_PROFILE, 1

    def test_original_profiles_reject_the_reserved_id(self):
        for profile in ("dual", "sequence"):
            with self.subTest(profile=profile):
                status, = self.run_case("output-wrong-profile", enabled=profile)
                self.assertFalse(status["active"])
                self.assertEqual(status["recordCount"], 0)


class M3ReturnNativeTest(MeasurementCases, NativeServiceFixture, unittest.TestCase):
    variants = ("m3_return",)
    variant, profile, sign = "m3_return", M3_RETURN_PROFILE, -1


class M3SampleNativeTest(MeasurementCases, NativeServiceFixture, unittest.TestCase):
    variants = ("m3_sample",)
    variant, profile, sign = "m3_sample", M3_SAMPLE_PROFILE, 1
