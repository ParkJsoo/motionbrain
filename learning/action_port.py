"""Default-disabled HTTP port for the experimental bounded-action API.

Only the explicit pilot CLI enables this port. Runtime credentials stay in headers and are not stored
in receipts. No redirects, proxies, retries, legacy /shoulder fallback or arm API.
"""
from __future__ import annotations

import copy
import http.client
import urllib.error
import urllib.parse
import urllib.request
from contextlib import nullcontext

from learning.action_execution import (AUTO_M4_PREFIX, M3_OUTPUT_CUTOFF_MS, M3_OUTPUT_PROFILE, M3_RETURN_PROFILE,
                                       M3_SAMPLE_PROFILE, M3_WINDOW_PROFILE, SEQUENCE_PROFILE, SEQUENCE_V2,
                                       STOP_RESERVE_MS, V2_CLOSE_IDS, V2_M4_IDS, V2_PREFIX, V2_PWM_CLOSE_PREFIX,
                                       V2_RAMP_PREFIX, V2_SERVO_IDS, canonical_request, finite, m3_measurement_profile,
                                       m3_output_initial_off, m3_window_request, m4_bound_speed, output_snapshot_cursor,
                                       sequence_approach, v2_m4_scale_matches, wrist_setup)
from learning.artifacts import _decode_json
from learning.device_adapter import DeviceReadAdapter, DeviceReadError, ReadOnlyHTTP, _NoRedirect, _object


class _ActionConnection(http.client.HTTPConnection):
    """Send small command forms in one write to the single-client controller."""

    def _send_output(self, message_body=None, encode_chunked=False):
        # Only this port's POST opener uses this class. Keep the standard
        # header builder and framing. Never fall back after a send starts.
        if type(message_body) is bytes and not encode_chunked and len(message_body) <= 1024:
            wire = b"\r\n".join((*self._buffer, b"", message_body))
            self._buffer.clear()
            self.send(wire)
            return
        super()._send_output(message_body, encode_chunked=encode_chunked)


class _ActionHandler(urllib.request.HTTPHandler):
    def http_open(self, req):
        return self.do_open(_ActionConnection, req)


class BoundedActionHTTP:
    def __init__(self, controller_url, *, token_provider=None, writes_enabled=False, timeout=1.0, clock=None,
                 camera_url=None, perception_url=None, required_profile=None, total_deadline=False,
                 allow_rolled_history=False):
        if type(writes_enabled) is not bool:
            raise ValueError("writes_enabled_must_be_boolean")
        if type(allow_rolled_history) is not bool:
            raise ValueError("allow_rolled_history_must_be_boolean")
        options = {} if clock is None else {"clock": clock}
        self.transport = ReadOnlyHTTP(controller_url=controller_url, camera_url=camera_url or controller_url,
                                      perception_url=perception_url or controller_url, timeout=timeout, **options)
        self.reader = DeviceReadAdapter(self.transport)
        self.clock, self.host_clock_id = self.transport.clock, self.transport.host_clock_id
        self.writes_enabled, self.token_provider = writes_enabled, token_provider
        self.required_profile = required_profile
        self.allow_rolled_history = allow_rolled_history
        if type(total_deadline) is not bool:
            raise ValueError("total_deadline_must_be_boolean")
        self.total_deadline = total_deadline
        self._prepared = None
        self._prepared_cancel = self._prepared_stop = None
        self.m4_preflight_evidence = None
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), _NoRedirect(), _ActionHandler())

    def preflight(self, request):
        with self._deadline(4 if self.allow_rolled_history else 3):
            return self._preflight(request)

    def _deadline(self, requests=1):
        # The live executor runs on the main thread. Bound the whole transaction,
        # including a peer that keeps a socket alive by dripping response bytes.
        from learning.controller_latency import deadline
        return deadline(self.transport.timeout*requests) if self.total_deadline else nullcontext()

    def _preflight(self, request):
        self._prepared = None
        self._prepared_stop = None
        self.m3_preflight_status = None
        self.m4_preflight_evidence = None
        r = canonical_request(request)
        if not self.writes_enabled:
            raise DeviceReadError("bounded_action_writes_disabled")
        # Resolve credentials before all freshness gates; no user callback may
        # delay submission after the executor's final dispatch guard.
        token = self._token()
        prepared = self._request("/actions", r, token)
        prepared_cancel = self._request("/actions/cancel", {k:r[k] for k in ("bootId", "commandId")}, token)
        capability = self.reader.capability()
        if r['commandId'].startswith(V2_PWM_CLOSE_PREFIX) and capability.get('graspPwm') != 'c105e0ff':
            raise DeviceReadError('grasp_pwm_unavailable')
        if (r['commandId'].startswith(V2_PREFIX) and
                (abs(r['pwm']) < 153 or r['commandId'].startswith(V2_PWM_CLOSE_PREFIX))
                and (type(capability.get('fullScalePwm')) is not int or capability['fullScalePwm'] != 255)):
            raise DeviceReadError('full_scale_pwm_unavailable')
        if r['commandId'].startswith(V2_RAMP_PREFIX) and capability.get('graspRamp') != 'c105e002':
            raise DeviceReadError('grasp_ramp_unavailable')
        if r['commandId'].startswith(V2_CLOSE_IDS) and (
                capability.get('profile') != SEQUENCE_V2 or capability.get('graspClose') != 'c105e001'):
            raise DeviceReadError('grasp_close_unavailable')
        if r['commandId'].startswith(V2_SERVO_IDS) and (
                capability.get('profile') != SEQUENCE_V2 or capability.get('depthDescentGrid') != 'd3e970a1'
                or not 210.5 <= r['targetDegrees'] <= 218.5 or (r['targetDegrees']*8) % 1
                or r['targetDegrees'] < 214.5 and capability.get('depthDescentMinEighths') != 1684):
            raise DeviceReadError('depth_descent_grid_unavailable')
        if self.required_profile is not None and capability.get("profile") != self.required_profile:
            raise DeviceReadError("controller_profile_mismatch")
        measurement = m3_measurement_profile(r['commandId'])
        if measurement or capability.get('profile') in (M3_OUTPUT_PROFILE, M3_RETURN_PROFILE, M3_SAMPLE_PROFILE):
            if (not measurement or self.required_profile != measurement or not self.allow_rolled_history
                    or capability.get('recordCount') != 0 or capability.get('recordCapacity') != 1
                    or capability.get('stopOverrun') is not False or type(capability.get('m3CutoffMs')) is not int
                    or capability['m3CutoffMs'] != M3_OUTPUT_CUTOFF_MS):
                raise DeviceReadError('m3_output_profile_mismatch')
        if r['kind'] == 'shoulder' and r['percent'] < 75 and capability.get('profile') != SEQUENCE_V2:
            raise DeviceReadError('legacy_shoulder_percent_unavailable')
        if r['commandId'].startswith(AUTO_M4_PREFIX) and (
                capability.get('profile') not in ('dual_view_timer_v1', SEQUENCE_PROFILE, SEQUENCE_V2)
                or capability.get('shoulderSpeedBinding') is not True):
            raise DeviceReadError('shoulder_speed_binding_unavailable')
        if r['commandId'].startswith(V2_PREFIX) or capability.get('profile') == SEQUENCE_V2:
            if (self.required_profile != SEQUENCE_V2 or not self.allow_rolled_history
                    or capability.get('stopOverrun') is not False or capability.get('sequenceLocked') is not False
                    or capability.get('shoulderSpeedBinding') is not True
                    or capability.get('stopReserveMs') != STOP_RESERVE_MS
                    or capability.get('shoulderDownCutoffMs') != 650 or capability.get('recordCapacity') != 32
                    or not r['commandId'].startswith((V2_PREFIX, *V2_M4_IDS))
                    or not 1000 <= r['durationMs'] <= 1500):
                raise DeviceReadError('sequence_v2_profile_mismatch')
            if r['motor'] == 4 and not v2_m4_scale_matches(capability, m4_bound_speed(r['commandId'])):
                raise DeviceReadError('shoulder_scale_unavailable')
            self.sequence_count = capability.get('recordCount')
        sequence = sequence_approach(r)
        wrist = wrist_setup(r)
        if r['commandId'].startswith('cal-m4-') and (
                r['kind'] != 'shoulder' or r['durationMs'] != 2000
                or capability.get('profile') != SEQUENCE_PROFILE
                or capability.get('shoulderCalibrationCutoffMs') != 1850):
            raise DeviceReadError('shoulder_calibration_unavailable')
        if wrist and (capability.get('profile') != SEQUENCE_PROFILE or capability.get('wristSetupWindow') is not True):
            raise DeviceReadError('wrist_setup_unavailable')
        if sequence or capability.get('profile') == SEQUENCE_PROFILE:
            if capability.get('stopOverrun') is not False:
                raise DeviceReadError('sequence_stop_unverified')
            if (self.required_profile != SEQUENCE_PROFILE or not self.allow_rolled_history
                    or sequence != (r['motor'] == 3 and r['pwm'] > 0)
                    or r['commandId'].startswith(('m3-window-', 'm3-approach-'))):
                raise DeviceReadError('sequence_profile_mismatch')
        bench = m3_window_request(r)
        if bench or capability.get("profile") == M3_WINDOW_PROFILE:
            if (not bench or self.required_profile != M3_WINDOW_PROFILE
                    or not self.allow_rolled_history or capability.get("recordCount") != 0
                    or capability.get("recordCapacity") != 1):
                raise DeviceReadError("m3_window_bench_only")
        if (capability["bootId"] != r["bootId"] or capability["enabled"] is not True
                or capability["active"] is not False
                or type(capability.get("recordCount")) is not int
                or type(capability.get("recordCapacity")) is not int
                or not 0 <= capability["recordCount"] < capability["recordCapacity"]):
            raise DeviceReadError("controller_not_ready")
        if (r['commandId'].startswith(V2_CLOSE_IDS)
                and capability['recordCapacity'] - capability['recordCount'] < 2):
            raise DeviceReadError('no_gripper_release_slot')
        if (r['commandId'].startswith(V2_CLOSE_IDS)
                and capability.get('releasePending', False) is not False):
            raise DeviceReadError('previous_gripper_release_pending')
        # Older V2 images do not report the latch. Keep the last slot for release
        # unless a current controller explicitly confirms it is free.
        if (self.required_profile == SEQUENCE_V2
                and capability['recordCapacity'] - capability['recordCount'] == 1
                and capability.get('releasePending') is not False
                and (r['motor'], r['pwm'], r['durationMs']) != (1, 153, 1500)):
            raise DeviceReadError('gripper_release_slot_reserved')
        compact_m4 = self.allow_rolled_history and r['kind'] == 'shoulder'
        if compact_m4:
            self.m4_preflight_evidence = dict(schemaVersion='motionbrain.m4_preflight.v1',
                                             request=copy.deepcopy(r), maximumAgeMs=20, verified=False)
            receipt, _ = self.transport.get('controller', '/status')
            self.m4_preflight_evidence['fullStatusReceipt'] = copy.deepcopy(receipt)
            status = _object(receipt)
        else:
            status = self.reader.status()
        sensor, teleop, motors = status.get("sensor", {}), status.get("teleop", {}), status.get("motors", {})
        if (status.get("state") != "ARMED" or sensor.get("connected") is not True
                or sensor.get("imuOk") is not True or sensor.get("faultLatched") is not False
                or sensor.get("blocked") is not False or sensor.get("simulated") is not False
                or teleop.get("controlActive") is not False or teleop.get("deadman") is not False
                or set(motors) != {f"M{i}" for i in range(1,6)}
                or any(not isinstance(m,dict) or m.get("enabled") is not False
                       or type(m.get("speed")) is not int or m["speed"] != 0 for m in motors.values())):
            raise DeviceReadError("controller_safety_or_idle_unverified")
        if r["kind"] == "shoulder":
            m4 = status.get("shoulderAngle", {})
            if r["commandId"].startswith(AUTO_M4_PREFIX) and (
                    type(m4.get("motorDefaultSpeed")) is not int
                    or m4["motorDefaultSpeed"] != m4_bound_speed(r["commandId"])):
                raise DeviceReadError("shoulder_default_speed_changed")
            if (any(m4.get(k) is not True for k in ("available", "sensorConnected", "sensorFresh", "sensorReady"))
                    or m4.get("active") is not False or not finite(m4.get("ageMs")) or m4["ageMs"] < 0
                    or (not compact_m4 and m4['ageMs'] > 20)
                    or not finite(m4.get("angleDeg")) or not finite(m4.get("softMinDeg")) or not finite(m4.get("softMaxDeg"))
                    or not m4["softMinDeg"] <= m4["angleDeg"] <= m4["softMaxDeg"]
                    or not m4["softMinDeg"] <= r["targetDegrees"] <= m4["softMaxDeg"]):
                raise DeviceReadError("m4_state_unverified")
        output = self.reader.outputs()
        if measurement:
            try:
                m3_output_initial_off(output, r['bootId'])
                if len(output['entries']) != 5:
                    raise ValueError('m3_output_already_used')
            except ValueError as exc:
                raise DeviceReadError('m3_output_requires_fresh_boot') from exc
        if self.allow_rolled_history:
            cursor = output_snapshot_cursor(output)
            receipt, _ = self.transport.get("controller", "/collection_status")
            if compact_m4:
                self.m4_preflight_evidence['collectionStatusReceipt'] = copy.deepcopy(receipt)
            collection = _object(receipt)
            self.verify_off_cursor(collection, r["bootId"], cursor, state="ARMED")
            if measurement:
                from learning.m3_maintenance import _idle
                try:
                    _idle(collection, r['bootId'], cursor, state='ARMED')
                except (ValueError, KeyError, TypeError) as exc:
                    raise DeviceReadError('m3_preflight_status_unverified') from exc
                self.m3_preflight_status = copy.deepcopy(collection)
            if compact_m4:
                current = collection.get('shoulderAngle', {})
                # The later, already-required OFF snapshot supplies the current
                # M4 state. Never overwrite the older full-status measurement.
                if (not isinstance(current, dict)
                        or any(current.get(k) is not True for k in
                               ('available', 'sensorConnected', 'sensorFresh', 'sensorReady'))
                        or current.get('active') is not False or not finite(current.get('ageMs'))
                        or not 0 <= current['ageMs'] <= 20 or not finite(current.get('angleDeg'))
                        or not m4['softMinDeg'] <= current['angleDeg'] <= m4['softMaxDeg']):
                    raise DeviceReadError('m4_state_unverified')
                self.m4_preflight_evidence['verified'] = True
            output = {**output, "verifiedOffSequence": cursor}
        elif output["dropped"] != 0:
            raise DeviceReadError("output_history_dropped")
        if bench and (output.get('verifiedOffSequence') != 5 or output['dropped'] != 0
                      or [e.get('motor') for e in output['entries']] != [1, 2, 3, 4, 5]
                      or any(e.get('pwm') != 0 or e.get('reason') != 'forced_off'
                             or e.get('actionOrdinal') != 0 for e in output['entries'])):
            raise DeviceReadError("m3_window_requires_fresh_boot")
        if self.required_profile == SEQUENCE_V2:
            self._prepared_stop = (r, self._request('/actions/stop', {k:r[k] for k in ('bootId', 'commandId')}, token))
        self._prepared = (r, prepared)
        self._prepared_cancel = (r, prepared_cancel)
        return output

    @staticmethod
    def verify_off_cursor(status, boot, cursor, *, state):
        if not isinstance(status, dict):
            raise DeviceReadError("off_output_cursor_unverified")
        proof, motors = status.get("outputProof", {}), status.get("motors", {})
        if (status.get("schemaVersion") != "collection.v1" or status.get("state") != state
                or status.get("motorEnabled") is not False or not isinstance(proof, dict)
                or proof.get("schemaVersion") != "driver_cursor.v1" or proof.get("bootId") != boot
                or proof.get("stable") is not True or not isinstance(motors, dict)
                or any(type(proof.get(k)) is not int or proof[k] != cursor
                       for k in ("sequenceBefore", "sequenceAfter"))
                or set(motors) != {f"M{i}" for i in range(1, 6)}
                or any(not isinstance(m, dict) or m.get("enabled") is not False
                       or type(m.get("speed")) is not int or m["speed"] != 0 for m in motors.values())):
            raise DeviceReadError("off_output_cursor_unverified")

    def _token(self):
        token = self.token_provider() if callable(self.token_provider) else None
        if not isinstance(token, str) or not token or any(ord(c) < 33 or ord(c) > 126 for c in token):
            raise DeviceReadError("runtime_token_required")
        return token

    def _request(self, path, payload, token):
        return urllib.request.Request(self.transport.bases["controller"]+path,
            data=urllib.parse.urlencode(payload).encode("ascii"), method="POST",
            headers={"X-MotionBrain": "1", "X-MotionBrain-Token": token,
                     "Content-Type": "application/x-www-form-urlencoded"})

    def _post(self, request):
        with self._deadline():
            return self._post_with_socket_timeout(request)

    def _post_with_socket_timeout(self, request):
        if not self.writes_enabled:
            raise DeviceReadError("bounded_action_writes_disabled")
        start = self.clock.monotonic()
        try:
            try:
                response = self.opener.open(request, timeout=self.transport.timeout)
            except urllib.error.HTTPError as exc:
                response = exc
            with response:
                body = response.read(65537)
                code = response.code
            end = self.clock.monotonic()
            if (not finite(start) or not finite(end) or not 0 <= end-start <= self.transport.timeout
                    or len(body) > 65536 or code != 200):
                raise DeviceReadError("post_response_unverified")
            value = _decode_json(body)
            if not isinstance(value, dict):
                raise DeviceReadError("post_response_not_object")
            return value
        except Exception:
            # Do not propagate URLs, response bodies or credential-bearing
            # exception text into the command journal.
            raise DeviceReadError("bounded_post_unverified") from None

    def submit(self, request):
        r = canonical_request(request)
        prepared, self._prepared = self._prepared, None
        if not self.writes_enabled or prepared is None or prepared[0] != r:
            raise DeviceReadError("matching_preflight_required")
        return self._post(prepared[1])

    def lookup(self, request):
        with self._deadline():
            result = self.reader.lookup_action(request, propagate_transport=True)
        if result.get("lookupStatus") != "matched_record":
            raise DeviceReadError("action_lookup_unverified")
        return result["record"]

    def outputs(self):
        with self._deadline():
            return self.reader.outputs()

    def verify_armed_off(self, boot, cursor):
        with self._deadline():
            receipt, _ = self.transport.get("controller", "/collection_status")
        self.verify_off_cursor(_object(receipt), boot, cursor, state="ARMED")

    def planned_stop(self, request):
        prepared, self._prepared_stop = self._prepared_stop, None
        if (not self.writes_enabled or self.required_profile != SEQUENCE_V2 or self._prepared is not None
                or prepared is None or prepared[0] != canonical_request(request)):
            raise DeviceReadError('matching_sequence_submission_required')
        return self._post(prepared[1])

    def cancel(self, request):
        r = canonical_request(request)
        if not self.writes_enabled:
            raise DeviceReadError("bounded_action_writes_disabled")
        prepared = self._prepared_cancel
        if prepared is not None and prepared[0] == r:
            return self._post(prepared[1])
        # Explicit cancellation after a host restart has no prepared credentials.
        return self._post(self._request("/actions/cancel", {k:r[k] for k in ("bootId", "commandId")}, self._token()))
