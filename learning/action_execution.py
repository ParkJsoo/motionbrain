"""One confirmed bounded action per durable ID; no automatic replay or re-arm.

The port is injected. This core neither enables firmware nor establishes physical
calibration. A terminal controller record proves software output-off only. Use a
separate journal from the legacy M4 executor, one owner per controller in deployment.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import re
import struct
import threading
import time
from contextlib import ExitStack
from dataclasses import dataclass, field
from pathlib import Path

from learning.runner import _action_matches, KNOWN_TERMINAL
from learning.action_journal import BoundedActionJournal, retained_m4_preflight_evidence
from learning.device_adapter import TransientDeviceReadError

SCHEMA = "motionbrain.host_bounded_action.v1"
FIELDS = {"bootId", "commandId", "kind", "motor", "pwm", "durationMs", "targetDegrees", "percent"}
SEQUENCE_V2 = 'dual_view_sequence_v2'
V2_PREFIX = 'seq-v2-'
V2_CLOSE_PREFIX = 'seq-v2-c105e001'
V2_RAMP_PREFIX = 'seq-v2-c105e002'
V2_PWM_CLOSE_PREFIX = 'seq-v2-c105e0ff'
V2_CLOSE_IDS = (V2_CLOSE_PREFIX, V2_RAMP_PREFIX, V2_PWM_CLOSE_PREFIX)
STOP_RESERVE_MS = 100
PULSE_CUTOFF_LEAD_MS = 3
AUTO_M4_PREFIX = 'auto-m4-'
# 시각 하강의 PWM 153은 유지한다. 과거 속도 결속은 저장된 ID에서만 읽고 재해석하지 않는다.
V2_M4_DESCENT_PERCENT = {255: 60, 204: 75}
V2_M4_IDS = tuple(f'{AUTO_M4_PREFIX}{speed}-' for speed in V2_M4_DESCENT_PERCENT)
V2_SERVO_PREFIX = {speed: f'{AUTO_M4_PREFIX}{speed}-d3e970a1' for speed in V2_M4_DESCENT_PERCENT}
V2_SERVO_IDS = tuple(V2_SERVO_PREFIX.values())
M3_OUTPUT_PROFILE = 'm3_output_measurement_v1'
M3_OUTPUT_PREFIX = 'measure-m3-'
M3_RETURN_PROFILE = 'm3_return_measurement_v1'
M3_RETURN_PREFIX = 'return-m3-'
M3_SAMPLE_PROFILE = 'm3_sample_measurement_v1'
M3_SAMPLE_PREFIX = 'sample-m3-'
M3_MEASUREMENT_PREFIXES = (M3_OUTPUT_PREFIX, M3_RETURN_PREFIX, M3_SAMPLE_PREFIX)
M3_OUTPUT_CUTOFF_MS = 1100
M3_OUTPUT_DEADLINE_MS = 1200
M3_OUTPUT_PWM = 178


def m4_bound_speed(command_id):
    """canonical_request로 검증한 자율 M4 ID의 배율을 읽는다."""
    return int(command_id.removeprefix(AUTO_M4_PREFIX).split('-', 1)[0])


def simulated_m4_pwm(request):
    """가상 포트도 펌웨어와 동일한 정수 연산 및 자율 명령의 속도 결속을 사용한다."""
    cid = request['commandId']
    scale = m4_bound_speed(cid) if cid.startswith(AUTO_M4_PREFIX) else 255
    return scale * request['percent'] // 100


def v2_m4_scale_matches(capability, speed):
    """구형 V2는 204 기본 속도이며 신형만 fullScalePwm을 광고한다."""
    if 'fullScalePwm' not in capability:
        return speed == 204
    return type(capability['fullScalePwm']) is int and capability['fullScalePwm'] == speed == 255


def m3_measurement_profile(cid):
    if cid.startswith(M3_SAMPLE_PREFIX):
        return M3_SAMPLE_PROFILE
    if cid.startswith(M3_RETURN_PREFIX):
        return M3_RETURN_PROFILE
    if cid.startswith(M3_OUTPUT_PREFIX):
        return M3_OUTPUT_PROFILE
    return None


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def canonical_request(request):
    if not isinstance(request, dict) or set(request) != FIELDS:
        raise ValueError("canonical_action_fields_required")
    r = copy.deepcopy(request)
    if (not isinstance(r["bootId"], str) or not re.fullmatch(r"[0-9a-f]{32}", r["bootId"])
            or not isinstance(r["commandId"], str) or not re.fullmatch(r"[A-Za-z0-9_.:-]{1,128}", r["commandId"])):
        raise ValueError("invalid_action_identity")
    for key, low, high in (("motor", 1, 5), ("pwm", -255, 255), ("durationMs", 1, 10000), ("percent", 0, 100)):
        if type(r[key]) is not int or not low <= r[key] <= high:
            raise ValueError("invalid_action_" + key)
    if not finite(r["targetDegrees"]) or not -360 <= r["targetDegrees"] <= 360:
        raise ValueError("invalid_target")
    # MCU stores float32 and reports six decimals. Reject values whose accepted
    # echo would differ; never silently execute a rounded target.
    echoed = round(struct.unpack("f", struct.pack("f", r["targetDegrees"]))[0], 6)
    if echoed != r["targetDegrees"]:
        raise ValueError("target_not_exactly_echoable")
    if r["kind"] == "pulse":
        if r["motor"] == 4 or r["pwm"] == 0 or r["targetDegrees"] != 0 or r["percent"] != 0:
            raise ValueError("invalid_pulse")
    elif r["kind"] == "shoulder":
        if r["motor"] != 4 or r["pwm"] != 0 or not 1 <= r["percent"] <= 100:
            raise ValueError("invalid_shoulder")
    else:
        raise ValueError("unsupported_action_kind")
    if r['commandId'].startswith(V2_PREFIX):
        close = r['commandId'].startswith(V2_CLOSE_IDS)
        if (not re.fullmatch(V2_PREFIX + r'[0-9a-f]{32}', r['commandId'])
                or r['kind'] != 'pulse' or not 1 <= abs(r['pwm']) <= 255
                or not 1000 <= r['durationMs'] <= 1500
                or close != (r['motor'] == 1 and r['pwm'] < 0)
                or r['commandId'].startswith((V2_CLOSE_PREFIX, V2_RAMP_PREFIX))
                and (r['pwm'], r['durationMs']) != (-153, 1500)):
            raise ValueError('invalid_sequence_v2_request')
    if r['commandId'].startswith(AUTO_M4_PREFIX):
        match = re.fullmatch(AUTO_M4_PREFIX + r'([0-9]{3})-[0-9a-f]{32}', r['commandId'])
        if not match or r['motor'] != 4 or not 1 <= int(match[1]) <= 255:
            raise ValueError('invalid_autonomous_shoulder_id')
        speed = int(match[1])
        if speed != 255 and r['percent'] < 75:
            raise ValueError('invalid_shoulder')
        if r['commandId'].startswith(V2_SERVO_IDS) and (
                r['percent'] != V2_M4_DESCENT_PERCENT[speed] or r['durationMs'] != 1500):
            raise ValueError('invalid_visual_descent_request')
    if r['commandId'].startswith(M3_MEASUREMENT_PREFIXES):
        prefix = next(p for p in M3_MEASUREMENT_PREFIXES if r['commandId'].startswith(p))
        pwm = -M3_OUTPUT_PWM if prefix == M3_RETURN_PREFIX else M3_OUTPUT_PWM
        if (r['commandId'] != prefix + r['bootId']
                or (r['kind'], r['motor'], r['pwm'], r['durationMs']) != ('pulse', 3, pwm, M3_OUTPUT_DEADLINE_MS)
                or math.copysign(1, r['targetDegrees']) < 0):
            raise ValueError('invalid_m3_output_request')
    return r


class ActionLimits:
    """Explicit commissioning envelope, not a claim that these values are safe."""
    def __init__(self, *, motor, max_duration_ms, max_pwm, max_percent, min_degrees, max_degrees):
        for v, lo, hi in ((motor, 1, 5), (max_duration_ms, 1, 10000), (max_pwm, 0, 255), (max_percent, 0, 100)):
            if type(v) is not int or not lo <= v <= hi:
                raise ValueError("invalid_action_limits")
        if not all(finite(v) for v in (min_degrees, max_degrees)) or not -360 <= min_degrees <= max_degrees <= 360:
            raise ValueError("invalid_angle_limits")
        self.values = dict(motor=motor, max_duration_ms=max_duration_ms, max_pwm=max_pwm,
                           max_percent=max_percent, min_degrees=min_degrees, max_degrees=max_degrees)

    def validate(self, request):
        r, v = canonical_request(request), self.values
        if (r["motor"] != v["motor"] or r["durationMs"] > v["max_duration_ms"]
                or abs(r["pwm"]) > v["max_pwm"] or r["percent"] > v["max_percent"]
                or not v["min_degrees"] <= r["targetDegrees"] <= v["max_degrees"]):
            raise ValueError("outside_commissioning_limits")
        return r


M3_WINDOW_PROFILE = "m3_stop_window_v1"
SEQUENCE_PROFILE = "dual_view_sequence_v1"


def wrist_setup(request):
    if not request['commandId'].startswith('seq-m2-'):
        return False
    if (request['commandId'] != 'seq-m2-' + request['bootId']
            or (request['kind'], request['motor'], request['pwm'], request['durationMs']) != ('pulse', 2, 120, 800)):
        raise ValueError('invalid_wrist_setup')
    return True


def sequence_approach(request):
    cid = request['commandId']
    if not cid.startswith('seq-m3-'):
        return False
    if (not re.fullmatch(r'seq-m3-[0-9a-f]{32}', cid)
            or (request['kind'], request['motor'], request['pwm'], request['durationMs']) != ('pulse', 3, 95, 550)):
        raise ValueError('invalid_sequence_approach')
    return True


def m3_window_request(request):
    """Reserve a distinct ID namespace for the isolated, one-shot bench profile."""
    cid = request['commandId']
    if not cid.startswith('m3-window-'):
        return False
    if (not re.fullmatch(r'm3-window-[0-9a-f]{32}', cid)
            or (request['kind'], request['motor'], request['pwm'], request['durationMs']) != ('pulse', 3, 95, 550)):
        raise ValueError('invalid_m3_window_request')
    return True


def checked_record(record, request):
    if not _action_matches({"request": request, "record": record}, request):
        raise ValueError("action_record_mismatch")
    canonical_request({**{k: record[k] for k in FIELDS - {"pwm"}}, "pwm": record.get("requestedPwm")})
    for key in ("ordinal", "startedAtMs", "endedAtMs", "elapsedMs", "overrunMs"):
        v = record.get(key)
        if type(v) is not int or not (1 if key == "ordinal" else 0) <= v < 2**32:
            raise ValueError("invalid_action_record")
    for key in ("outputOff", "targetReached"):
        if type(record.get(key)) is not bool:
            raise ValueError("invalid_action_record")
    if record.get("state") not in KNOWN_TERMINAL | {"running", "outcome_unknown"}:
        raise ValueError("invalid_action_state")
    if not isinstance(record.get("reason"), str):
        raise ValueError("invalid_action_reason")
    wrist = wrist_setup(request)
    sequence = sequence_approach(request)
    bench = m3_window_request(request)
    measurement = request['commandId'].startswith(M3_MEASUREMENT_PREFIXES)
    if measurement:
        canonical_request(request)
        if (record['ordinal'] != 1 or record['targetReached'] or record.get('taskSuccess') is not None
                or record.get('visuallySettled') is not None):
            raise ValueError('invalid_m3_output_record')
        if record['state'] == 'running':
            if (record['reason'] != 'none' or record['outputOff'] or record['endedAtMs']
                    or record['overrunMs'] or record['elapsedMs'] >= M3_OUTPUT_CUTOFF_MS):
                raise ValueError('invalid_m3_output_running')
        elif record['state'] == 'outcome_unknown':
            # Retain read-only evidence without converting an unknown to a terminal outcome.
            if ((record['endedAtMs'] - record['startedAtMs']) % 2**32 != record['elapsedMs']
                    or record['overrunMs'] != max(0, record['elapsedMs'] - M3_OUTPUT_DEADLINE_MS)
                    or record['reason'] not in ('output_unconfirmed', 'm3_stop_window', 'deadline_exceeded',
                                                'start_failed', 'safety_blocked', 'state_changed',
                                                'operator_override', 'cancelled')):
                raise ValueError('invalid_m3_output_unknown')
    if bench and record["ordinal"] != 1:
        raise ValueError("unexpected_m3_window_ordinal")
    if record["state"] in KNOWN_TERMINAL:
        if (record["outputOff"] is not True
                or (record["endedAtMs"]-record["startedAtMs"]) % 2**32 != record["elapsedMs"]
                or record["overrunMs"] != max(0, record["elapsedMs"]-request["durationMs"])):
            raise ValueError("invalid_action_terminal")
        state, reason, elapsed, reached = (record[k] for k in ("state", "reason", "elapsedMs", "targetReached"))
        if state == "completed" and measurement:
            valid = reason == 'm3_stop_window' and M3_OUTPUT_CUTOFF_MS <= elapsed <= M3_OUTPUT_DEADLINE_MS
        elif state == 'completed' and reason == 'planned_stop':
            valid = (request['commandId'].startswith((V2_PREFIX, *V2_M4_IDS))
                     and not reached and 0 < elapsed <= request['durationMs'])
        elif state == 'completed' and request['commandId'].startswith(V2_PREFIX):
            valid = (reason == 'duration_elapsed' and not reached
                     and request['durationMs']-STOP_RESERVE_MS-PULSE_CUTOFF_LEAD_MS <= elapsed <= request['durationMs'])
        elif state == "completed" and wrist:
            valid = reason == "wrist_setup_window" and 790 <= elapsed <= 800 and not reached
        elif state == "completed" and (bench or sequence):
            valid = reason == "m3_stop_window" and 540 <= elapsed <= 550 and not reached
        elif state == "completed":
            valid = record["overrunMs"] == 0 and (
                (request["kind"] == "pulse" and reason == "duration_elapsed" and elapsed == request["durationMs"] and not reached)
                or (request["kind"] == "shoulder" and reason == "target_reached" and reached))
        elif state == "timed_out":
            valid = reason == "deadline_exceeded" and elapsed >= request["durationMs"] and (
                request["kind"] == "shoulder" or (record["overrunMs"] > 0 and not reached)) and (
                not reached or record["overrunMs"] > 0)
        elif state == "cancelled":
            valid = reason in ("cancelled", "operator_override", "state_changed") and not reached
        else:
            valid = reason in ("start_failed", "safety_blocked", "controller_failed") and not reached and (
                reason != "controller_failed" or request["kind"] == "shoulder")
        if not valid:
            raise ValueError("inconsistent_action_terminal")
    keys = (FIELDS - {"pwm"}) | {"requestedPwm", "ordinal", "startedAtMs", "endedAtMs", "elapsedMs",
                               "overrunMs", "state", "reason", "outputOff", "targetReached"}
    return {k: record[k] for k in keys}


def output_snapshot_cursor(log):
    """Validate the retained interval of a full controller output snapshot."""
    if not isinstance(log, dict):
        raise ValueError("output_snapshot_interval_unverified")
    dropped, entries = log.get("dropped"), log.get("entries")
    if (type(dropped) is not int or not 0 <= dropped < 2**32
            or not isinstance(entries, list) or (dropped and not entries)
            or dropped + len(entries) >= 2**32
            or any(not isinstance(e, dict) or type(e.get("sequence")) is not int or e["sequence"] != seq
                   for seq, e in enumerate(entries, dropped + 1))):
        raise ValueError("output_snapshot_interval_unverified")
    return dropped + len(entries)


def m3_output_initial_off(log, boot):
    """Verify the first five writes in a fresh boot, also when rereading a longer log."""
    if (output_snapshot_cursor(log) < 5 or log['dropped'] or log.get('bootId') != boot
            or log.get('clockDomain') != 'controller_boot_millis' or log.get('evidence') != 'driver_write'):
        raise ValueError('m3_output_initial_off_required')
    previous = 0
    for motor, entry in enumerate(log['entries'][:5], 1):
        if (any(type(entry.get(k)) is not int for k in ('motor', 'actionOrdinal', 'atMs', 'pwm'))
                or not previous <= entry['atMs'] < 2**32 or entry['motor'] != motor
                or entry['actionOrdinal'] or entry['pwm'] or entry.get('reason') != 'forced_off'):
            raise ValueError('m3_output_initial_off_required')
        previous = entry['atMs']
    return previous


def selected_outputs(log, record, baseline, *, allow_rolled_history=False):
    if (not isinstance(log, dict) or log.get("bootId") != record["bootId"]
            or log.get("clockDomain") != "controller_boot_millis" or log.get("evidence") != "driver_write"
            or type(log.get("dropped")) is not int or log["dropped"] < 0 or not isinstance(log.get("entries"), list)):
        raise ValueError("output_log_unverified")
    if (not isinstance(baseline, dict) or baseline.get("bootId") != record["bootId"]
            or type(baseline.get("dropped")) is not int or baseline["dropped"] < 0
            or not isinstance(baseline.get("entries"), list)):
        raise ValueError("baseline_outputs_unverified")
    if record.get('commandId', '').startswith(M3_MEASUREMENT_PREFIXES):
        m3_output_initial_off(baseline, record['bootId'])
        if (not allow_rolled_history or len(baseline['entries']) != 5
                or log['entries'][:5] != baseline['entries']):
            raise ValueError('m3_output_baseline_changed')
    if allow_rolled_history:
        baseline_last = output_snapshot_cursor(baseline)
        off_cursor = baseline.get("verifiedOffSequence")
        if type(off_cursor) is not int or off_cursor != baseline_last:
            raise ValueError("output_window_unverified")
        return selected_output_window(log, record, off_cursor, baseline["dropped"])
    elif baseline["dropped"] or log["dropped"]:
        raise ValueError("output_log_unverified")
    else:
        baseline_last = baseline["entries"][-1]["sequence"] if baseline["entries"] else 0
    return _select_action_outputs(log, record, baseline_last)


def selected_output_window(log, record, off_cursor, previous_dropped):
    if (not isinstance(log, dict) or log.get("bootId") != record["bootId"]
            or log.get("clockDomain") != "controller_boot_millis"
            or log.get("evidence") != "driver_write" or type(off_cursor) is not int
            or type(previous_dropped) is not int or type(log.get("dropped")) is not int
            or not 0 <= previous_dropped <= log["dropped"] <= off_cursor):
        raise ValueError("output_window_unverified")
    if record.get('commandId', '').startswith(M3_MEASUREMENT_PREFIXES):
        if off_cursor != 5 or previous_dropped != 0 or record.get('state') == 'running':
            raise ValueError('m3_output_window_invalid')
        checked_record(record, {**{k: record.get(k) for k in FIELDS - {'pwm'}}, 'pwm': record.get('requestedPwm')})
        if m3_output_initial_off(log, record['bootId']) > record['startedAtMs']:
            raise ValueError('m3_output_baseline_after_action')
    return _select_action_outputs(log, record, off_cursor, terminal_cursor=output_snapshot_cursor(log))


def _select_action_outputs(log, record, baseline_last, *, terminal_cursor=None):
    entries, previous, previous_offset = [], 0, 0
    for entry in log["entries"]:
        if (not isinstance(entry, dict) or type(entry.get("sequence")) is not int
                or not previous < entry["sequence"] < 2**32
                or type(entry.get("actionOrdinal")) is not int or not 0 <= entry["actionOrdinal"] < 2**32):
            raise ValueError("output_sequence_invalid")
        previous = entry["sequence"]
        if entry.get("actionOrdinal") == record["ordinal"]:
            for key, low, high in (("atMs", 0, 2**32-1), ("motor", 1, 5), ("pwm", -255, 255)):
                if type(entry.get(key)) is not int or not low <= entry[key] <= high:
                    raise ValueError("output_entry_invalid")
            offset = (entry["atMs"]-record["startedAtMs"]) % 2**32
            if (entry.get("reason") not in ("driver_write", "forced_off")
                    or (entry["reason"] == "forced_off" and entry["pwm"] != 0)
                    or (entry["motor"] != record["motor"] and entry["pwm"] != 0)
                    or not previous_offset <= offset <= record["elapsedMs"]):
                raise ValueError("output_action_mismatch")
            previous_offset = offset
            entries.append(copy.deepcopy(entry))
    if (not entries or entries[0]["sequence"] != baseline_last+1 or any(b["sequence"] != a["sequence"]+1 for a,b in zip(entries,entries[1:]))
            or (terminal_cursor is not None and entries[-1]["sequence"] != terminal_cursor)
            or not any(e["motor"] == record["motor"] and e["pwm"] == 0 for e in entries)
            or next(e for e in reversed(entries) if e["motor"] == record["motor"])["pwm"] != 0):
        raise ValueError("output_coverage_unverified")
    if record.get('commandId', '').startswith(('m3-window-', 'seq-m3-', 'seq-m2-', *M3_MEASUREMENT_PREFIXES)):
        _check_window_outputs(record, entries)
    if record.get('commandId', '').startswith(V2_PREFIX) and record['state'] == 'completed':
        _check_sequence_pulse(record, entries)
    window = {**{k: log[k] for k in ("bootId", "clockDomain", "evidence")}, "dropped": 0, "entries": entries}
    if log["dropped"]:
        window["historicalDropped"] = log["dropped"]
    return window


def check_v2_shoulder(record, entries):
    """Keep the 650 ms lowering drive limit independent of the settling budget."""
    if record['motor'] != 4 or record['state'] != 'completed':
        return
    first = next((i for i, e in enumerate(entries) if not e['pwm']), 0)
    if (not first or first >= len(entries)-5 or any(e['motor'] != 4 for e in entries[:-5])
            or [e['motor'] for e in entries[-5:]] != [1, 2, 3, 4, 5]
            or any(e['pwm'] or e['reason'] != 'forced_off' for e in entries[first:])):
        raise ValueError('sequence_shoulder_stop_unverified')
    cutoff = (entries[first]['atMs'] - record['startedAtMs']) % 2**32
    if (entries[0]['pwm'] < 0 and cutoff > 650
            or record['targetReached'] and record['elapsedMs'] - cutoff < 600):
        raise ValueError('sequence_shoulder_timing_unverified')


def timer_won_planned_stop(result):
    """A matched stop response reported timer completion. Output validation is still required."""
    if (result.get('plannedStopAttempted') is not True or result.get('plannedStopConfirmed') is not False
            or result.get('plannedStopApplied') is not False
            or any(key in result for key in ('cancelAttempted', 'cancelApplied', 'cancelConfirmed',
                                             'cancelHostBounds', 'cancelRecord', 'cancelError'))):
        return False
    action = result['action']
    record = action['record']
    if (record['state'] != 'completed' or record['reason'] != 'duration_elapsed'
            or record['kind'] != 'pulse' or not record['commandId'].startswith(V2_PREFIX)
            or record['outputOff'] is not True or record['overrunMs'] != 0):
        return False
    start, end = action['startHostBounds'], action['outputOffHostBounds']
    stop = result.get('stopHostBounds')
    for bounds, method in ((start, 'submit_round_trip'), (stop, 'stop_round_trip'),
                           (end, 'terminal_round_trip')):
        if (not isinstance(bounds, dict) or bounds.get('method') != method
                or bounds.get('evidenceRef') != 'host-journal:causal-http'
                or not isinstance(bounds.get('clockId'), str) or not bounds['clockId']
                or bounds['clockId'] != start['clockId']
                or not all(finite(bounds.get(k)) for k in ('earliest', 'latest'))
                or not 0 <= bounds['earliest'] <= bounds['latest']):
            return False
    return (start['earliest'] == end['earliest'] and start['latest'] <= stop['earliest']
            and stop['latest'] == end['latest']
            and (end['latest'] - start['earliest']) * 1000 >= record['elapsedMs'] - 1)


def verified_release_output(result):
    """검증을 거친 V2 출력 구간에서 정상 열기만 확인한다. 실제 이격은 영상으로 확인한다."""
    action = result['action']
    req, rec = action['request'], action['record']
    if (result['executionState'] != 'known_terminal' or req['motor'] != 1
            or req['pwm'] != 153 or req['durationMs'] != 1500
            or rec['state'] != 'completed' or rec['reason'] != 'duration_elapsed'
            or rec['outputOff'] is not True or rec['overrunMs'] != 0
            or any(k.startswith('cancel') or k == 'lookupOutstandingAtCancel' for k in result)):
        return False
    if any(k.startswith('plannedStop') or k in ('stopHostBounds', 'lookupOutstandingAtStop') for k in result):
        if not timer_won_planned_stop(result):
            return False
    entries = action['outputLog']['entries']
    _check_sequence_pulse(rec, entries)
    return any(e['motor'] == 1 and e['pwm'] == 153 for e in entries)


def timer_preceded_cancel(result):
    """Classify an already validated V2 pulse. Never infer OFF from host time alone."""
    action = result['action']
    rec = action['record']
    if (result.get('cancelAttempted') is not True or result.get('cancelConfirmed') is not False
            or result.get('cancelApplied', False) is not False or 'cancelRecord' in result
            or 'cancelError' in result or 'plannedStopAttempted' in result or 'plannedStopConfirmed' in result
            or rec.get('reason') != 'duration_elapsed' or rec.get('state') != 'completed'
            or rec.get('kind') != 'pulse' or not rec['commandId'].startswith(V2_PREFIX)
            or rec.get('outputOff') is not True or rec.get('overrunMs') != 0):
        return False
    start = action.get('startHostBounds')
    end = action.get('outputOffHostBounds')
    cancel = result.get('cancelHostBounds')
    for bounds, method in ((start, 'submit_round_trip'), (end, 'terminal_round_trip'),
                           (cancel, 'cancel_round_trip')):
        if (not isinstance(bounds, dict) or bounds.get('method') != method
                or bounds.get('evidenceRef') != 'host-journal:causal-http'
                or not isinstance(bounds.get('clockId'), str) or not bounds['clockId']
                or bounds['clockId'] != start['clockId']
                or not all(finite(bounds.get(k)) for k in ('earliest', 'latest'))
                or not 0 <= bounds['earliest'] <= bounds['latest']):
            return False
    # The cancel reply carried this terminal record. Even the latest possible
    # start plus the full command budget must precede the first cancel write.
    return (start['earliest'] == end['earliest'] and cancel['latest'] == end['latest']
            and start['latest'] + rec['durationMs']/1000 < cancel['earliest'])


def _stream_capacity(request, baseline):
    # AppliedOutputLog에 최대 램프와 타이머 개별 차단, 5축 OFF까지 보존한다.
    if (request['kind'] != 'pulse' or request['motor'] not in (2, 3, 5) or baseline['dropped']
            or baseline['verifiedOffSequence'] + (abs(request['pwm'])+9)//10 + 6 > 128):
        raise ValueError('stream_output_history_unavailable')


def _check_sequence_pulse(record, entries):
    """A planned stop may end the ramp before the nominal PWM is reached."""
    motor, pwm = record['motor'], record['requestedPwm']
    timer = record['reason'] == 'duration_elapsed'
    cutoff = record['durationMs'] - STOP_RESERVE_MS
    tail = ([motor] if timer else []) + [1, 2, 3, 4, 5]
    drive, stops = entries[:-len(tail)], entries[-len(tail):]
    if (not drive or [e['motor'] for e in stops] != tail
            or any(e['reason'] != 'forced_off' or e['pwm'] for e in stops)
            or not timer and (stops[-1]['atMs'] - record['startedAtMs']) % 2**32 >= cutoff
            or timer and not cutoff-PULSE_CUTOFF_LEAD_MS <= (
                stops[0]['atMs'] - record['startedAtMs']) % 2**32 <= cutoff):
        raise ValueError('sequence_stop_unverified')
    # 이전 부팅의 출력도 실제 첫 차단 시각을 기준으로 대조한다.
    if timer:
        cutoff = (stops[0]['atMs'] - record['startedAtMs']) % 2**32
    for i, e in enumerate(drive, 1):
        if (e['motor'] != motor or e['reason'] != 'driver_write'
                or (i-1)*10 >= abs(pwm) or e['pwm'] != (1 if pwm > 0 else -1)*min(abs(pwm), 10*i)
                or (e['atMs'] - record['startedAtMs']) % 2**32 >= cutoff):
            raise ValueError('sequence_drive_unverified')


def _check_window_outputs(record, entries):
    """Keep evidence of late cutoff, but never accept a reversed or incomplete stop."""
    zero = next(i for i, e in enumerate(entries) if not e['pwm'])
    drive, stops = entries[:zero], entries[zero:]
    wrist = record['commandId'].startswith('seq-m2-')
    measurement = record['commandId'].startswith(M3_MEASUREMENT_PREFIXES)
    direction = -1 if record['commandId'].startswith(M3_RETURN_PREFIX) else 1
    if measurement:
        motor, peak, limit, count = 3, M3_OUTPUT_PWM, M3_OUTPUT_CUTOFF_MS, 18
    else:
        motor, peak, limit, count = (2, 120, 790, 12) if wrist else (3, 95, 540, 10)
    timer = [e['motor'] for e in stops] == [motor, 1, 2, 3, 4, 5]
    if (not timer and [e['motor'] for e in stops] != [1, 2, 3, 4, 5]
            or any(e['reason'] != 'forced_off' or e['pwm'] for e in stops)
            or len(drive) > count or any(e['motor'] != motor or e['reason'] != 'driver_write'
                   or e['pwm'] != direction * min(10*i, peak) for i, e in enumerate(drive, 1))):
        raise ValueError('unverified_wrist_outputs' if wrist else 'unverified_m3_window_outputs')
    if measurement:
        # A cancelled pulse may contain only a prefix and the synchronous five OFFs.
        # A missing peak or a late cutoff may remain evidence, never completion.
        cutoff = (stops[0]['atMs'] - record['startedAtMs']) % 2**32
        if (any(not 50 * i <= (e['atMs'] - record['startedAtMs']) % 2**32 < limit
                for i, e in enumerate(drive))
                or record['state'] == 'completed' and (len(drive) != count or not timer or cutoff != limit)
                or record['state'] == 'timed_out' and (not timer or cutoff < limit)
                or record['reason'] == 'start_failed' and drive):
            raise ValueError('unverified_m3_output_window')
        return
    if record['commandId'].startswith(('seq-m3-', 'seq-m2-')) and record['state'] == 'completed' and len(drive) != count:
        raise ValueError('incomplete_sequence_approach')
    if record['state'] in ('completed', 'timed_out'):
        cutoff = (stops[0]['atMs']-record['startedAtMs']) % 2**32
        if (not timer or not drive or cutoff < limit
                or (drive[-1]['atMs']-record['startedAtMs']) % 2**32 >= limit
                or record['state'] == 'completed' and cutoff > limit+10):
            raise ValueError('unverified_wrist_cutoff' if wrist else 'unverified_m3_window_cutoff')


@dataclass
class _Dispatch:
    """Evidence for one reservation, never shared between commands."""
    request: dict
    baseline: dict
    evidence: dict
    rolled_history: bool
    started: float | None = None
    identity: tuple | None = None
    start_bounds: dict | None = None
    read_stage: str | None = None
    planned_stop: bool = False
    visual_cancel: bool = False
    applied_cancel: dict | None = None
    cancel_timing: dict = field(default_factory=dict)


class _ActionPolls:
    """Keep one GET in flight while allowing more frequent visual checks."""

    def __init__(self, lookup):
        self.lookup = lookup
        self.pending = None
        self.next_at = None
        self.count = 0

    def exhausted(self, maximum):
        return self.pending is None and self.count >= maximum

    def ready(self, executor, checked_at, deadline, feedback_by):
        interval = executor.poll_interval
        feedback = executor.async_feedback_interval
        if self.lookup is None or feedback is None:
            wake_at = executor._now() + interval
        else:
            if self.next_at is None:
                self.next_at = executor._now() + interval
            wake_at = min(self.next_at, checked_at + feedback, deadline)
        if feedback_by is not None:
            wake_at = min(wake_at, feedback_by)
        executor.clock.sleep(max(0., wake_at - executor._now()))
        # Do not start a GET across an expired visual deadline. Consume an
        # already available reply first in case the controller has stopped.
        if feedback_by is not None and executor._now() >= feedback_by:
            return self.pending is not None and self.pending.done()
        if self.next_at is not None:
            if executor._now() < self.next_at:
                if self.pending is None or not self.pending.done():
                    return False
                # Consume an early reply without creating another poll slot.
                self.next_at += interval
            else:
                self.next_at = None
        if self.pending is None:
            self.count += 1
            if self.lookup is None:
                return True
            self.pending = self.lookup.begin()
        return self.pending.done()

    def read(self, port, request):
        if self.lookup is None:
            return port.lookup(request)
        try:
            record = self.pending.result(timeout=0)
        except TransientDeviceReadError as exc:
            if hasattr(exc, 'lookup_failure'):
                exc.lookup_failure['poll'] = self.count
            raise
        self.pending = None
        return record


def _action_evidence(request, record, output, start, end):
    entries = output['entries']
    return dict(request=request, record=record, outputLog=output, startHostBounds=start,
                outputOffHostBounds=end, outputSequenceBounds=dict(
                    first=entries[0]['sequence'], last=entries[-1]['sequence'],
                    evidenceRef='host-journal:' + request['commandId']))


class BoundedActionExecutor:
    def __init__(self, journal_path, port, limits, *, clock=time, ttl_seconds=20, max_polls=20,
                 poll_interval=.05, async_feedback_interval=None):
        if not Path(journal_path).is_absolute() or str(journal_path) == ":memory:":
            raise ValueError("persistent_absolute_journal_required")
        if (not finite(ttl_seconds) or not 0 < ttl_seconds <= 20
                or type(max_polls) is not int or not 1 <= max_polls <= 200
                or not finite(poll_interval) or not 0 < poll_interval <= 1
                or (async_feedback_interval is not None and (
                    not finite(async_feedback_interval) or not 0 < async_feedback_interval <= poll_interval))):
            raise ValueError("invalid_executor_budget")
        self.port, self.limits, self.clock = port, limits, clock
        self.ttl, self.max_polls, self.poll_interval = ttl_seconds, max_polls, poll_interval
        self.async_feedback_interval = async_feedback_interval
        self.lock, self.failed = threading.RLock(), False
        self.stop_requested = threading.Event()
        self.journal = BoundedActionJournal(str(journal_path), 10000)
        try:
            for row in self.journal.records():
                if row["request"].get("executorSchema") != SCHEMA:
                    raise ValueError("journal_protocol_mismatch")
            for row in self.journal.interrupted():
                dispatched = row["phase"] == "dispatching"
                evidence = ({"outputBaseline": row["result"]["outputBaseline"]}
                            if dispatched and "outputBaseline" in (row.get("result") or {}) else {})
                evidence.update(retained_m4_preflight_evidence(row))
                self._save(row["commandId"], "outcome_unknown" if dispatched else "not_sent",
                           self._result(row["commandId"], "outcome_unknown" if dispatched else "not_sent",
                                        "executor_restarted", dispatched, **evidence))
        except BaseException:
            self.journal.close()
            raise

    def _now(self):
        now = self.clock.monotonic()
        if not finite(now) or now < 0:
            raise ValueError("invalid_clock")
        return now

    @staticmethod
    def _result(cid, state, reason, attempted=False, **extra):
        return dict(schemaVersion=SCHEMA, commandId=cid, executionState=state, reason=reason,
                    dispatchAttempted=attempted, automaticRetry=False, physicalArrivalVerified=False,
                    trainingEligible=False, **extra)

    def _save(self, cid, phase, result):
        try:
            self.journal.save(cid, phase, result)
        except BaseException:
            self.failed = True
            raise
        return copy.deepcopy(result)

    def propose(self, request):
        with self.lock:
            if self.failed:
                raise RuntimeError("journal_unavailable")
            r = self.limits.validate(request)
            fingerprint = hashlib.sha256(json.dumps(r, sort_keys=True, allow_nan=False).encode()).hexdigest()
            now = self._now()
            proposal = {"executorSchema": SCHEMA, "action": r, "createdMonotonic": now}
            if getattr(self.port, 'required_profile', None) == SEQUENCE_V2:
                proposal['sequenceProfile'] = SEQUENCE_V2
            if r['commandId'].startswith(M3_MEASUREMENT_PREFIXES):
                from learning.m3_trial import MeasurementLimits, verify_measurement
                from learning.action_journal import _resolutions
                if (type(self.limits) is not MeasurementLimits or verify_measurement(
                        self.journal.records(), _resolutions(self.journal.connection),
                        self.limits.proof, r['commandId']) != r):
                    raise ValueError('m3_maintenance_required')
                proposal['m3Review'] = copy.deepcopy(self.limits.proof)
            return self.journal.insert(r["commandId"], fingerprint,
                proposal, now+self.ttl,
                self._result(r["commandId"], "not_sent", "awaiting_confirmation"))

    def result(self, cid):
        with self.lock:
            try:
                row = self.journal.get(cid)
                return copy.deepcopy(row["result"]) if row else self._result(cid, "outcome_unknown", "not_found")
            except Exception:
                self.failed = True
                return self._result(cid, "outcome_unknown", "journal_unavailable")

    def _m4_preflight_evidence(self, request):
        evidence = getattr(self.port, 'm4_preflight_evidence', None)
        if isinstance(evidence, dict) and evidence.get('request') == request:
            return {'m4PreflightEvidence': copy.deepcopy(evidence)}
        return {}

    def confirm(self, cid, *, confirmed_request, dispatch_guard, motion_feedback=None, lookup_worker=None,
                recover_cancel_reads=False, feedback_deadline=None):
        """Caller must confirm the exact displayed request and supply a fresh gate.

        The guard runs after journal reservation and all preflight I/O, immediately
        before the submit callback. It must revalidate observation/M4 freshness and
        persistence, raising on failure. The finite pilot CLI supplies this guard.
        An optional prestarted read-only worker grants an exclusive per-action lease.
        While that GET is pending the owner continues checking motion feedback;
        only this owner may submit, cancel or update the command journal.
        feedback_deadline supplies the next mandatory feedback time on this clock.
        """
        with self.lock, ExitStack() as leases:
            if self.failed:
                return self._result(cid, "outcome_unknown", "journal_unavailable")
            row = None
            try:
                row, error = self.journal.reserve(cid)
                if error:
                    if row and error == "proposal_already_consumed":
                        return {**copy.deepcopy(row["result"]), "replayed": True}
                    if row and error in ("unresolved_outcome_unknown", "executor_busy"):
                        return self._save(cid,"not_sent",self._result(cid,"not_sent",error))
                    return self._result(cid, "not_sent", error)
                if motion_feedback is not None and not callable(motion_feedback):
                    raise ValueError('motion_feedback_callback_required')
                if feedback_deadline is not None and (not callable(feedback_deadline) or motion_feedback is None):
                    raise ValueError('invalid_feedback_deadline')
                if lookup_worker is not None and motion_feedback is None:
                    raise ValueError('asynchronous_lookup_requires_active_monitor')
                r = self.limits.validate(row["request"]["action"])
                if getattr(self.limits, 'check_reservation', None) is not None:
                    self.limits.check_reservation(row)
                v2 = getattr(self.port, 'required_profile', None) == SEQUENCE_V2
                if v2 or cid.startswith(V2_PREFIX) or 'sequenceProfile' in row['request']:
                    if (not v2 or row['request'].get('sequenceProfile') != SEQUENCE_V2
                            or getattr(self.limits, 'sequence_v2', False) is not True
                            or lookup_worker is None or motion_feedback is None or feedback_deadline is None
                            or recover_cancel_reads or self.port.allow_rolled_history is not True):
                        raise ValueError('sequence_monitor_required')
                measurement = cid.startswith(M3_MEASUREMENT_PREFIXES)
                if measurement:
                    from learning.m3_trial import MeasurementLimits, RECOVERY_PURPOSE
                    if (type(self.limits) is not MeasurementLimits or lookup_worker is None
                            or recover_cancel_reads or getattr(self.port, 'required_profile', None) != m3_measurement_profile(cid)
                            or getattr(self.port, 'allow_rolled_history', False) is not True):
                        raise ValueError('m3_live_feedback_required')
                    self.limits.verify_monitor(row['request'], motion_feedback, dispatch_guard, feedback_deadline)
                if canonical_request(confirmed_request) != r or not callable(dispatch_guard):
                    raise ValueError("explicit_matching_confirmation_required")
                def fresh():
                    if self.stop_requested.is_set():
                        raise InterruptedError("operator_stop_requested")
                    if not row["request"]["createdMonotonic"] <= self._now() < row["expiresAt"]:
                        raise ValueError("confirmation_expired_or_clock_regressed")
                fresh()
                lookup = None
                if lookup_worker is not None:
                    origin = self.port.transport.bases['controller']
                    lookup = leases.enter_context(lookup_worker.reserve(r,origin))
                http_receipts = getattr(self.limits, 'http_receipts', False) is True
                if (http_receipts != (getattr(lookup_worker, 'http_receipts', False) is True)
                        or http_receipts != (getattr(lookup, 'http_receipts', False) is True)):
                    raise ValueError('lookup_receipt_mode_changed')
                baseline = self.port.preflight(r)
                stream_ordinal = getattr(lookup, 'stream_ordinal', None)
                if stream_ordinal is not None and (
                        not v2 or stream_ordinal != row.get('sequenceOrdinal')
                        or stream_ordinal != self.port.sequence_count + 1):
                    raise ValueError('stream_ordinal_changed')
                if http_receipts and (
                        not v2 or stream_ordinal is not None or self.clock is not time
                        or self.poll_interval != .05 or self.async_feedback_interval != .02
                        or not re.fullmatch('[a-f0-9]{32}', self.port.host_clock_id)
                        or self.port.sequence_count + 1 != row.get('sequenceOrdinal')):
                    raise ValueError('http_lookup_receipt_unavailable')
                if stream_ordinal is not None or http_receipts:
                    _stream_capacity(r, baseline)
                if 'sequenceCursor' in row and (
                        baseline['verifiedOffSequence'] != row['sequenceCursor']
                        or self.port.sequence_count + 1 != row['sequenceOrdinal']):
                    raise ValueError('sequence_output_changed')
                if measurement:
                    self.limits.verify_initial_outputs(baseline, self.port.m3_preflight_status)
                rolled_history = getattr(self.port, "allow_rolled_history", False)
                baseline_evidence = ({"outputBaseline": {
                    "verifiedOffSequence": baseline["verifiedOffSequence"], "dropped": baseline["dropped"]}}
                    if rolled_history else {})
                baseline_evidence.update(self._m4_preflight_evidence(r))
                check_output = getattr(self.limits, "validate_preflight_output", None)
                if check_output is not None:
                    check_output(r, baseline_evidence.get("m4PreflightEvidence"))
                fresh()
            except Exception as exc:
                if row is None:
                    self.failed = True
                    return self._result(cid, "outcome_unknown", "journal_unavailable")
                return self._save(cid, "not_sent", self._result(cid, "not_sent", type(exc).__name__,
                    **self._m4_preflight_evidence(row['request']['action'])))
            # 마지막 검사에서 전송 요청의 변경을 발견해도 원래 예약 ID에 미전송을 기록한다.
            attempt = _Dispatch(r.copy(), baseline, baseline_evidence, rolled_history)
            try:
                # Reserve before the last gate. A crash here must never replay the command.
                self._save(cid, "dispatching", self._result(
                    cid, "outcome_unknown", "dispatch_reserved", True, **baseline_evidence))
                fresh()
                dispatch_guard(copy.deepcopy(r))
                if lookup is not None:
                    lookup.check_ready(self.port.transport.bases['controller'])
                fresh()
                if measurement:
                    self.limits.verify_dispatch_view(motion_feedback)
                    motion_feedback.verify_dispatch(r)
                    if (cid.startswith(M3_SAMPLE_PREFIX)
                            or row['request']['m3Review'].get('purpose') == RECOVERY_PURPOSE):
                        # An expired operator confirmation is a refusal before
                        # transmission. Once submit starts, preserve uncertainty.
                        if self.port.reserve_sample(copy.deepcopy(r)) is not True:
                            raise ValueError('m3_sample_confirmation_required')
                        # 예약 중 영상 여유가 줄거나 카메라 오류가 도착할 수 있다.
                        motion_feedback.verify_dispatch(r)
                    fresh()
                if getattr(self.limits, 'phase1_m3_pilot', False) is True:
                    self.limits.verify_prediction(r)
                    fresh()
                if getattr(self.limits, 'left_edge_review', False) is True:
                    self.limits.verify_left_review(r, motion_feedback, feedback_deadline)
                    fresh()
                if getattr(self.limits, 'm3_agreement', False) is True:
                    self.limits.verify_agreement(r, motion_feedback, feedback_deadline)
                    fresh()
                attempt.started = self._now()
                ack = self.port.submit(r)
                received = self._now()
                record = self._accept(attempt, ack, received)
                return self._monitor(attempt, record, received, motion_feedback, lookup, feedback_deadline)
            except BaseException as exc:
                if self.failed:
                    raise
                result = self._handle_failure(attempt, exc, recover_cancel_reads)
                if not isinstance(exc, Exception):
                    raise
                return result

    def _accept(self, attempt, ack, received):
        if received < attempt.started:
            raise ValueError("clock_regressed")
        if not isinstance(ack, dict) or ack.get("accepted") is not True or ack.get("code") not in ("accepted", "duplicate"):
            raise ValueError("acceptance_unverified")
        # An earlier action cannot be assigned this submission's time bounds.
        if ack["code"] != "accepted":
            raise ValueError("unexpected_controller_duplicate")
        record = checked_record(ack.get("record"), attempt.request)
        if getattr(self.port, 'required_profile', None) == SEQUENCE_V2 and (
                record['ordinal'] != self.port.sequence_count+1 or record['state'] != 'running'):
            raise ValueError('sequence_start_unverified')
        attempt.identity = (record["ordinal"], record["startedAtMs"])
        attempt.start_bounds = self._bounds(attempt.started, received, "submit_round_trip")
        return record

    def _monitor(self, attempt, record, received, motion_feedback, lookup, feedback_deadline):
        deadline = attempt.started + attempt.request["durationMs"]/1000 + 1.0
        polls = _ActionPolls(lookup)
        while True:
            if self.stop_requested.is_set():
                raise InterruptedError("operator_stop_requested")
            if record["state"] in KNOWN_TERMINAL:
                return self._finish(attempt, record, received,
                                    stream_terminal=getattr(lookup, 'stream_ordinal', None) is not None
                                    and not (attempt.planned_stop or attempt.visual_cancel))
            checked_at = self._now()
            if record["state"] != "running" or checked_at >= deadline or polls.exhausted(self.max_polls):
                raise TimeoutError("terminal_not_confirmed")
            if motion_feedback is not None:
                decision = motion_feedback(copy.deepcopy(attempt.request), attempt.start_bounds['latest'])
                if decision == 'planned_stop' and getattr(self.port, 'required_profile', None) == SEQUENCE_V2:
                    record, received = self._planned_stop(attempt, polls.pending is not None)
                    continue
                if decision not in ('continue', 'cancel'):
                    raise ValueError('invalid_motion_feedback')
                if decision == 'cancel':
                    record, received = self._visual_cancel(attempt, polls.pending is not None)
                    continue

            feedback_by = feedback_deadline() if feedback_deadline is not None else None
            if feedback_deadline is not None and (not finite(feedback_by) or feedback_by <= checked_at):
                raise ValueError('invalid_feedback_deadline')
            try:
                if not polls.ready(self, checked_at, deadline, feedback_by):
                    continue
                attempt.read_stage = 'action_lookup'
                observed = polls.read(self.port, attempt.request)
                attempt.read_stage = None
                record = checked_record(observed, attempt.request)
                if (record["ordinal"], record["startedAtMs"]) != attempt.identity:
                    raise ValueError("action_identity_changed")
            except Exception as exc:
                if getattr(lookup, 'lookup_started', None) is None:
                    raise
                # 준비 단계와 시각 중단은 제외하고, 실제 조회의 IPC·수신·ACK 대조 실패만 기록한다.
                attempt.read_stage = 'action_lookup'
                ack_key = 'lookupAck' if lookup.http_receipts else 'streamAck'
                attempt.evidence['startHostBounds'] = attempt.start_bounds
                attempt.evidence[ack_key] = dict(ordinal=attempt.identity[0], startedAtMs=attempt.identity[1])
                if isinstance(exc, TransientDeviceReadError) and hasattr(exc, 'lookup_failure'):
                    raise
                error = lookup.timed_error()
                error.lookup_failure['poll'] = polls.count
                raise error from exc
            if getattr(lookup, 'lookup_started', None) is not None:
                lookup.lookup_started = None
            previous, received = received, self._now()
            if received < previous:
                raise ValueError("clock_regressed")

    def _reserve_cancel(self, attempt, result):
        """A live M3 stop must still be attempted if its reservation cannot be saved."""
        request = attempt.request
        cid = request['commandId']
        try:
            self._save(cid, 'outcome_unknown', result)
        except BaseException:
            if (attempt.started is not None and self.failed and (cid.startswith(M3_MEASUREMENT_PREFIXES)
                    or getattr(self.port, 'required_profile', None) == SEQUENCE_V2)):
                # Dispatch was durably reserved. Keep it unresolved even on a stop ACK.
                try:
                    self.port.cancel(request)
                except Exception:
                    pass  # Never repeat a stop whose reply may have been lost.
            raise

    def _planned_stop(self, attempt, outstanding):
        # The journal reservation also consumes the stop on a lost HTTP reply.
        attempt.planned_stop = True
        cid = attempt.request['commandId']
        self._reserve_cancel(attempt, self._result(
            cid, 'outcome_unknown', 'planned_stop_reserved', True,
            plannedStopAttempted=True, plannedStopConfirmed=False, **attempt.evidence))
        attempt.cancel_timing['lookupOutstandingAtStop'] = outstanding
        started = self._now()
        reply = self.port.planned_stop(attempt.request)
        received = self._now()
        attempt.cancel_timing['stopHostBounds'] = self._bounds(started, received, 'stop_round_trip')
        record = checked_record(reply, attempt.request)
        if (received < started or (record['ordinal'], record['startedAtMs']) != attempt.identity
                or record['state'] != 'completed'):
            raise ValueError('planned_stop_unverified')
        if (record['reason'] == 'duration_elapsed' and record['commandId'].startswith(V2_PREFIX)
                and record['kind'] == 'pulse' and reply.get('cancelApplied') is False):
            # stopTarget checks the timer first. The same ID completed before the stop applied.
            attempt.cancel_timing['plannedStopApplied'] = False
        elif reply.get('cancelApplied') is not True or record['reason'] != 'planned_stop':
            raise ValueError('planned_stop_unverified')
        return record, received

    def _visual_cancel(self, attempt, outstanding):
        # Reserve the single cancellation before I/O, including when its reply is lost.
        attempt.visual_cancel = True
        cid = attempt.request['commandId']
        self._reserve_cancel(attempt, self._result(
            cid, 'outcome_unknown', 'visual_cancel_reserved', True,
            cancelAttempted=True, cancelConfirmed=False, **attempt.evidence))
        attempt.cancel_timing['lookupOutstandingAtCancel'] = outstanding
        started = self._now()
        reply = self.port.cancel(attempt.request)
        received = self._now()
        attempt.cancel_timing['cancelHostBounds'] = self._bounds(started, received, "cancel_round_trip")
        record = checked_record(reply, attempt.request)
        if (received < started or (record['ordinal'], record['startedAtMs']) != attempt.identity
                or record['state'] not in KNOWN_TERMINAL):
            raise ValueError('visual_cancel_unverified')
        if (getattr(self.port, 'required_profile', None) == SEQUENCE_V2
                and record['reason'] == 'duration_elapsed'):
            if reply.get('cancelApplied') is not False:
                raise ValueError('inconsistent_timer_cancel')
            attempt.cancel_timing['cancelApplied'] = False
        if reply.get('cancelApplied') is True:
            attempt.applied_cancel = record
        return record, received

    def _finish(self, attempt, record, received, *, stream_terminal=False):
        timer_first = attempt.planned_stop and attempt.cancel_timing.get('plannedStopApplied') is False
        if (record['reason'] == 'planned_stop') != (attempt.planned_stop and not timer_first):
            raise ValueError('unowned_planned_stop')
        attempt.read_stage = 'terminal_outputs'
        log = self.port.outputs()
        attempt.read_stage = None
        output = selected_outputs(log, record, attempt.baseline, allow_rolled_history=attempt.rolled_history)
        if getattr(self.port, 'required_profile', None) == SEQUENCE_V2:
            check_v2_shoulder(record, output['entries'])
        end = self._bounds(attempt.started, received, "terminal_round_trip")
        if stream_terminal:
            end['evidenceRef'] = 'host-journal:http-submit-mbr1-terminal'
        action = _action_evidence(attempt.request, record, output, attempt.start_bounds, end)
        cid = attempt.request['commandId']
        result = self._result(cid, "known_terminal", "controller_output_off", True, action=action,
                              **self._m4_preflight_evidence(attempt.request))
        if attempt.planned_stop:
            result.update(plannedStopAttempted=True, plannedStopConfirmed=not timer_first, **attempt.cancel_timing)
            if timer_first and not timer_won_planned_stop(result):
                raise ValueError('timer_stop_evidence_inconsistent')
        if attempt.visual_cancel:
            confirmed = (attempt.applied_cancel is not None
                         and record['state'] == record['reason'] == 'cancelled')
            result.update(cancelAttempted=True, cancelConfirmed=confirmed, **attempt.cancel_timing)
        saved = self._save(cid, "known_terminal", result)
        if attempt.visual_cancel and getattr(self.port, 'required_profile', None) == SEQUENCE_V2:
            # A late veto still ends this executor, even if the timer won.
            self.stop_requested.set()
        return saved

    def _handle_failure(self, attempt, exc, recover_cancel_reads):
        request = attempt.request
        cid = request['commandId']
        attempted = attempt.started is not None
        phase = "outcome_unknown" if attempted else "not_sent"
        evidence = attempt.evidence if attempted else {
            k: v for k, v in attempt.evidence.items() if k == 'm4PreflightEvidence'}
        result = self._result(cid, phase, type(exc).__name__, attempted, **evidence)
        if attempt.read_stage == 'action_lookup' and hasattr(exc, 'lookup_failure'):
            result['lookupFailure'] = exc.lookup_failure
        if attempt.planned_stop:
            result.update(plannedStopAttempted=True, plannedStopConfirmed=False, **attempt.cancel_timing)
            return self._save(cid, phase, result)
        if attempt.visual_cancel:
            result.update(cancelAttempted=True, cancelConfirmed=False, **attempt.cancel_timing)
        elif attempted and (cid.startswith(M3_MEASUREMENT_PREFIXES)
                            or getattr(self.port, 'required_profile', None) == SEQUENCE_V2):
            # Reserve the stop together with the failed submit/lookup, before any other journal I/O.
            result.update(cancelAttempted=True, cancelConfirmed=False)
            self._reserve_cancel(attempt, result)
            return self._send_cancel(cid, request, result)
        result = self._save(cid, phase, result)
        if not attempted:
            return result
        if not attempt.visual_cancel:
            result = self.cancel(cid)
        if (recover_cancel_reads is not True or request['kind'] != 'pulse' or not attempt.rolled_history
                or not attempt.read_stage or attempt.identity is None
                or not isinstance(exc, (OSError, TransientDeviceReadError)) or self.stop_requested.is_set()):
            return result
        cancelled = attempt.applied_cancel
        if result.get('cancelApplied'):
            cancelled = result.get('cancelRecord')
        if cancelled is None or (cancelled['state'], cancelled['reason']) != ('cancelled', 'cancelled'):
            return result
        return self._recover_after_cancel_read(
            request, attempt.identity, cancelled, attempt.baseline, attempt.start_bounds,
            {**result, 'cancelRecord': cancelled, 'cancelConfirmed': True}, attempt.read_stage)

    def _recover_after_cancel_read(self, request, identity, cancelled, baseline, start, unknown, stage):
        """One bounded read sequence for an already acknowledged and cancelled action."""
        cid = request['commandId']
        try:
            record = checked_record(self.port.lookup(request), request)
            if record != cancelled or (record['ordinal'], record['startedAtMs']) != identity:
                raise ValueError('cancelled_record_changed')
            output = selected_outputs(self.port.outputs(), record, baseline, allow_rolled_history=True)
            entries = output['entries']
            driven = [i for i, e in enumerate(entries) if e['pwm']]
            pwm = request['pwm']
            if not driven or any(not 0 < entries[i]['pwm']*pwm <= pwm*pwm for i in driven):
                raise ValueError('cancel_recovery_output_direction_or_limit')
            off = next(e for e in entries[driven[-1]+1:] if e['motor'] == request['motor'] and e['pwm'] == 0)
            if (off['atMs']-record['startedAtMs']) % 2**32 > request['durationMs']+1:
                raise ValueError('cancel_recovery_output_deadline_exceeded')
            cursor = output['entries'][-1]['sequence']
            self.port.verify_armed_off(request['bootId'], cursor)
            if self.stop_requested.is_set():
                raise InterruptedError('operator_stop_requested')
            end = self._bounds(start['earliest'], self._now(), 'verified_off_recovery')
        except Exception as exc:
            return self._save(cid, 'outcome_unknown', {**unknown, 'failedReadStage': stage,
                                                       'recoveryReadError': type(exc).__name__})
        action = _action_evidence(request, record, output, start, end)
        recovered = self._result(cid, 'known_terminal', 'controller_output_off', True,
                                 action=action, cancelAttempted=True, cancelConfirmed=True,
                                 recoveredAfterReadError=True, failedReadStage=stage,
                                 originalReadError=unknown['reason'],
                                 **{k: unknown[k] for k in ('cancelHostBounds','lookupOutstandingAtCancel','lookupFailure')
                                    if k in unknown})
        return self._save(cid, 'known_terminal', recovered)

    def _bounds(self, start, end, method):
        return dict(clockId=self.port.host_clock_id, earliest=start, latest=end,
                    method=method, evidenceRef="host-journal:causal-http")

    def request_stop(self):
        """Signal cancellation without waiting for the executor lock or blocking I/O."""
        self.stop_requested.set()

    def cancel(self, cid):
        with self.lock:
            if self.failed:
                return self._result(cid, "outcome_unknown", "journal_unavailable")
            # Only the live measurement owns this stop. After a disk failure the
            # persisted row cannot tell whether an emergency stop was sent.
            if isinstance(cid, str) and cid.startswith(M3_MEASUREMENT_PREFIXES):
                return self.result(cid)
            row = self.journal.get(cid)
            if (row is None or row["phase"] != "outcome_unknown" or row["result"].get("cancelAttempted")
                    or row["request"].get("sequenceProfile") == SEQUENCE_V2):
                return self.result(cid)
            result = {**row["result"], "cancelAttempted": True, "cancelConfirmed": False}
            self._save(cid, "outcome_unknown", result)
            return self._send_cancel(cid, row["request"]["action"], result)

    def _send_cancel(self, cid, request, result):
        ack = result.get('streamAck', result.get('lookupAck'))
        started = None
        if ack is not None:
            try:
                started = self._now()
            except Exception:
                pass  # 시계 검증 실패로 유일한 취소 전송을 건너뛰지 않는다.
        try:
            reply = self.port.cancel(request)
            if ack is not None:
                received = self._now()
                if started is None or received < started:
                    raise ValueError('clock_regressed')
                result['cancelHostBounds'] = self._bounds(started, received, 'cancel_round_trip')
            record = checked_record(reply, request)
            if reply.get('cancelApplied') is True:
                result['cancelApplied'] = True
            confirmed = record["state"] in KNOWN_TERMINAL and record["outputOff"]
            if ack is not None:
                confirmed = (confirmed and result.get('cancelApplied') is True
                             and record['state'] == record['reason'] == 'cancelled'
                             and all(record[key] == value for key, value in ack.items()))
            result.update(cancelConfirmed=confirmed, cancelRecord=record)
        except Exception as exc:
            result["cancelError"] = type(exc).__name__
        return self._save(cid, "outcome_unknown", result)

    def inspect(self, cid):
        """Read controller evidence without clearing unknown, retrying, or re-arming."""
        with self.lock:
            row = self.journal.get(cid)
            if row is None:
                return self._result(cid, "outcome_unknown", "not_found")
            try:
                record = checked_record(self.port.lookup(row["request"]["action"]), row["request"]["action"])
                return {**self.result(cid), "inspectionRecord": record, "journalChanged": False}
            except Exception as exc:
                return {**self.result(cid), "inspectionError": type(exc).__name__, "journalChanged": False}

    def close(self):
        with self.lock:
            self.journal.close()
