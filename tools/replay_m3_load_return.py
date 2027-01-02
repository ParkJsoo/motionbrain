"""V2 수동 M3 시연의 저장 원본을 재생한다. 제어기 접속이나 명령 전송은 없다."""
import argparse
import json
from itertools import takewhile
from pathlib import Path

import numpy as np

from learning import perception_replay as capture
from learning import postclose_cycle as cycle
from learning.action_execution import SEQUENCE_V2, finite, output_snapshot_cursor
from learning.action_journal import digest
from learning.action_port import BoundedActionHTTP
from learning.artifacts import _decode_json
from learning.device_adapter import DeviceReadError
from learning.dual_view_capture import verified
from learning.m3_load_return import assess_m3_return, assess_manual_opening, hold, require
from learning.m4_round_trip import STEP, sensor_degrees
from learning.supervised_transport import SequencePort


def _initial_off(entries, uptime):
    """보존된 마지막 축별 출력이 시작 IDLE 조회와 모순되면 중단한다."""
    require(type(uptime) is int and 0 <= uptime < 2**32, 'invalid_initial_clock')
    latest = {}
    previous = 0
    for e in entries:
        require(all(type(e[k]) is int for k in ('atMs', 'motor', 'pwm'))
                and previous <= e['atMs'] <= uptime and 1 <= e['motor'] <= 5
                and abs(e['pwm']) <= 255, 'invalid_initial_write')
        latest[e['motor']] = e['pwm']
        previous = e['atMs']
    require(not any(latest.values()), 'initial_output_not_off')


def _new_entries(before, snapshots, log):
    """인접한 두 원장이 실제로 겹치고 보존된 출력 내용이 같을 때만 이어 붙인다."""
    boot, cursor = before['boot'], before['cursor']
    base = before['ring']
    require(type(cursor) is int and cursor == output_snapshot_cursor(base), 'output_gap')
    entries = []
    rings = (base, *snapshots, log)
    for ring in rings:
        require(ring['evidence'] == 'driver_write' and ring['bootId'] == boot
                and ring['clockDomain'] == 'controller_boot_millis', 'wrong_output_source')
    for ring in rings[1:]:
        end = output_snapshot_cursor(ring)
        require(base['dropped'] <= ring['dropped'] < cursor < end, 'output_gap')
        shared = cursor-ring['dropped']
        require(digest(base['entries'][-shared:]) == digest(ring['entries'][:shared]),
                'output_history_changed')
        entries.extend(ring['entries'][shared:])
        base, cursor = ring, end
    return entries


def _manual_write(entry, previous):
    require(all(type(entry[k]) is int for k in ('motor', 'atMs', 'pwm', 'actionOrdinal'))
            and entry['actionOrdinal'] == 0 and previous <= entry['atMs'] < 2**32
            and abs(entry['pwm']) <= 255
            and entry['reason'] == ('driver_write' if entry['pwm'] else 'forced_off'),
            'invalid_manual_write')
    return entry['atMs']


def _outputs(before, log, *, snapshots=(), through_opening=False):
    boot, cursor = before['boot'], before['cursor']
    entries = _new_entries(before, snapshots, log)
    BoundedActionHTTP.verify_off_cursor(before['state'], boot, cursor, state='IDLE')
    stops = [dict(stage='table', cursor=cursor, samples=[])]
    writes = {}
    previous = before['state']['uptimeMs']
    require(finite(before['at']), 'invalid_initial_clock')
    _initial_off(before['ring']['entries'], previous)
    active = None
    for i, e in enumerate(entries):
        seq, motor, pwm = (e[k] for k in ('sequence', 'motor', 'pwm'))
        previous = _manual_write(e, previous)
        prior = stops[-1]['stage']
        if prior == 'opening':
            # 다음 쓰기가 STOP이든 새 동작이든 첫 개방의 관측을 여기서 끝낸다.
            stops[-1]['nextMs'] = previous
            break
        if motor == 1 and not pwm and prior != 'table' and (active is None or active[0] == 3):
            # M3 도중의 전체 정지는 완료된 M3 정지 창을 만들지 않는다.
            group = entries[i:i+5]
            require(len(group) == 5, 'incomplete_manual_stop')
            if active is None:
                stops[-1]['nextMs'] = previous
            for axis, write in enumerate(group, 1):
                previous = _manual_write(write, previous)
                require(write['motor'] == axis and not write['pwm'], 'invalid_manual_stop')
            if active is not None or prior != 'lower':
                stops[-1]['interrupted'] = True
            active = None
            break
        if active is None:
            stops[-1]['nextMs'] = previous
            if prior == 'lower' and motor == 1 and pwm > 0:
                if not through_opening:
                    break
                stage, active = 'opening', cycle.ACTIONS['gripper/open']
            elif prior == 'table' or (prior == 'close' and motor == 1 and pwm < 0):
                stage, active = 'close', cycle.ACTIONS['gripper/close']
            elif prior == 'close' or (prior == 'lower' and pwm < 0):
                stage, active = 'lift', cycle.ACTIONS['elbow/up']
            else:
                stage, active = 'lower', cycle.ACTIONS['elbow/down']
            require(pwm != 0, 'unexpected_stop')
        require(motor == active[0] and pwm*active[1] >= 0, 'not_manual_m3_sequence')
        writes[seq] = e
        if not pwm:
            stops.append(dict(stage=stage, cursor=seq, offMs=previous, samples=[]))
            active = None
    if through_opening:
        require(active is None and stops[-1]['stage'] == 'opening', 'complete_manual_opening_required')
        start = stops[-2]['cursor'] + 1
        stops[-1]['driver'] = [writes[k] for k in range(start, stops[-1]['cursor']+1)]
        return stops, writes
    require(active is None and (stops[-1]['stage'] in ('close', 'lower')
                                or stops[-1].get('interrupted')), 'incomplete_m3_return')
    return stops, writes


def _readback(row, boot, cursor, writes):
    s = row['state']
    proof, ms = s['outputProof'], s['uptimeMs']
    k = proof['sequenceAfter']
    require(s['schemaVersion'] == 'collection.v1' and proof['schemaVersion'] == 'driver_cursor.v1'
            and type(proof['sequenceBefore']) is int
            and type(ms) is int and 0 <= ms < 2**32 and type(k) is int and k >= cursor
            and proof['bootId'] == boot and proof['stable'] is True
            and proof['sequenceBefore'] == k and (k == cursor or k in writes)
            and (k == cursor or writes[k]['atMs'] <= ms)
            and (k+1 not in writes or ms <= writes[k+1]['atMs']), 'status_cursor_mismatch')
    if k != cursor and writes[k]['pwm']:
        e = writes[k]
        require(s['motorEnabled'] is True and s['state'] == 'ARMED'
                and set(s['motors']) == {f'M{i}' for i in range(1, 6)}
                and all(type(s['motors'][f'M{i}']['speed']) is int
                        and s['motors'][f'M{i}']['enabled'] is (i == e['motor'])
                        and s['motors'][f'M{i}']['speed'] == (e['pwm'] if i == e['motor'] else 0)
                        for i in range(1, 6)), 'manual_drive_mismatch')
        return None
    require(s['state'] in ('ARMED', 'IDLE'), 'invalid_stop_state')
    BoundedActionHTTP.verify_off_cursor(s, boot, k, state=s['state'])
    a = s['shoulderAngle']
    angle = SequencePort._shoulder_angle(s)
    require(a['active'] is False and type(a['ageMs']) is int
            and abs(sensor_degrees(a['raw'])-angle) <= .00501
            and finite(a['rawDeg']) and abs(a['rawDeg']-a['raw']*STEP) <= .00501, 'invalid_m4_raw')
    return dict(start=row['start'], end=row['end'], deg=angle, raw=a['raw'])


def align(before, log, readings, *, snapshots=(), through_opening=False):
    """제어기 시계 오프셋은 닫기 전에 고정한다. 이후 조회는 구간 일치 여부만 검사한다."""
    stops, writes = _outputs(before, log, snapshots=snapshots, through_opening=through_opening)
    boot, cursor = before['boot'], before['cursor']
    initial = list(takewhile(lambda r: r['state']['outputProof']['sequenceAfter'] == cursor, readings))
    require(len(initial) >= 2, 'initial_clock_missing')
    lo = max(r['start']-(r['state']['uptimeMs']+1)/1000 for r in initial)
    hi = min(r['end']-r['state']['uptimeMs']/1000 for r in initial)
    require(finite(lo) and finite(hi) and lo <= hi and initial[-1]['end'] < lo+stops[0]['nextMs']/1000
            and lo+before['state']['uptimeMs']/1000 <= before['at'],
            'initial_clock_unverified')
    by_cursor = {}
    for i, stop in enumerate(stops):
        if i:
            # 두 영상의 원시각 범위가 모두 이 안에 있어야 구동 중 관측으로 분류한다.
            stop['driveAfter'] = hi+(stops[i-1]['nextMs']+1)/1000
            stop['driveUntil'] = lo+stop['offMs']/1000
        stop['after'] = hi+(stop['offMs']+1)/1000 if 'offMs' in stop else before['at']
        stop['until'] = lo+stop['nextMs']/1000 if 'nextMs' in stop else readings[-1]['end']
        by_cursor[stop['cursor']] = stop
    previous = before['at']
    consistent_lo, consistent_hi = lo, hi
    last_ms, last_k = before['state']['uptimeMs'], cursor
    for r in readings:
        start, end = r['start'], r['end']
        require(finite(start) and finite(end) and previous < start <= end, 'status_time_mismatch')
        if end > stops[-1]['until']:
            break
        state = r['state']
        ms, k = state['uptimeMs'], state['outputProof']['sequenceAfter']
        consistent_lo = max(consistent_lo, start-(ms+1)/1000)
        consistent_hi = min(consistent_hi, end-ms/1000)
        require(last_ms < ms and last_k <= k and consistent_lo <= consistent_hi, 'status_time_mismatch')
        previous, last_ms, last_k = end, ms, k
        sample = _readback(r, boot, cursor, writes)
        if sample is None:
            continue
        stop = by_cursor[k]
        # 펌웨어가 uptimeMs를 기록한 뒤 별도의 millis()로 ageMs를 계산한다.
        # 두 호출 간 간격을 알 수 없으므로 수신 완료 시각에서 상한을 구한다.
        age = state['shoulderAngle']['ageMs']
        sample.update(earliest=lo+(ms-age-1)/1000, latest=end-max(0, age-1)/1000)
        if start > stop['after'] and end <= stop['until'] and sample['earliest'] > stop['after']:
            stop['samples'].append(sample)
    return stops


def _rows(folder, plan, stops, height, *, since=None):
    bindings = {}
    for path in folder.glob('gripper*/capture-*/source-binding.json'):
        b = capture.read(path)
        key = b['record']['frame']['frameId']
        require(key not in bindings, 'duplicate_binding')
        bindings[key] = path.parent, b
    reference, held = [], []
    initial = stops[0]['samples']
    final_close = next(s for s in reversed(stops) if s['stage'] == 'close')
    require(len(initial) >= 2, 'no_table_stop')
    previous = None
    for line in (folder/'decisions.jsonl').read_bytes().splitlines():
        v = _decode_json(line)
        if v['decidedAt'] > stops[-1]['until']:
            break
        prior = v['previousPair']
        if previous is not None:
            require(all(previous[k] == prior[k] for k in ('frameId', 'nearFrameId', *cycle.CLOCKS)),
                    'pair_discontinuity')
            cycle._sequence(previous, v)
        else:
            require(prior is None, 'missing_first_pair')
        previous = v
        if since is not None and v['decidedAt'] <= since:
            continue
        start = min(v[k]['sourceEarliest'] for k in cycle.CLOCKS)
        if (start > initial[0]['end'] and v['decidedAt'] <= stops[0]['until']
                and max(v[k]['sourceLatest'] for k in cycle.CLOCKS) < initial[-1]['start']):
            reference.append(v)
        elif start > final_close['after'] + cycle.M4_SETTLE_SECONDS:
            held.append(v)
    rows = []
    for v in reference[-3:]+held:
        side, _, hashes = capture.images(folder, plan, bindings, v)
        raw = verified(bindings[v['nearFrameId']][0]/'esp32-frame.jpg', hashes['near'])
        # 원본·시계 검증 실패는 전파한다. 턱이나 물체가 가려진 프레임도 순서에서 빼지 않는다.
        rgb = np.asarray(side.convert('RGB'))
        try:
            row = cycle.prism_pair(rgb, raw, height, plan['external']['viewConfigurationId'], v)
        except ValueError as exc:
            reason = str(exc)
            if not (reason.startswith('near_') or reason == 'missing_or_ambiguous_prism'):
                raise
            row = {key: v[key] for key in (*cycle.CLOCKS, 'decidedAt', 'frameId', 'nearFrameId',
                                            'activeCommandId', 'activeAcknowledgedAt',
                                            'unsafeMotionCommandId', 'closeCommandId')}
            row['perceptionIssue'] = reason
            if reason.startswith('near_'):
                view_id = plan['external']['viewConfigurationId']
                row.update(schema=cycle.SCHEMA, viewId=view_id, referenceHeight=height,
                           external=cycle.prism_external(rgb, height, view_id), nearSha256=hashes['near'])
                for key in ('sideObservationMode', 'nearObservationMode', 'fault'):
                    if key in v:
                        row[key] = v[key]
        rows.append(row)
    return rows


def load_observations(folder, before, log, readings, height, *, snapshots=(), pre_lift_only=False):
    plan = capture.read(folder/'plan.json')
    require(plan['controllerBootId'] == before['boot'] and plan['controllerProfile'] == SEQUENCE_V2
            and not (folder/'actions.jsonl').exists(), 'manual_v2_capture_required')
    stops = align(before, log, readings, snapshots=snapshots)
    if pre_lift_only:
        # 전체 출력 이력으로 첫 들기의 시작 경계만 확정한다. 분할 닫기는 한 파지로 유지한다.
        stops = list(takewhile(lambda s: s['stage'] in ('table', 'close'), stops))
        require(len(stops) >= 2 and stops[-1]['stage'] == 'close', 'missing_close')
    return stops, _rows(folder, plan, stops, height)


def replay(folder, before, log, readings, height, *, snapshots=(), manual_opening=False, pre_lift_only=False):
    require(not (manual_opening and pre_lift_only), 'incompatible_replay_stages')
    snapshots = tuple(snapshots)
    stops, rows = load_observations(folder, before, log, readings, height, snapshots=snapshots,
                                    pre_lift_only=pre_lift_only)
    report = assess_m3_return(stops, rows)
    if pre_lift_only:
        report['scope'] = 'pre_lift_only'
    if manual_opening:
        # 개방 뒤 원본이나 조회가 손상돼도 개방 직전까지의 판정은 보존한다.
        try:
            extended = align(before, log, readings, snapshots=snapshots, through_opening=True)
            require(extended[:-1] == stops, 'changed_return_history')
            tail = _rows(folder, capture.read(folder/'plan.json'), extended, height, since=stops[-1]['until'])
            report['manualOpening'] = assess_manual_opening(report, extended, rows, tail)
        except (KeyError, ValueError, TypeError, IndexError, OSError, DeviceReadError,
                AttributeError, OverflowError) as exc:
            reason = str(exc) if isinstance(exc, ValueError) and str(exc).isidentifier() else 'invalid_opening'
            report['manualOpening'] = dict(imageTransitionAccepted=False, reason=reason)
    return report


def _ring(path):
    snapshot = capture.read(path)
    return snapshot.get('ring', snapshot)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--before', required=True, type=Path)
    parser.add_argument('--output-snapshot', required=True, type=Path)
    parser.add_argument('--intermediate-snapshot', type=Path, action='append', default=[],
                        help='시작과 최종 출력 기록 사이의 원장. 저장 순서대로 반복 지정한다.')
    parser.add_argument('--readback', required=True, type=Path)
    parser.add_argument('--reference-height', required=True, type=int)
    stages = parser.add_mutually_exclusive_group()
    stages.add_argument('--manual-opening', action='store_true', help='하강 직후 수동 M1 개방 한 구간을 따로 대조한다.')
    stages.add_argument('--pre-lift-only', action='store_true', help='출력 이력 대조 후 첫 들기 전까지의 영상만 판독한다.')
    args = parser.parse_args()
    try:
        report = replay(args.capture, capture.read(args.before), _ring(args.output_snapshot),
                        [_decode_json(line) for line in args.readback.read_bytes().splitlines()],
                        args.reference_height, snapshots=[_ring(p) for p in args.intermediate_snapshot],
                        manual_opening=args.manual_opening, pre_lift_only=args.pre_lift_only)
    except (KeyError, ValueError, TypeError, IndexError, OSError, DeviceReadError,
            AttributeError, OverflowError) as exc:
        report = hold(str(exc) if isinstance(exc, ValueError) and str(exc).isidentifier() else 'invalid_replay')
    print(json.dumps(report, ensure_ascii=False, allow_nan=False))


if __name__ == '__main__':
    main()
