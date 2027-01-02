"""기존 수동 시연의 하강 전후 영상과 정지 M4를 대조한다. 장치 입출력은 없다."""
import argparse
import json
from pathlib import Path

import numpy as np

from learning.action_execution import finite
from learning.device_adapter import DeviceReadError
from learning.dual_view_capture import manual_pair_sources, verified
from learning.dual_view_policy import ACTIONS
from learning.postclose_cycle import (LEGACY_SIDE_VIEW, assess_load_return, assess_transition, prism_pair)
from learning.supervised_transport import SequencePort
from learning.table_support import assess_table_support

READ_ERRORS = (ValueError, IndexError, TypeError, KeyError, OSError, DeviceReadError, AttributeError, OverflowError)


def _read(path):
    return json.loads(path.read_bytes())


def _idle_angles(records, lo, hi):
    """과거 /status에서 원시각도 수신도 해당 정지 구간 안인 5축 OFF 표본만 쓴다."""
    result = []
    previous = lo
    for record in records:
        if record.get('path') != '/status' or 'response' not in record:
            continue
        start = record.get('startedAt')
        if not finite(start):
            raise ValueError('invalid_status_time')
        if not lo < start < hi:
            continue
        end = record.get('receivedAt')
        if not finite(end) or end < start:
            raise ValueError('invalid_status_time')
        if end >= hi:
            continue
        state = record['response']
        sensor = state['shoulderAngle']
        age = sensor['ageMs']
        motors = state['motors']
        if (state.get('state') not in ('ARMED', 'IDLE') or state.get('motorEnabled') is not False
                or sensor['active'] is not False
                or set(motors) != {f'M{i}' for i in range(1, 6)}
                or any(m['enabled'] is not False or type(m['speed']) is not int or m['speed'] != 0
                       for m in motors.values())):
            raise ValueError('manual_output_not_off')
        if type(age) is not int or not 0 <= age <= 150:
            raise ValueError('invalid_sensor_age')
        earliest = start-(age+1)/1000
        if earliest <= lo:
            continue
        if earliest <= previous:
            raise ValueError('unordered_m4_samples')
        previous = end
        angle = SequencePort._shoulder_angle(state)
        raw, offset = sensor['raw'], sensor['mountOffsetDeg']
        if (type(raw) is not int or not 0 <= raw < 4096 or not finite(offset)
                or round(abs((raw*360/4096+offset) % 360-angle), 10) > .005):
            raise ValueError('invalid_m4_reading')
        result.append(angle)
    return result


def _interval(actions, i, audit):
    event = actions[i]
    writes = event['evidence']['driverWrites']
    # 비교하려는 출력까지 대조한다. 이후 해제의 원본 오류를 이전 판단에 섞지 않는다.
    prefix = [w for a in actions[:i+1] for w in a['evidence']['driverWrites']]
    source = audit['driverWrites']
    if (not prefix or prefix != source[:len(prefix)] or
            any(b['entry']['sequence'] != a['entry']['sequence']+1 for a, b in zip(prefix, prefix[1:]))):
        raise ValueError('manual_output_history_changed')
    for action in actions[:i+1]:
        command = action['command']
        motor, sign = ACTIONS[f"{command['joint']}/{command['direction']}"]
        trace = action['evidence']['driverWrites']
        if (action['motor'] != motor or len(trace) < 2 or trace[-1]['entry']['pwm'] != 0
                or any(w['entry']['motor'] != motor for w in trace)
                or any(sign*w['entry']['pwm'] <= 0 for w in trace[:-1])):
            raise ValueError('manual_drive_mismatch')
    last = writes[-1]
    press = actions[i+1]['press']
    hits = [v for v in audit['uiAssociations'] if v['event']['sequence'] == press['domSequence']]
    if (len(hits) != 1 or hits[0]['event']['eventType'] != 'mousedown'
            or hits[0]['estimatedHostInterval'] != press['hostBounds']):
        raise ValueError('manual_press_changed')
    lo = last['hostInterval'][1]
    hi, latest = press['hostBounds']
    if (not all(map(finite, (lo, hi, latest))) or not 0 <= lo < hi <= latest
            or latest > source[len(prefix)]['hostInterval'][1]):
        raise ValueError('invalid_manual_stop')
    return lo, hi


def _matches(frames, lo, hi):
    """수신까지 끝난 영상만 사용한다. 같은 외부 영상으로 두 표본을 만들지 않는다."""
    side, near = ([x for x in frames[k] if x['sourceHostBounds'][0] > lo and x['availableHostTime'] < hi]
                  for k in ('external', 'gripper'))
    for g in near:
        if not side:
            raise ValueError('external_pair_missing')
        s = min(side, key=lambda x: abs(x['sourceHostBounds'][0]-g['sourceHostBounds'][0]))
        yield s, g
        side = side[side.index(s)+1:]


def _problem(exc):
    return str(exc) if isinstance(exc, ValueError) and str(exc).isidentifier() else type(exc).__name__


def replay_manual(path, external, height):
    episode = _read(path)
    if (episode['schemaVersion'] != 'motionbrain.manual_il_episode.v1'
            or episode['source'] != 'human_teleoperation'
            or external['viewConfigurationId'] != LEGACY_SIDE_VIEW):
        raise ValueError('manual_legacy_episode_required')
    actions, frames = episode['actions'], episode['frames']
    audit = _read(path.parent/'alignment-audit.json')
    if episode['sessionEvidence'] != 'alignment-audit.json' or audit['physicalEpisode'] != episode['episode']:
        raise ValueError('manual_episode_changed')
    records = [json.loads(line) for line in (path.parent/'controller.jsonl').read_text().splitlines()]
    clocks = [json.loads(line) for line in (path.parent/'gripper-clock.jsonl').read_text().splitlines()]
    dma = {}
    for row in clocks:
        dma.setdefault(row['frame']['frameId'], []).append(row)
    close, = [i for i, a in enumerate(actions) if a['phase'] == 'close']
    release, = [i for i, a in enumerate(actions) if a['phase'] == 'release']
    lowers = [i for i, a in enumerate(actions) if a['phase'] == 'lower']
    if (not 0 < close < min(lowers)-1 or lowers != list(range(min(lowers), release))
            or any(a['phase'] != 'held_lift' or a['command']['direction'] != 'up'
                   or a['motor'] != actions[lowers[0]]['motor'] for a in actions[close+1:lowers[0]])
            or actions[close]['motor'] != 1 or actions[release]['motor'] != 1
            or any(actions[i]['motor'] not in (3, 4) or actions[i]['command']['direction'] != 'down'
                   for i in lowers)
            or actions[close]['command']['direction'] != 'close'
            or actions[release]['command']['direction'] != 'open'):
        raise ValueError('unsupported_manual_sequence')
    plan = dict(external=external)

    def decode(s, g, cutoff):
        folder = g['file'].split('/')
        if (len(folder) != 3 or folder[0] != 'gripper' or not folder[1].startswith('capture-')
                or folder[2] != 'esp32-frame.jpg'):
            raise ValueError('unexpected_manual_path')
        record = _read(path.parent/folder[0]/folder[1]/'source-binding.json')['record']
        # 1차 DMA 시각의 보정 구간은 HTTP 요청·수신 구간보다 좁다.
        if len(dma.get(g['id'], [])) != 1:
            raise ValueError('missing_or_duplicate_near_clock')
        timing = dma[g['id']][0]
        if (timing['frame'] != record['frame']
                or g['sourceHostBounds'] != [timing['firstDmaLower'], timing['firstDmaUpper']]):
            raise ValueError('near_source_time_changed')
        if 'scene' not in plan:
            plan['scene'] = {k: record['context'][k] for k in ('landmarks', 'object', 'physicalView', 'poseRegime')}
        side, folder, binding = manual_pair_sources(path, episode, s, g, cutoff, plan)
        raw = verified(folder/'esp32-frame.jpg', binding['imageSha256'])
        sample = dict(frameId=s['id'], nearFrameId=g['id'],
                      decidedAt=max(s['availableHostTime'], g['availableHostTime']))
        for key, x in (('extClock', s), ('nearClock', g)):
            t, u = x['sourceHostBounds']
            sample[key] = dict(sourceEarliest=t, sourceLatest=u, availableAt=x['availableHostTime'])
        return prism_pair(np.asarray(side.convert('RGB')), raw, height, LEGACY_SIDE_VIEW, sample)

    lo, hi = _interval(actions, close-1, audit)
    baseline = list(_matches(frames, lo, hi))
    table = decode(*baseline[-1], hi) if baseline else None
    initial = _idle_angles(records, lo, hi)
    results = []
    for i in lowers:
        pairs = []
        angles = []
        try:
            lo, hi = _interval(actions, i, audit)
            pairs = [decode(s, g, hi) for s, g in _matches(frames, lo, hi)]
            angles = _idle_angles(records, lo, hi)
            if not table or actions[i]['motor'] != 4:
                raise ValueError('missing_preclose_reference' if not table else 'not_m4_lower')
            result = assess_load_return(table, pairs, after=lo, decision_at=hi,
                                        table_deg=initial[-1] if initial else None, stopped_degrees=angles)
        except READ_ERRORS as exc:
            result = dict(action='hold', position='unknown', releaseAllowed=False, controlEligible=False,
                          reason=_problem(exc))
        lower = dict(result, motor=actions[i]['motor'], count=len(pairs), angleCount=len(angles))
        if lower['motor'] == 4:
            lower['supportReview'] = assess_table_support(lower)
        results.append(lower)
    # 사용자가 실제로 열었던 뒤의 영상은 별도로만 비교한다.
    try:
        lo, hi = _interval(actions, release, audit)
        opened = [decode(s, g, hi) for s, g in _matches(frames, lo, hi)]
        if table and pairs:
            post = assess_transition('release', table, opened, after=lo, before_open=pairs[-1])
        else:
            post = dict(accepted=False, reason='missing_release_reference')
        post['count'] = len(opened)
    except READ_ERRORS as exc:
        post = dict(accepted=False, reason=_problem(exc))
    return dict(lower=results, afterManualOpen=post,
                controlEligible=False, physicalSuccess=None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', type=Path, required=True, help='외부 카메라의 등록 설정만 읽는다')
    parser.add_argument('--reference-height', type=int, required=True)
    parser.add_argument('episodes', type=Path, nargs='+')
    args = parser.parse_args()
    external = _read(args.plan)['external']
    for i, path in enumerate(args.episodes, 1):
        try:
            report = replay_manual(path, external, args.reference_height)
        except READ_ERRORS as exc:
            report = dict(controlEligible=False, action='hold', releaseAllowed=False, reason=_problem(exc))
        print(json.dumps(dict(index=i, **report), allow_nan=False))


if __name__ == '__main__':
    main()
