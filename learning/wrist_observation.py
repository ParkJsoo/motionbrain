"""손목 단일 명령의 오프라인 배정·정지 영상·출력 근거 검증. 장치 접근 없음."""
from hashlib import sha256
import re
from statistics import median

import cv2
import numpy as np

from learning.dual_view_capture import load_policy
from learning.dual_view_policy import usable
from learning.open_side_approach import LEGACY_SIDE_VIEW, observe_cross_checked_side
from learning.relative_action_learning import command_key
from learning.stationary_pick_policy import _receipt
from learning.supervised_collection import make_plan, number, plan_digest, validate_plan
from learning.supervised_measurement import validate_execution


# 여섯 순서와 인접 조합을 균형 배정한다. 칸 이름과 연결 이름은 판 안에서 고유하다.
VERSION = 'wrist-down-v1'
BANDS = {'A': (-40, -30), 'B': (-20, -10)}
DURATIONS = (550, 600, 650)
CELLS = tuple(f'{h}{d}' for d in DURATIONS for h in BANDS)
GROUPS = ('P', 'T1', 'T2', 'T3', 'V', 'E1', 'E2')
SPLITS = dict(zip(GROUPS, ('development', 'train', 'train', 'train', 'validation', 'test', 'test')))
ORDER = {'P': CELLS[:2], **{
    g: tuple(CELLS[(i+j) % 6] for j in (0, 1, 5, 2, 4, 3))
    for i, g in enumerate(GROUPS[1:])
}}
SLOTS = tuple((g, cell) for g in GROUPS for cell in ORDER[g])
COORDS = ('sx', 'sy', 'nx', 'ny')


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def digest_ok(value):
    return isinstance(value, str) and re.fullmatch('[0-9a-f]{64}', value) is not None


def planned(group, cell, *, reference, boot_id, controller_url):
    """장치별 주소는 호출자가 제공한다. 생성한 계획은 동작 승인이 아니다."""
    require((group, cell) in SLOTS, 'unknown_assignment')
    return make_plan(session_id=f'{VERSION}-{group}-{cell}', capture_group=f'{VERSION}-{group}',
                     split=SPLITS[group], controller_url=controller_url, boot_id=boot_id,
                     helper_sha256=reference['helperSha256'], device_id=reference['external']['deviceUniqueId'],
                     view_id=LEGACY_SIDE_VIEW, pose_context='attended-open-jaw-approach',
                     joint='wrist', direction='down', percent=47, durations=[int(cell[1:])])


def check_plan(group, cell, plan, reference):
    validate_plan(plan)
    expected = planned(group, cell, reference=reference, boot_id=plan['controllerBootId'],
                       controller_url=plan['controllerUrl'])
    require(plan_digest(plan) == plan_digest(expected), 'assignment_plan_mismatch')
    pulse, = plan['pulses']
    return command_key({k: pulse[k] for k in ('joint', 'direction', 'percent', 'durationMs')})


def check_reference(ref):
    ext = ref['external']
    require((ext['viewConfigurationId'], ext['width'], ext['height']) == (LEGACY_SIDE_VIEW, 1920, 1080)
            and ext['deviceUniqueId'] and digest_ok(ext['configurationSha256']), 'invalid_camera')
    require(all(digest_ok(ref[k]) for k in ('helperSha256', 'backgroundSha256', 'observerSha256',
                'firmwareSha256', 'sceneSha256', 'nearIdentitySha256')), 'missing_registration')
    require(number(ref['angleDeg']) and len(ref['box']) == 4 and all(map(number, ref['box']))
            and min(ref['box'][2:]) > 0, 'invalid_reference_pose')
    points = ref['landmarks']
    require(len(points) >= 3 and len(set(map(tuple, points))) == len(points)
            and all(type(x) is type(y) is int and 32 <= x < 1888 and 32 <= y < 1048
                    for x, y in points), 'invalid_background_points')


def _background(gray, origin, points):
    scores = []
    for x, y in points:
        patch = origin[y-20:y+21, x-20:x+21]
        require(patch.std() > 0, 'blank_reference_patch')
        search = gray[y-32:y+33, x-32:x+33]
        result = cv2.matchTemplate(search, patch, cv2.TM_CCOEFF_NORMED)
        _, score, _, (u, v) = cv2.minMaxLoc(result)
        scores.append([score, u-12, v-12])
    return scores


def observe_window(info, decisions, decode, reference, background_rgb):
    """기존 정지 자료 판독기의 검증된 원본 디코더를 주입한다. 사후 좌표도 같은 경로를 쓴다."""
    check_reference(reference)
    policy = load_policy(info['plan'])
    require(info['plan']['external'] == reference['external']
            and info['plan']['responsePolicy']['sha256'] == reference['observerSha256']
            and policy.view_id == policy.calibrated_view == LEGACY_SIDE_VIEW
            and policy.open_start_approach and policy.approach_evaluation == 'close_coordinates'
            and info['proof']['boot'] == info['plan']['controllerBootId']
            and info['proof']['cameraBoot'] == info['plan']['gripperBootId'], 'capture_context_changed')
    require(background_rgb.shape == (1080, 1920, 3) and background_rgb.dtype == np.uint8
            and sha256(background_rgb.tobytes()).hexdigest() == reference['backgroundSha256'],
            'background_reference_changed')
    origin = cv2.cvtColor(background_rgb, cv2.COLOR_RGB2GRAY)
    rows = []
    for decision in decisions:
        require(decision.get('activeCommandId') is None and decision.get('closeCommandId') is None,
                'command_in_stationary_window')
        sid, nid = decision['frameId'], decision['nearFrameId']
        identity = info['bindings'][nid][1]['record']['context']['cameraIdentity']
        require(identity['cameraBootId'] == info['proof']['cameraBoot']
                and plan_digest({k: v for k, v in identity.items() if k != 'cameraBootId'})
                == reference['nearIdentitySha256'], 'near_identity_changed')
        side, near, _ = decode(info, decision)
        require(side.size == (1920, 1080) and near.size == (320, 240), 'image_size_changed')
        rgb = np.asarray(side.convert('RGB'))
        try:
            f = policy.observe(side, near)
        except ValueError as exc:
            if str(exc) != 'side_forearm_pair_missing_or_ambiguous':
                raise
            tip = observe_cross_checked_side(rgb, view_id=policy.view_id)
            f = policy._features_from_side(rgb, near, tip)
        rows.append(dict(frameIds=[sid, nid], hashes=[sha256(im.convert('RGB').tobytes()).hexdigest()
                         for im in (side, near)], decidedAt=decision['decidedAt'],
                         extClock=decision['extClock'], nearClock=decision['nearClock'],
                         background=_background(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), origin,
                                                reference['landmarks']),
                         features={k: f[k] for k in (*COORDS, 'gap', 'leftMargin', 'rightMargin', 'sideBox')}))
    return dict(proof=info['proof'], rows=rows, referenceSha256=plan_digest(reference))


def coordinates(window, ref, height=None):
    """한 정지 구간의 두 관측. 배정 높이 검사는 사전 관측에만 적용한다."""
    proof, rows = window['proof'], window['rows']
    a, b = proof['before'], proof['after']
    require(window['referenceSha256'] == plan_digest(ref) and proof['error'] is None
            and type(a['cursor']) is type(b['cursor']) is int and a['cursor'] == b['cursor'] >= 0
            and number(a['t']) and number(b['t']) and 0 <= a['t'] < b['t']
            and all(number(p['angleDeg']) and abs(p['angleDeg']-ref['angleDeg']) <= 2 for p in (a, b)),
            'invalid_off_window')
    require(len(rows) == 2 and [r['frameIds'] for r in rows] == proof['ids'], 'wrong_frame_pair')
    last = a['t']
    for row in rows:
        require(len(row['hashes']) == 2 and all(map(digest_ok, row['hashes']))
                and len(row['frameIds']) == 2 and row['frameIds'][1].rpartition(':')[0] == proof['cameraBoot']
                and usable(row, a['t'], row['decidedAt'], .69, .69)
                and last < row['decidedAt'] <= b['t'], 'stale_or_unbound_pair')
        last = row['decidedAt']
        f = row['features']
        require(len(row['background']) == len(ref['landmarks'])
                and all(all(map(number, (score, x, y))) and .82 <= score <= 1 and max(abs(x), abs(y)) <= 2
                        for score, x, y in row['background']), 'background_changed')
        require(all(number(f[k]) for k in (*COORDS, 'gap', 'leftMargin', 'rightMargin')) and f['gap'] > 0
                and len(f['sideBox']) == 4 and all(number(x) and abs(x-y) <= 3
                    for x, y in zip(f['sideBox'], ref['box'])), 'invalid_pose')
        if height is not None:
            lo, hi = BANDS[height]
            require(lo <= f['sy'] <= hi and abs(f['nx']) <= 5 and 125 <= f['gap'] <= 140
                    and min(f['leftMargin'], f['rightMargin']) > 3, 'wrong_start_pose')
    for i, key in enumerate(('extClock', 'nearClock')):
        (src, first), (other, second) = [r['frameIds'][i].rsplit(':', 1) for r in rows]
        require(src and src == other and first.isdecimal() and second.isdecimal() and int(first) < int(second)
                and rows[0][key]['sourceEarliest'] < rows[1][key]['sourceEarliest'], 'frame_order')
    x, y = [r['features'] for r in rows]
    require(all(abs(x[k]-y[k]) <= 3 for k in (*COORDS, 'gap')), 'unstable_pair')
    return [median((x[k], y[k])) for k in COORDS]


def verify_output(record):
    """입력은 감독 수집기의 계획·전송 의도·보고서와 최종 장치 출력 원장 원본이다."""
    _verify_wrist_output(record, 'wrist/down')


def verify_raise_output(record):
    """별도 준비 올림만 확인한다. 내림 실험의 증거로 사용하지 않는다."""
    _verify_wrist_output(record, 'wrist/up')


def _verify_wrist_output(record, action):
    plan, report, ring = record['plan'], record['report'], record['ring']
    before, after = record['before'], record['after']
    a, b = before['proof'], after['proof']
    require(report['planSha256'] == plan_digest(plan) == plan_digest(report['plan'])
            and report['recording']['status'] in ('partial', 'completed')
            and report['summary']['executed'] == report['summary']['measurementCandidates'] == 1
            and len(report['trials']) == 1, 'incomplete_report')
    trial, = report['trials']
    intent = record['intent']
    require(trial['measurementReady'] is True and trial['id'] == intent['id']
            and plan_digest(trial['requestedPulse']) == plan_digest(plan['pulses'][0])
            and plan_digest(intent['pulse']) == plan_digest(plan['pulses'][0])
            and a['boot'] == b['boot'] == plan['controllerBootId'] == ring['bootId']
            and a['cameraBoot'] == b['cameraBoot'] and ring['evidence'] == 'driver_write'
            and ring['clockDomain'] == 'controller_boot_millis', 'incompatible_receipt')
    times = [intent['at'], trial['dispatchBefore'], trial['dispatchAfter'], trial['offAt'],
             trial['quietVerifiedUntil'], trial['postEnd']]
    require(all(map(number, times)) and a['after']['t'] < times[0] <= times[1] <= times[2] < times[3]
            and times[3]+3 <= times[4] == times[5] < b['before']['t'], 'invalid_execution_window')
    trace = trial['outputTrace']
    validate_execution(trial, plan['pulses'][0])
    start, end = a['after']['cursor'], b['before']['cursor']
    entries = [e for e in ring['entries'] if start < e['sequence'] <= end]
    require(plan_digest(entries[:len(trace)]) == plan_digest(trace)
            and all(e['actionOrdinal'] == 0 for e in trace), 'ring_trace_mismatch')
    require(len(entries) == end-start and all(
        type(e['sequence']) is int and e['sequence'] == start+i
        and type(e['atMs']) is int and 0 <= e['atMs'] < 2**32
        for i, e in enumerate(entries, 1)) and all(
            x['atMs'] <= y['atMs'] for x, y in zip(entries, entries[1:])), 'ring_order')
    powered = [e['pwm'] for e in trace if e['motor'] == 2]
    require(not any(powered[powered.index(0)+1:]), 'restarted_motor')

    def bound(window):
        proof = window['proof']
        return [dict(row, controllerCursor=proof['before']['cursor'], controllerBootId=proof['boot'])
                for row in window['rows']]
    entry = dict(action=action, report=report, afterCursor=end, trailingOutputs=entries[len(trace):])
    require(_receipt(entry, bound(before), bound(after)), 'invalid_output_chain')
    require(record['sceneVerified'] is True, 'unknown_scene')
    require(record['intervention'] is False, 'intervention')
