"""고정 구도 무하중 계측과 집기 후 왕복의 오프라인 반례 검사.

입력은 출처와 두 영상의 관측 규격을 대조한 저장 자료다. 실물 명령을 만들거나
제출하지 않는다. 영상 기준, IDLE 계측과 가상의 각도 경로를 따로 판정한다.
"""
from statistics import median

from learning.action_execution import finite
from learning.action_port import BoundedActionHTTP
from learning.dual_view_policy import VisualControl, usable
from learning.postclose_cycle import AGE, CLOCKS, DISPATCH_RESERVE, M4_MIN_DELTA, _sequence
from learning.supervised_transport import SequencePort

# 등록 묶음 중앙값을 0.5px 격자로 고정. 재관측으로 이동하거나 갱신하지 않는다.
BOX = (762, 643, 57, 184)
REFERENCE = dict(sx=41.5, sy=-87, nx=-1, ny=42.5, gap=132.5, objectWidth=31,
                 objectHeight=33, leftMargin=41, rightMargin=44, nearTop=25)
STEP = 360 / 4096
EMPTY_TARGETS = (218.375, 219.28125)
OBSERVED_RAW = (2771, 2772)


def _require(test, reason):
    if not test:
        raise ValueError(reason)


def sensor_degrees(raw):
    _require(type(raw) is int and 0 <= raw < 4096, 'invalid_raw')
    return (raw * STEP - 24.35) % 360


def table_targets(raw):
    """닫기 직전 원시값을 가정한다. 표시각의 이중 반올림 없이 반송 가능한 격자를 고른다."""
    table = round(sensor_degrees(raw) * 16) / 16
    _require(122.08 < table and table+4 < 301.02, 'outside_soft_limits')
    return table+4, table


def idle_angle(state, boot, cursor):
    """정지 원장과 원시값을 함께 확인한다. 일반 집기의 시작각에는 적용하지 않는다."""
    BoundedActionHTTP.verify_off_cursor(state, boot, cursor, state='IDLE')
    angle = SequencePort._shoulder_angle(state)
    a = state['shoulderAngle']
    _require(a['active'] is False and type(a['ageMs']) is int and a['ageMs'] <= 20,
             'idle_sensor_not_ready')
    _require(a['raw'] in OBSERVED_RAW and abs(sensor_degrees(a['raw']) - angle) <= .005
             and angle - EMPTY_TARGETS[0] > M4_MIN_DELTA, 'empty_start_changed')
    _require(all(a['manualDownBoundaryDeg'] + 4 < t < a['manualUpBoundaryDeg'] - 4
                 for t in EMPTY_TARGETS), 'outside_feedback_range')
    return angle


def _features(row):
    f = row['features']
    _require(all(container.get(k) is None for container in (row, f)
                 for k in ('nearObservationMode', 'sideObservationMode')), 'observation_mode_changed')
    box = f['sideBox']
    _require(len(box) == 4 and all(finite(x) and abs(x-ref) <= 1 for x, ref in zip(box, BOX))
             and [f['width'], f['height']] == list(box[2:]), 'table_changed')
    _require(all(finite(f[k]) for k in REFERENCE)
             and abs(f['nx']) <= 3 and 125 <= f['gap'] <= 138
             and min(f['leftMargin'], f['rightMargin']) >= 12
             and f['distalDepth'] is None, 'open_scene_changed')
    return f


def entry_matches(row):
    """정지 장면만 비교한다. 프레임 시각과 정책 판단은 별도로 확인한다."""
    try:
        f = _features(row)
        return all(abs(f[k] - ref) <= 1 for k, ref in REFERENCE.items())
    except (KeyError, TypeError, ValueError, AttributeError):
        return False


def _steady(rows):
    features = [dict(f, tipY=f['sideBox'][1] + f['sy']) for f in map(_features, rows)]
    center = {}
    for key in ('sx', 'sy', 'tipY', 'gap', 'nx', 'ny'):
        values = [f[key] for f in features]
        _require(max(values)-min(values) <= 2, 'unstable_observation')
        center[key] = median(values)
    return center, features


def observation_window(rows, boundary, checked_at, *, phase='start'):
    """시간순 원본 구간 전체를 검사한다. 구간 중간의 보류나 새 OFF 기준을 건너뛰지 않는다."""
    _require(phase in ('start', 'lower', 'return'), 'invalid_phase')
    _require(len(rows) >= 4 and finite(boundary) and finite(checked_at) and 0 <= boundary < checked_at,
             'insufficient_observations')
    candidate = rows[0]['candidateVerifiedOffAt']
    _require(finite(candidate) and candidate >= 0, 'invalid_candidate')
    if phase != 'start':
        _require(candidate == boundary, 'post_stop_candidate_changed')
    after = max(boundary, candidate)
    previous = None
    for row in rows:
        _require(row['candidateVerifiedOffAt'] == candidate and not row.get('fault')
                 and all(row.get(k) is None for k in ('activeCommandId', 'activeAcknowledgedAt',
                                                       'closeCommandId', 'supervisedMotor'))
                 and row['action'] == row['modelAction'] == 'elbow/down'
                 and 'elbow/down' in row['eligibleActions'], 'observer_changed')
        for t in (row['lastDissent'].get('elbow/down', 0), row['lastUnsafeHold']):
            _require(finite(t) and 0 <= t <= after, 'observer_dissent')
        _require(usable(row, after, row['decidedAt'], AGE, AGE) and row['decidedAt'] <= checked_at,
                 'invalid_observation_time')
        if previous is not None:
            _sequence(previous, row)
            _require(all(row[k]['sourceEarliest'] - previous[k]['sourceLatest'] <= AGE for k in CLOCKS),
                     'observation_gap')
        if phase != 'lower':
            _require(entry_matches(row), 'scene_changed')
        previous = row
    center, samples = _steady(rows)
    span = min(rows[-1][k]['sourceEarliest'] for k in CLOCKS) - max(rows[0][k]['sourceLatest'] for k in CLOCKS)
    _require(span >= (1 if phase == 'start' else 3), 'insufficient_span')
    _require(usable(rows[-1], after, checked_at, AGE, AGE), 'expired_at_final_off')
    if phase == 'start':
        _require(all(abs(v-samples[-1][k]) <= 1 for k, v in center.items()), 'pre_dispatch_drift')
        _require(usable(rows[-2], after, checked_at, AGE, AGE), 'expired_previous_pair')
        VisualControl(None, AGE, AGE, dispatch_reserve=DISPATCH_RESERVE).require_dispatch_reserve(
            rows[-1], checked_at)
    return dict(controlEligible=False, count=len(rows), spanSeconds=span)


def empty_stop_angles(start, first, last, *, lower_end=None):
    """각 구간의 정지 후 첫·끝 판독을 모두 검사한다. start는 최초 단발 직전 각도다."""
    _require(finite(start) and any(abs(start-sensor_degrees(raw)) <= .005 for raw in OBSERVED_RAW),
             'empty_start_changed')
    returning = lower_end is not None
    if returning:
        empty_stop_angles(start, lower_end, lower_end)
    target = EMPTY_TARGETS[int(returning)]
    for value in (first, last):
        _require(finite(value) and abs(value-target) <= .4, 'post_stop_target_unverified')
        if returning:
            _require(abs(value-start) <= .5, 'return_drift')
        else:
            _require(EMPTY_TARGETS[1]-value > M4_MIN_DELTA, 'return_too_small')
    # 360/4096°와 두 자리 표시각을 모두 보존하고 뺄셈의 부동소수점 오차만 제거한다.
    _require(round(abs(last-first), 10) <= .18, 'post_stop_drift')
    progress = last-lower_end if returning else start-last
    _require(round(progress, 10) > .18, 'insufficient_movement')


def empty_displacement(pre, post, *, returning=False):
    """시간·출력 검사를 마친 두 정지 구간의 영상 변화만 판정한다. 역행은 별도 계측이다."""
    _require(len(pre) >= 4 and len(post) >= 4, 'insufficient_observations')
    _sequence(pre[-1], post[0])
    _require(all(entry_matches(r) for r in (post if returning else pre)), 'unregistered_scene')
    a, before = _steady(pre)
    b, after = _steady(post)
    for f in (before if returning else after):
        _require(all(abs(f[k]-REFERENCE[k]) <= 3 for k in REFERENCE if k not in ('sx', 'sy')),
                 'lower_scene_changed')
    sign = -1 if returning else 1
    for origin in (a, before[-1]):
        for f in after:
            _require(abs(f['sx']-origin['sx']) <= 9 and abs(f['gap']-origin['gap']) <= 3,
                     'lower_scene_changed')
            _require(all(1 < sign*(f[k]-origin[k]) <= 18 for k in ('sy', 'tipY')),
                     'movement_not_observed')
    return {k: b[k]-a[k] for k in ('sx', 'sy', 'tipY', 'gap')}
