"""저장된 첫 닫기 전 영상에서 기존 판단과 턱 면을 이용한 후보를 비교한다.

호출자가 같은 시점의 유효한 사전 영상 쌍을 선별한다. 한 쌍의 투영만
분류하며 자세 등록, 접촉, 하중, 동작 허가를 판정하지 않는다.
"""

import cv2
import numpy as np

from learning.open_side_approach import LEGACY_SIDE_VIEW, observe_cross_checked_side
from learning.stationary_pick_policy import CLOSE, _marked_jaw_masks


def _upper_face(masks, height, width):
    # 세 밝기 기준에서 공통인 연속 면만 센다. 한 줄짜리 윤곽이나 흩어진
    # 검은 픽셀을 합치지 않는다. 비율은 고정 구도의 개발 가설이다.
    common = np.logical_and.reduce(masks)[:height // 10]
    kernel = np.ones(((height + 29) // 30, (width + 3) // 4), np.uint8)
    return bool(cv2.erode(common.astype(np.uint8), kernel,
                          borderType=cv2.BORDER_CONSTANT, borderValue=0).any())


def _near_face(policy, near):
    rgb = np.asarray(near.convert('RGB'))
    ok, data = cv2.imencode('.png', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    if not ok:
        raise ValueError('gripper_image_conversion')
    obs = policy.near.observe(data.tobytes())
    gate = obs['nearClosingVisibilityGate']
    x, y, w, h = obs['object']['bbox']
    cfg = policy.near.policy
    left, top, right, bottom = cfg['objectRoi']
    # 단일 성분도 관측 창 경계에서 잘릴 수 있다. 기존 얕은 닫기 자세에서
    # 확인한 물체 크기의 범위 밖에서는 남은 조각을 분모로 쓰지 않는다.
    if (obs['objectFragments']['mode'] != 'single_visible_component'
            or not (left < x and top < y and x+w < right and y+h < bottom)
            or not (38 <= w <= 52 and 38 <= h <= 50)):
        return None
    if not gate['passed'] or min(gate['verticalProfileOverlapPx'].values()) < .8*h:
        return False
    # 물체의 같은 행에서 양턱이 함께 보이는지 원본 성분으로 확인한다.
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    pink = cv2.inRange(hsv[y:y+h, x:x+w], tuple(cfg['objectHsvLow']), tuple(cfg['objectHsvHigh']))
    visible = np.count_nonzero(pink, axis=1) >= .5*w
    for name in ('left', 'right'):
        a, b, c, d = cfg[name+'Roi']
        dark = hsv[b:d, a:c, 2] < cfg['blackMaximumValue']
        _, labels, stats, _ = cv2.connectedComponentsWithStats(dark.astype(np.uint8))
        box = obs['components'][name]['bbox']
        matches = np.flatnonzero(np.all(stats[1:, :4] + [a, b, 0, 0] == box, axis=1))
        if len(matches) != 1:
            return None
        rows = np.zeros(len(rgb), dtype=bool)
        rows[b:d] = np.count_nonzero(labels == matches[0]+1, axis=1) >= 3
        visible &= rows[y:y+h]
    return np.count_nonzero(visible) >= .8*h


def _classification(action):
    return 'close' if action == CLOSE else 'hold' if action == 'hold' else 'approach'


def compare_preclose_timing(policy, side, near, *, eligible=None, cross_check_forearm=False):
    """첫 닫기 전 영상 한 쌍을 비교한다. 전완 교차 확인은 재생 전용이며 기본값은 꺼짐이다."""
    if eligible is not None:
        if not isinstance(eligible, (tuple, list, set, frozenset)) or not all(
                isinstance(a, str) and a in policy.labels for a in eligible):
            raise ValueError('invalid_eligible_actions')
    vote = policy.predict(side, near, eligible=eligible)
    action, reason, f = vote['action'], vote['reason'], vote.get('features')
    baseline = _classification(action)
    result = dict(baseline=baseline, candidate=baseline, baselineAction=action,
                  baselineReason=reason, baselineUnreadable=f is None,
                  candidateUnreadable=f is None, reason='unchanged')
    if (cross_check_forearm is True and policy.view_id == policy.calibrated_view == LEGACY_SIDE_VIEW
            and action == 'hold' and reason == 'two_view_landmarks_unavailable'
            and vote.get('detail') == 'side_forearm_pair_missing_or_ambiguous'):
        rgb = np.asarray(side.convert('RGB'))
        try:
            observed = observe_cross_checked_side(rgb, view_id=policy.view_id)
            f = policy._features_from_side(rgb, near, observed)
        except (ValueError, cv2.error) as exc:
            return dict(result, reason=str(exc))
        replay = policy.decide(f, eligible=eligible)
        action, reason = replay['action'], replay['reason']
        result.update(candidate=_classification(action), candidateUnreadable=False,
                      recoveredTip=observed['toolPoint'], recoveredBox=observed['box'],
                      replayAction=action, reason=reason)
    # 판독 뒤 정책이 보류하거나 정렬·닫기를 선택했다면 그 판단을 유지한다.
    if (action != 'wrist/down' or reason != 'predicted_close_coordinate_gain'
            or policy.view_id != LEGACY_SIDE_VIEW or f is None
            or (eligible is not None and CLOSE not in eligible)):
        return result
    x, y, w, h = f['sideBox']
    # 턱끝이 상단 왼쪽으로 조금 나가 있고 집게 영상에서 물체 중심이
    # 턱끝보다 위에 있는 경우에만 추가 하강과 닫기를 다시 비교한다.
    if not (120 <= h <= 210 and .22 <= w/h <= .41 and 110 <= f['gap'] <= 145
            and -w < f['sx'] < -w/2 and abs(f['sy']) <= .1*h
            and abs(f['nx']) <= policy.center_band and f['ny'] < 0
            and min(f['leftMargin'], f['rightMargin']) >= 12):
        return result
    measured = _marked_jaw_masks(np.asarray(side.convert('RGB')), (x, y, w, h), policy.view_id,
                                 cross_check_forearm='recoveredTip' in result)
    if measured is None:
        return dict(result, candidate='hold', candidateUnreadable=True, reason='unverified_side_jaw')
    depths, masks = measured
    if not (.10*h <= min(depths) <= max(depths) <= .20*h and _upper_face(masks, h, w)):
        return dict(result, candidate='hold', reason='insufficient_side_face')
    face = _near_face(policy, near)
    if face is None:
        return dict(result, candidate='hold', candidateUnreadable=True, reason='unverified_near_geometry')
    if not face:
        return dict(result, candidate='hold', reason='insufficient_bilateral_profile')
    return dict(result, candidate='close', reason='two_view_upper_face')
