"""열린 집게의 양안 투영을 비교한다. 접촉·파지·명령 가능 여부는 추론하지 않는다."""
import cv2
import numpy as np

from learning.near_gripper_tip_observer import component_pixels as _pixels, digest, observer_policy
from learning.sequence_approach import JITTER, _depth_verified, alignment_stable
from learning.stationary_pick_policy import UNRESOLVED_PX
from learning.table_grip import centered, overlap


def _bracket(pink, left, right):
    """같은 행에서 왼턱 안쪽 < 물체 전체 < 오른턱 안쪽인 최장 연속 구간을 센다."""
    rows = set(pink[:, 1]) & set(left[:, 1]) & set(right[:, 1])
    longest = run = 0
    span = None
    previous = -2
    for y in sorted(map(int, rows)):
        obj = pink[pink[:, 1] == y, 0]
        lo = left[left[:, 1] == y, 0].max()
        hi = right[right[:, 1] == y, 0].min()
        if min(obj.min()-lo, hi-obj.max()) > UNRESOLVED_PX:
            run = run + 1 if y == previous+1 else 1
            if run > longest:
                longest = run
                span = [y-run+1, y]
            previous = y
    return longest, span


def _depth(depths, height):
    if depths is None:
        return 'unobserved'
    return 'in_range' if overlap(depths, height) else 'out_of_range'


def supported_face(f):
    """직접 측정한 3열의 깊이를 세 밝기 모두에서 같은 턱의 연속 3행으로 뒷받침한다."""
    profile = f.get('sideProjectionProfile')
    if not profile:
        return False
    face, edge = f['sideOverlapDepth'], f['edgeOverlapDepth']
    depths = profile['supportedDepthPx']
    return (profile['threeColumnDepthPx'] == face and profile['twoColumnDepthPx'] == edge
            and overlap(face, f['height']) and overlap(depths, f['height'])
            and len(profile['widthPx']) == 3
            and all(type(w) is int and 3 <= w <= f['width'] for w in profile['widthPx'])
            and all(0 <= d-s <= JITTER for d, s in zip(face, depths)))


def open_projection(f, near, image):
    """분리한 두 시야의 관측값. 측면 2열과 3열은 같은 턱에서 나온 한 근거다."""
    policy = observer_policy(version=3)
    if near['policySha256'] != digest(policy):
        raise ValueError('projection_observer_changed')
    hsv = cv2.cvtColor(np.asarray(image.convert('RGB')), cv2.COLOR_RGB2HSV)
    pink = cv2.inRange(hsv, np.uint8(policy['objectHsvLow']), np.uint8(policy['objectHsvHigh']))
    dark = hsv[:, :, 2] < policy['blackMaximumValue']
    single = near['objectFragments']['mode'] == 'single_visible_component'
    rows = span = None
    if single:
        jaws = [_pixels(dark, near['components'][k]) for k in ('left', 'right')]
        rows, span = _bracket(_pixels(pink, near['object']), *jaws)
        if span:
            span = [y-near['object']['bbox'][1] for y in span]
    visible = f['bothVisible'] and single
    bracketed = visible and rows >= policy['minimumVerticalProfileOverlapPx']
    edge, face = f['edgeOverlapDepth'], f['sideOverlapDepth']
    margin = f['width']/2-abs(f['sx'])
    side = dict(edgeMarginPx=margin, edgeWithinJitter=abs(margin) <= JITTER,
                twoColumnPx=edge, twoColumn=_depth(edge, f['height']),
                threeColumnPx=face, threeColumn=_depth(face, f['height']),
                faceSupported=supported_face(f), tipConsistent=_depth_verified(f))
    if 'sideProjectionProfile' in f:
        side['profile'] = f['sideProjectionProfile']
    if not bracketed:
        state = 'bracket_unverified'
    elif not side['tipConsistent']:
        state = 'tip_unverified'
    elif edge is None:
        state = 'side_unobserved'
    elif side['twoColumn'] != 'in_range' or margin <= JITTER:
        state = 'side_out_of_range'
    elif side['threeColumn'] == 'in_range' and not side['faceSupported']:
        state = 'side_support_unverified'
    else:
        state = 'two_view_projection'
    profile = dict(bracketRows=rows, bracketFromObjectTopPx=span, bracketed=bracketed, profileVisible=visible,
                   centered=centered(f), contourDistancesPx=f['contourDistances'], gapPx=f['gap'])
    return dict(state=state, side=side, near=profile,
                controlEligible=False, trainingEligible=False, evaluationEligible=False)


def near_projection_stable(pairs, features):
    spans = [p['near']['bracketFromObjectTopPx'] for p in pairs]
    return (pairs[0]['near']['centered'] == pairs[1]['near']['centered']
            and (not all(spans) or all(abs(a-b) <= JITTER for a, b in zip(*spans)))
            and abs(pairs[0]['near']['bracketRows']-pairs[1]['near']['bracketRows']) <= JITTER
            and all(abs(a-b) <= JITTER for a, b in zip(*(f['contourDistances'] for f in features))))


def projection_window(observations, blockers):
    """영상 단면이 안정적인지와 접근 정책이 멈춘 이유를 나란히 보존한다."""
    pairs = [o.get('projection') for o in observations]
    features = [o['features'] for o in observations]
    # 이 목록 이외의 신호(시각·출처·관측 불일치 등)는 해석하지 않는다.
    visual = {'approach_not_ready', 'center_offset', 'contour_imbalance', 'side_edge_clearance',
              'direct_edge_overlap', 'jaw_visibility', 'near_clearance'}
    if len(pairs) != 2 or not all(pairs) or set(blockers) - visual:
        state = 'unverified_window'
    elif pairs[0]['state'] != pairs[1]['state']:
        state = 'inconsistent_projection'
    elif not all(p['side']['tipConsistent'] for p in pairs):
        state = 'tip_unverified'
    elif any(p['near']['bracketRows'] is None for p in pairs):
        state = 'bracket_unverified'
    elif all(p['side']['faceSupported'] for p in pairs) and any(
            abs(a-b) > JITTER for key in ('supportedDepthPx', 'widthPx')
            for a, b in zip(*(p['side']['profile'][key] for p in pairs))):
        state = 'inconsistent_projection'
    elif not alignment_stable(*features) or not near_projection_stable(pairs, features):
        state = 'inconsistent_projection'
    else:
        state = pairs[-1]['state']
    return dict(state=state, pairs=pairs, policyReasons=[(o.get('vote') or {}).get('reason') for o in observations],
                controlEligible=False, trainingEligible=False, evaluationEligible=False)
