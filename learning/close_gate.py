"""원본에서 확인한 열린 양턱 단면과 측면 깊이. 닫기 권한을 만들지 않는 공통 거부 조건."""
import io

import cv2

from learning.action_execution import finite
from learning.close_goal import projection_blocker
from learning.open_grasp import near_projection_stable, open_projection, projection_window, supported_face
from learning.relative_response_policy import MAX_TIP_OFFSET_PX
from learning.sequence_approach import JITTER, alignment_geometry_stable
from learning.table_grip import centered, close_geometry_blockers, stable


def projected(pair):
    return (pair is not None and pair['state'] == 'two_view_projection'
            and pair['near']['centered'] and pair['near']['bracketed']
            and pair['side'].get('faceSupported') is True
            and pair['side']['twoColumn'] == pair['side']['threeColumn'] == 'in_range')


def table_vote(policy, vote, image):
    """닫기를 제안한 정지 영상만 다시 판독한다. 재정렬 배율 보정 전의 턱도 확인한다."""
    f = vote['features']
    if f and 'sideProjectionProfile' in f:
        # 기존 원본 투표와 비교하는 특징은 보존하고 새 판독은 닫기 증거로만 전달한다.
        vote = dict(vote, features={k: v for k, v in f.items() if k != 'sideProjectionProfile'})
    if vote['reason'] != 'table_close_trial':
        return vote
    raw = dict(f, **f.get('rawNear', {}))
    projection = None
    try:
        data = io.BytesIO()
        image.convert('RGB').save(data, format='PNG')
        detection = policy.near.observe(data.getvalue())
        if detection['object']['bbox'] == raw['nearBox']:
            projection = open_projection(raw, detection, image)
    except (AttributeError, IndexError, KeyError, TypeError, ValueError, cv2.error):
        pass
    evidence = dict(features=f, projection=projection)
    if not projected(projection):
        return policy.result('hold', 'close_projection_unverified', vote['features'], closeEvidence=evidence)
    return dict(vote, closeEvidence=evidence)


def verified_window(observations):
    """같은 두 쌍의 직접 측정으로 확인한다. 관측 시각과 명령 이력 검사는 별도로 유지한다."""
    try:
        if len(observations) != 2 or not all(observations):
            return False
        for o in observations:
            f = o['features']
            if (not f or o.get('blockers') or not projected(o.get('projection'))
                    or not supported_face(f)
                    or o['projection']['side'].get('profile') != f['sideProjectionProfile']
                    or close_geometry_blockers(f) or not centered(f)):
                return False
        return (stable(*(o['features'] for o in observations))
                and projection_blocker(projection_window(observations, [])) is None)
    except (KeyError, TypeError, IndexError, ValueError, AttributeError):
        return False


_INACTIVE = ('activeCommandId', 'activeAcknowledgedAt', 'closeCommandId', 'unsafeMotionCommandId', 'supervisedMotor')
STATIONARY_FIELDS = (*_INACTIVE, 'fault', 'motionDecision', 'observationExpiredAt')


def stationary(row):
    return (not row.get('fault') and row.get('motionDecision', 'continue') == 'continue'
            and 'observationExpiredAt' not in row and all(row.get(k) is None for k in _INACTIVE))


def near_depth_limit(vote):
    """정지 보류를 진단할 때만 최하단 1행의 흔들림을 고려한다."""
    if vote.get('action') != 'hold' or vote.get('reason') not in ('preclose_ready', 'approach_depth_unverified'):
        return False
    f = vote.get('features') or {}
    d = f.get('distalDepth')
    return (f.get('sideTracking') == 'paired_markers' and not f.get('distalDepthAmbiguous')
            and isinstance(d, (tuple, list)) and len(d) == 3 and all(map(finite, d)) and max(d)-min(d) <= 4
            and all(finite(f.get(k)) for k in ('sx', 'sy', 'width')) and f['width'] > 0
            and min(d)-f['sy'] >= 8 and abs(max(d)-f['sy']-MAX_TIP_OFFSET_PX) <= 1
            and abs(f['width']/2-abs(f['sx'])) <= JITTER)


def edge_hold(rows, observations):
    """시각 검사가 끝난 두 쌍의 측면 여유 부족만 판정한다. 깊이·진행·닫기 승인을 대신하지 않는다."""
    if len(rows) != 2 or len(observations) != 2:
        return False
    a, b = rows
    if (not finite(a.get('candidateVerifiedOffAt')) or a['candidateVerifiedOffAt'] != b.get('candidateVerifiedOffAt')
            or not all(finite(row.get('decidedAt')) for row in rows) or a['decidedAt'] >= b['decidedAt']
            or a.get('eligibleActions') != b.get('eligibleActions')):
        return False
    for row, obs in zip(rows, observations):
        if (not stationary(row) or row.get('modelAction') != 'hold' or not near_depth_limit(row)
                or not obs or not obs.get('features') or not obs.get('projection')):
            return False
        f = obs['features']
        expected = {'side_edge_clearance', 'direct_edge_overlap'}
        if row['reason'] == 'approach_depth_unverified':
            expected.add('approach_not_ready')
        if (any(k not in f or f[k] != v for k, v in row['features'].items())
                or set(obs.get('blockers') or ()) != expected
                or f.get('edgeOverlapDepth', False) is not None or f.get('sideOverlapDepth', False) is not None
                or obs['projection'].get('near', {}).get('bracketed') is not True):
            return False
    # 깊이 검사를 통과하지 못한 쌍도 거부 사유의 일치 여부만 비교한다.
    features = [obs['features'] for obs in observations]
    return (alignment_geometry_stable(*features)
            and near_projection_stable([obs['projection'] for obs in observations], features))


def verified_votes(rows):
    """투표 시점과 제출 직전 모두 실제 관측과 그 쌍에서 얻은 추가 측정이 일치해야 한다."""
    evidence = [r.get('closeEvidence') for r in rows]
    return verified_window(evidence) and rows[0].get('eligibleActions') == rows[1].get('eligibleActions') and all(
        stationary(r) and r.get('features') and r.get('action') == r.get('modelAction')
        and all(k in o['features'] and o['features'][k] == v for k, v in r['features'].items())
        for r, o in zip(rows, evidence))
