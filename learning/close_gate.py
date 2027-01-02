"""원본에서 확인한 열린 양턱 단면과 측면 깊이. 닫기 권한을 만들지 않는 공통 거부 조건."""
import io

import cv2

from learning.close_goal import projection_blocker
from learning.open_grasp import open_projection, projection_window, supported_face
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


def verified_votes(rows):
    """투표 시점과 제출 직전 모두 실제 관측과 그 쌍에서 얻은 추가 측정이 일치해야 한다."""
    evidence = [r.get('closeEvidence') for r in rows]
    return verified_window(evidence) and rows[0].get('eligibleActions') == rows[1].get('eligibleActions') and all(
        stationary(r) and r.get('features') and r.get('action') == r.get('modelAction')
        and all(k in o['features'] and o['features'][k] == v for k, v in r['features'].items())
        for r, o in zip(rows, evidence))
