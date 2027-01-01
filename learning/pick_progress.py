"""가상 M3 상승 한 단계의 기대 진전과 정지 후 외부 영상의 비교. 실행 권한은 없다."""
import numpy as np


def expected_rise(elbow, jaw, degrees=3.):
    """좌표축은 오른쪽·아래쪽이 양수다. 실물 관절각 대신 영상 평면 회전을 가정한다."""
    jaw, elbow = np.asarray(jaw, float), np.asarray(elbow, float)
    if any(a.shape[-1:] != (2,) for a in (jaw, elbow)):
        raise ValueError('invalid_elbow_projection')
    relative = jaw - elbow
    if (not np.isfinite(relative).all()
            or not np.isscalar(degrees) or not 0 < degrees <= 30):
        raise ValueError('invalid_elbow_projection')
    angle = np.deg2rad(degrees)
    return -relative[..., 0]*np.sin(angle) + relative[..., 1]*(1-np.cos(angle))


def rise_mask(expected, observed):
    """증거 부족, 역방향, 작은 신호 및 예상 진전의 절반 미만을 걸러 낸다."""
    expected, observed = np.broadcast_arrays(np.asarray(expected, float), np.asarray(observed, float))
    return (np.isfinite(expected) & np.isfinite(observed) & (expected > 2.)
            & (observed > 2.) & (observed >= .5*expected))


def stopped_rise(elbow, before, after, radius=25.):
    """전후 안정 두 장씩, 팔꿈치 추정 범위의 네 꼭짓점에서 모두 확인한다."""
    elbow, before, after = (np.asarray(a, float) for a in (elbow, before, after))
    if (elbow.shape != (2,) or before.shape != (2, 2) or after.shape != (2, 2)
            or not np.isfinite([*elbow, *before.flat, *after.flat, radius]).all() or radius < 0):
        raise ValueError('invalid_stopped_pairs')
    corners = elbow + radius*np.array([[1, 1], [1, -1], [-1, 1], [-1, -1]])
    expected = expected_rise(corners, before[:, None])
    observed = before[:, None, 1] - after[:, 1]
    if expected.min() <= 2.:
        raise ValueError('unresolved_projection')
    ratios = observed[..., None]/expected[:, None, :]
    return dict(minRatio=float(ratios.min()), maxRatio=float(ratios.max()),
                observedPx=observed.tolist(), expectedPx=expected.tolist(),
                meetsHalf=bool(rise_mask(expected[:, None, :], observed[..., None]).all()),
                controlEligible=False)
