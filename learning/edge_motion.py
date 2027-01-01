"""출력 OFF 뒤의 근거리 이격 판독. 시야와 동작 허용은 별도로 검증한다."""
from itertools import product

import cv2
import numpy as np

from learning.arm_motion_observation import _configuration, _track
from learning.dual_view_capture import read, side_image
from learning.edge_clearance import UP, stable, start_window
from learning.pink_prism_height import _pink_mask, _upright_candidates
from learning.sequence_approach import JITTER, _jaw, observed_progress

_TRACKING = _configuration(dict(max_features=40, quality_level=.008, max_fb_error_px=.5))


def _patch(images, x, y, w, h):
    if x < 0 or y < 0 or any(y+h > im.shape[0] or x+w > im.shape[1] for im in images):
        raise ValueError('edge_patch_clipped')
    return tuple(cv2.cvtColor(im[y:y+h, x:x+w], cv2.COLOR_RGB2GRAY) for im in images)


def _ecc(first, last):
    score, warp = cv2.findTransformECC(first, last, np.eye(2, 3, dtype=np.float32),
                                      cv2.MOTION_TRANSLATION,
                                      (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 60, 1e-6))
    if not np.isfinite(score) or score < .95 or not np.isfinite(warp).all():
        raise ValueError('edge_registration_unreliable')
    return warp[:, 2], score


def _flow(first, last):
    tracks, _, error = _track(first, last, [np.full(first.shape, 255, np.uint8)], _TRACKING)
    if error:
        raise ValueError(error)
    source, target, _ = tracks
    shifts = target-source
    median = np.median(shifts, axis=0)
    good = np.linalg.norm(shifts-median, axis=1) <= .75
    if (not np.isfinite(median).all() or good.mean() < .7 or good.sum() < 8
            or min(np.ptp(source[good], axis=0)) < 12):
        raise ValueError('edge_flow_unreliable')
    return median, int(good.sum())


def compare(before, after, start, end):
    """같은 시작 창에서 턱 이동과 기둥 흔들림을 분리한다. 단위는 외부 영상 픽셀이다."""
    x, y = map(round, _jaw(start))
    bx, by, w, h = start['sideBox']
    if bx+w+24 >= x-30:
        raise ValueError('edge_patches_overlap')
    images = (before, after)
    jaw = _patch(images, x-30, y-58, 108, 108)
    pillar = _patch(images, bx-24, by-24, w+48, h+48)
    fixed, fixed_score = _ecc(*pillar)
    # 기둥과 배경의 명도가 같으면 흑백 정합은 배경의 이동만 읽을 수 있다.
    masks = [_pink_mask(im[by-24:by+h+24, bx-24:bx+w+24]) for im in images]
    for mask, features in zip(masks, (start, end)):
        px, py, pw, ph = features['sideBox']
        if _upright_candidates(mask) != [(px-bx+24, py-by+24, pw, ph)]:
            raise ValueError('edge_pillar_unverified')
    pink, pink_score = _ecc(*masks)
    if any(np.linalg.norm(delta) > .5 for delta in (fixed, pink, fixed-pink)):
        raise ValueError('edge_pillar_moved')
    ecc, score = _ecc(*jaw)
    flow, count = _flow(*jaw)
    coarse = _jaw(end)-_jaw(start)
    if (np.linalg.norm(ecc-flow) > .75 or
            any(max(abs(delta-coarse)) > 1.5 for delta in (ecc, flow))):
        raise ValueError('edge_motion_disagreement')
    # 턱 자체와 기둥에 대한 상대 이동 모두 두 방식에서 흔들림 폭을 넘어야 한다.
    up_left = all(max(delta) < -JITTER for shift in (ecc, flow)
                  for delta in (shift, shift-fixed, shift-pink))
    return dict(upLeft=bool(up_left), eccPx=ecc.tolist(), flowPx=flow.tolist(), inliers=count,
                pinkPx=pink.tolist(), pinkCorrelation=float(pink_score),
                pillarPx=fixed.tolist(), correlation=float(score), pillarCorrelation=float(fixed_score))


def _frame(root, config, row):
    session, _, suffix = row['frameId'].rpartition(':')
    if session != root.name or not suffix.isdecimal():
        raise ValueError('edge_frame_session_changed')
    index = int(suffix)
    folder = root/'external-stream'
    item = read(folder/'host-ingress'/f'{index:04d}.json')
    if (item['frameId'] != row['frameId'] or item['frameIndex'] != index
            or item['metadataFile'] != f'frame-{index:04d}.json'
            or item['imageFile'] != f'frame-{index:04d}.bgra.lzbitmap'
            or row['extClock'] != dict(sourceEarliest=item['sourceEarliest'], sourceLatest=item['sourceLatest'],
                                        availableAt=item['stdoutReadAt'])):
        raise ValueError('edge_frame_binding_changed')
    return np.asarray(side_image(folder, item, config).convert('RGB'))


def review(root, config, before, after):
    """전송 직전 두 쌍과 같은 명령의 OFF 뒤 첫 안정 두 쌍만 받는다."""
    rows = (*before, *after)
    evidence = dict(frames=[[t['frameId'], t['nearFrameId']] for t in rows],
                    controlEligible=False, trainingEligible=False, motionVerified=False)
    try:
        if (len(before) != 2 or len(after) != 2
                or any(len({t[k] for t in rows}) != 4 for k in ('frameId', 'nearFrameId'))
                or any(t.get('fault') or t.get('activeCommandId') or t.get('closeCommandId') for t in rows)
                or any(t['action'] != UP or not start_window(t['features']) for t in before)
                or any(not stable(a['features'], b['features'])
                       or a['candidateVerifiedOffAt'] != b['candidateVerifiedOffAt'] for a, b in (before, after))
                or not before[1]['candidateVerifiedOffAt'] < after[0]['candidateVerifiedOffAt']
                or any(not a[k]['sourceEarliest'] < b[k]['sourceEarliest'] for k in ('extClock', 'nearClock')
                       for a, b in zip(rows, rows[1:]))
                or any(t[k]['sourceEarliest'] <= t['candidateVerifiedOffAt']
                       for t in rows for k in ('extClock', 'nearClock'))):
            raise ValueError('edge_pairs_unverified')
        samples = [(_frame(root, config, t), t['features']) for t in rows]
        votes = []
        for (im0, a), (im1, b) in product(samples[:2], samples[2:]):
            vote = compare(im0, im1, a, b)
            vote['bothViews'] = bool(observed_progress(a, b, UP)
                                     and min(a['distalDepth'])-max(b['distalDepth']) > JITTER
                                     and a['ny']-b['ny'] > JITTER
                                     and b['nearBottomMargin']-a['nearBottomMargin'] > JITTER)
            votes.append(vote)
        evidence.update(comparisons=votes, motionVerified=all(v['upLeft'] and v['bothViews'] for v in votes))
    except (cv2.error, OSError, KeyError, TypeError, ValueError, OverflowError) as exc:
        evidence['error'] = 'edge_review_failed' if not isinstance(exc, ValueError) else str(exc)[:100]
    return evidence
