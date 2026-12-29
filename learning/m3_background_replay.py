"""고정된 측면 원본과 저장 프레임을 대조한다. 기준 갱신·좌표 보정·구동 없음."""
from hashlib import sha256

import cv2
import numpy as np
from PIL import Image

from learning.m3_direction_replay import DirectionReference, anchor_evidence, compare_direction
from learning.m3_marker_replay import _LIMIT
from learning.m3_sample_registration import CurrentBackground, _gray, verify_background
from learning.m3_visual_measurement import FixedAnchor, _require
from learning.open_side_approach import LEGACY_SIDE_VIEW


# 1080p 개발 구도에서 수동 지정. 다른 구도의 가동부 배제를 보장하지 않는다.
CORNER = (498, 818)
_OTHER = dict(wall_center=(370, 415), wall_lower=(320, 720), paper_top=(530, 85),
              paper_seam=(520, 439), upper_right=(1728, 85))


class _Candidate(FixedAnchor):
    """정지 기준의 템플릿 검사를 다른 위치에 그대로 적용한다."""

    def __init__(self, first, center):
        self.x, self.y = center
        self.template = self.zone(first)[9:-9, 9:-9].copy()
        self.points = cv2.goodFeaturesToTrack(self.template, 60, .02, 7)
        if self.points is not None:
            self.points += np.float32([self.x-44, self.y-45])
        try:
            self._match(self.zone(first))
            self.initial = None
        except ValueError as exc:
            self.initial = str(exc)

    def zone(self, gray):
        return gray[self.y-54:self.y+54, self.x-53:self.x+53]

    def _flow(self, first, current, out):
        # 템플릿 일치와 별도로 왕복 추적이 되는 특징점의 변위와 산포를 기록한다.
        p = self.points
        _require(p is not None and len(p) >= 10, 'patch_texture')
        options = dict(winSize=(21, 21), maxLevel=1)
        q, ok, err = cv2.calcOpticalFlowPyrLK(first, current, p, None, **options)
        back, returned, rev = cv2.calcOpticalFlowPyrLK(current, first, q, None, **options)
        valid = ((ok == 1) & (returned == 1) & (np.linalg.norm(back-p, axis=2) < .25)
                 & (err < 12) & (rev < 12)).ravel()
        delta = (q-p)[valid, 0]
        out.update(features=len(p), tracked=len(delta))
        _require(len(delta) >= max(10, .4*len(p)), 'patch_tracks')
        shift = np.median(delta, axis=0)
        spread = np.percentile(np.linalg.norm(delta-shift, axis=1), 90)
        out.update(shiftPx=shift.tolist(), displacementPx=float(np.linalg.norm(shift)),
                   spreadPx=float(spread))
        _require(spread < .5, 'patch_disagreement')
        _require(out['displacementPx'] < .5, 'patch_drift')

    def check(self, first, current):
        out = dict(center=[self.x, self.y], template=self.initial, flow=None)
        if not self.initial:
            try:
                out['score'], out['margin'] = self._match(self.zone(current))
            except ValueError as exc:
                out['template'] = str(exc)
        try:
            self._flow(first, current, out)
        except cv2.error:
            out['flow'] = 'patch_tracking_failed'
        except ValueError as exc:
            out['flow'] = str(exc)
        out['stable'] = out['template'] is None and out['flow'] is None
        return out


class BackgroundReplay:
    """같은 촬영의 첫 장과 턱 방향 기준을 묶는다. 과거 구도는 별도 모서리를 지정한다."""

    def __init__(self, first, view_id, direction=None, *, corner=CORNER):
        _require(view_id == LEGACY_SIDE_VIEW and isinstance(first, Image.Image),
                 'm3_sample_view_changed')
        _require(isinstance(corner, tuple) and len(corner) == 2
                 and all(type(v) is int for v in corner)
                 and 300 <= corner[0] <= 500 and 760 <= corner[1] <= 830, 'invalid_corner')
        self.background = CurrentBackground(first)
        self.source = sha256(first.tobytes()).hexdigest()
        self.direction = direction
        if direction is not None:
            _require(isinstance(direction, DirectionReference)
                     and self.source in direction.baseline.sources, 'direction_source_mismatch')
        self.origin = compare_direction(np.asarray(first), view_id, direction)['baseline'].get('contour')
        regions = dict(corner=corner)
        if corner == CORNER:
            regions.update(_OTHER)
        self.patches = {name: _Candidate(self.background.gray, point) for name, point in regions.items()}

    def check(self, image, view_id):
        _require(view_id == LEGACY_SIDE_VIEW and isinstance(image, Image.Image),
                 'm3_sample_view_changed')
        gray = _gray(image)
        rgb = np.asarray(image)
        direction = compare_direction(rgb, view_id, self.direction)
        baseline = direction['baseline']
        out = dict(controlEligible=False, trainingEligible=False, referenceSha256=self.source,
                   referenceFrame=sha256(image.tobytes()).hexdigest() == self.source,
                   patches={k: p.check(self.background.gray, gray) for k, p in self.patches.items()},
                   direction=direction, anchor=anchor_evidence(rgb, view_id))
        if self.origin is not None and 'contour' in baseline:
            out['contourDeltaPx'] = np.subtract(baseline['contour'], self.origin).tolist()
        try:
            stats = self.background.check(image)
            verify_background(stats, self.background.sha)
            out['registration'] = stats
        except ValueError as exc:
            out['registrationError'] = str(exc)
        out['backgroundStable'] = 'registration' in out and out['patches']['corner']['stable']
        if out['referenceFrame']:
            out['reason'] = 'reference_frame'
        elif not out['backgroundStable']:
            out['reason'] = 'background_unverified'
        elif direction['reason'] == 'reference_frame':
            out['reason'] = 'direction_reference'
        elif not direction['agrees'] or 'contourDeltaPx' not in out:
            out['reason'] = 'direction_unverified'
        else:
            observed = np.linalg.norm(out['contourDeltaPx'])
            predicted = np.linalg.norm(np.subtract(direction['predicted'], self.origin))
            out.update(observedPx=float(observed), predictedPx=float(predicted))
            if (observed >= _LIMIT) != (predicted >= _LIMIT):
                out['reason'] = 'change_disagreement'
            else:
                out['reason'] = 'tip_change_only' if observed >= _LIMIT else 'no_resolved_change'
        return out
