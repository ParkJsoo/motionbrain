"""고정 측면 구도의 닫기 이후 단계 재생. 제어기 호출·출력 권한이 없는 개발용 정책.

호출자는 동일 회차의 원본 해시, 연속 관측(가림·결측 포함), 정지 조회와 모델
투표를 보존한다. 수동 시연의 영상·각도 진단과 실행기 명령 검증을 분리한다.
영상상 복귀는 접촉력이나 물체의 하중이 탁자로 옮겨갔다는 증명이 아니다.
"""
from itertools import combinations
import hashlib
import io
import math
import re
import zlib
from zipfile import BadZipFile

import cv2
import numpy as np
from PIL import Image

from learning.action_execution import (V2_M4_IDS, canonical_request, check_v2_shoulder, checked_record, finite,
                                       m4_bound_speed, selected_outputs)
from learning.action_journal import digest
from learning.action_port import BoundedActionHTTP
from learning.device_adapter import DeviceReadError
from learning.dual_view_capture import verified_close_receipt
from learning.dual_view_policy import ACTIONS, Catalog, VisualControl, thumbnail, transition_output, usable
from learning.limited_scene_cycle_assessment import POLICY, _table, final_table_stability
from learning.near_gripper_tip_observer import (FRAGMENT_SCHEMA, POSTCLOSE_SCHEMA, MOUNT_SCHEMA, NearGripperTipObserver,
                                                needs_extended_tip_window, validate_observation)
from learning.open_side_approach import LEGACY_SIDE_VIEW, observe_side_tip
from learning.pink_prism_height import pink_prism_box
from learning.pre_lift import MAX_STOP_DRIFT_DEG, stability
from learning.sequence_approach import JITTER
from learning.stationary_pick_policy import UNRESOLVED_PX, stationary_pick_evidence
from learning.supervised_transport import SequencePort
from learning.table_grip import centered, overlap, stationary_object
from learning.whole_arm_release import SCHEMA, released_for_cycle, validate_geometry

STAGES = ('close', 'lift', 'lower', 'release', 'retreat')
LABELS = ('gripper/close', 'shoulder/up', 'shoulder/down', 'gripper/open', 'shoulder/up')
CLOCKS = ('extClock', 'nearClock')
AGE = .69
DISPATCH_RESERVE = .4
# 제어기의 무출력 완료 범위에 AS5600 한 칸과 소수 둘째 자리 표시 오차를 더한다.
M4_MIN_DELTA = .4 + 360 / 4096 + .005
# 이격의 개발용 영상 기준. 물리적 여유 거리로 환산하지 않는다.
TIP_ABOVE_TOP_PX = 20
MAX_TIP_RANGE_PX = 2
M4_SETTLE_SECONDS = 1.2


def _require(ok, reason):
    if not ok:
        raise ValueError(reason)


class PostcloseProposer:
    """기존 단계별 양안 시연의 최근접 투표. advance만으로 다음 단계로 건너뛰지 않는다."""

    def __init__(self, bank_bytes, sha256, configuration_sha256):
        _require(hashlib.sha256(bank_bytes).hexdigest() == sha256
                 and re.fullmatch('[0-9a-f]{64}', configuration_sha256), 'bank_binding_changed')
        self.sha256, self.configuration = sha256, configuration_sha256
        self.stages = {}
        try:
            with np.load(io.BytesIO(bank_bytes), allow_pickle=False) as bank:
                images, stages, labels = (bank[k] for k in ('features', 'stages', 'labels'))
        except (BadZipFile, EOFError, OSError, KeyError, TypeError, ValueError, RuntimeError, zlib.error) as exc:
            raise ValueError('invalid_stage_bank') from exc
        _require(images.shape == (len(labels), 4608) and labels.shape == stages.shape == (len(labels),)
                 and images.dtype == np.float32 and np.isfinite(images).all()
                 and images.min() >= 0 and images.max() <= 1, 'invalid_stage_features')
        for stage, action in zip(STAGES, LABELS):
            mask = stages == ('held_lift' if stage == 'lift' else stage)
            _require(set(labels[mask]) == {action, 'advance'}, 'incomplete_stage_bank')
            self.stages[stage] = images[mask], labels[mask], np.flatnonzero(mask)

    def vote(self, stage, side, near, *, view_id, configuration_sha256):
        _require(view_id == LEGACY_SIDE_VIEW and self.configuration == configuration_sha256
                 and side.size == (1920, 1080) and near.size == (320, 240), 'stage_view_mismatch')
        images, labels, source_rows = self.stages[stage]
        query = np.concatenate([thumbnail(image).ravel() for image in (side, near)])
        distances = np.mean((images-query)**2, axis=1)
        best = distances.min()
        matches = distances == best
        closest = set(labels[matches])
        proposal = str(next(iter(closest))) if len(closest) == 1 else 'ambiguous'
        label = proposal if proposal in ACTIONS else 'hold'
        # Keep original zero-based bank indices, including every tied source.
        return dict(stage=stage, bankSha256=self.sha256, nearestMse=float(best),
                    nearestBankRows=source_rows[matches].tolist(),
                    proposal=proposal, action=label, modelAction=label, policyAction=label)


def prism_external(rgb, reference_height, view_id):
    _require(view_id == LEGACY_SIDE_VIEW and finite(reference_height) and reference_height > 0
             and rgb.shape == (1080, 1920, 3) and rgb.dtype == np.uint8, 'unregistered_prism_view')
    box = pink_prism_box(rgb, reference_height)
    _require(box is not None, 'missing_or_ambiguous_prism')
    x, y, w, h = box
    obj = dict(bbox=list(box), center=[x+w/2, y+h/2], bottom=y+h, upright=h >= 2*w)
    return dict(imageSha256=hashlib.sha256(rgb.tobytes()).hexdigest(), object=obj)


def _retreat_depths(rgb, tip, box):
    """턱끝의 5열과 기둥 폭에 걸친 같은 턱 성분의 최하단을 기둥 윗변에 대해 측정한다."""
    x, y, w, _ = box
    u, v = map(round, tip)
    left, right = min(x, u), max(x+w, u+5)
    if v < 8 or v+9 > rgb.shape[0] or left < 0 or right > rgb.shape[1]:
        return None
    # 기둥 오른쪽을 지나 안쪽으로 돌아온 턱 아래 면도 같은 성분이다.
    # 먼저 전체 영상에서 끝점과 연결된 부분을 찾고 마지막에 투영 폭을 제한한다.
    brightness = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)[:, :, 2]
    depths = []
    for threshold in (65, 80, 95):
        mask = np.uint8(brightness < threshold)
        edge = mask[v-8:v+9, u:u+5]
        ys, xs = np.nonzero(edge)
        if len(ys) < 4:
            return None
        seed = (u+int(xs[0]), v-8+int(ys[0]))
        area, _, _, (bx, by, _, height) = cv2.floodFill(mask, None, seed, 2, flags=8)
        if np.any(edge == 1) or abs(bx-u) > JITTER or area < 200 or by+height >= len(mask):
            return None
        rows = np.flatnonzero((mask[:, left:right] == 2).any(axis=1))
        depths.append(int(rows[-1])-y)
    return depths


def prism_pair(rgb, near_jpeg, reference_height, view_id, sample, *, retreat=False):
    """side_image로 복원한 RGB와 검증한 집게 원본을 같은 시각의 판독에 결합한다."""
    external = prism_external(rgb, reference_height, view_id)
    row = {k: sample[k] for k in (*CLOCKS, 'frameId', 'nearFrameId', 'decidedAt')}
    for key in ('stage', 'bankSha256', 'proposal', 'nearestMse',
                'fault', 'activeCommandId', 'activeAcknowledgedAt', 'closeCommandId', 'unsafeMotionCommandId',
                'motionDecision', 'modelDecision', 'supervisedMotor', 'observationExpiredAt',
                'sideStop', 'unsafeHoldSinceAdmission', 'candidateVerifiedOffAt', 'eligibleActions',
                'nearObservationMode', 'sideObservationMode', 'lastDissent', 'lastUnsafeHold', 'previousCommandId',
                'policyAction', 'modelAction', 'action'):
        if key in sample:
            row[key] = sample[key]
    if 'nearestBankRows' in sample:
        row['nearestBankRows'] = list(sample['nearestBankRows'])
    _require(isinstance(near_jpeg, bytes) and near_jpeg.startswith(b'\xff\xd8')
             and near_jpeg.endswith(b'\xff\xd9'), 'near_source_missing')
    row.update(schema=SCHEMA, viewId=view_id, referenceHeight=reference_height, external=external,
               nearSha256=hashlib.sha256(near_jpeg).hexdigest())
    if retreat or row.get('stage') == 'approach':
        # 이격하면서 집게 카메라에서 기둥이 사라질 수 있다. 측면에서 별도로 확인한다.
        tip, mode = observe_side_tip(rgb, view_id=view_id)
        row.update(tipX=tip[0], tipY=tip[1], trackingMode=mode)
    if retreat:
        # 물체가 근접 시야에서 사라져도 두 번째 카메라의 정상 원본은 필요하다.
        try:
            with Image.open(io.BytesIO(near_jpeg)) as image:
                _require(image.format == 'JPEG' and image.size == (320, 240), 'invalid_retreat_image')
                image.load()
        except (OSError, Image.DecompressionBombError) as exc:
            raise ValueError('invalid_retreat_image') from exc
        row['retreatDepthPx'] = _retreat_depths(rgb, tip, external['object']['bbox'])
    else:
        row['near'] = NearGripperTipObserver(policy_version=6).observe(near_jpeg)
        row['jawEvidence'] = stationary_pick_evidence(
            rgb, near_jpeg, external['object']['bbox'].copy(), row['near'], view_id=view_id,
            extended_tips=needs_extended_tip_window(row['near']))
    row['jawBinding'] = _jaw_binding(row)
    return row


def _jaw_binding(row):
    """같은 판독의 원본 해시·기하·윤곽을 묶는다. 원본 검증은 재생 호출자의 책임이다."""
    keys = ('frameId', 'nearFrameId', *CLOCKS, 'decidedAt', 'viewId', 'referenceHeight',
            'external', 'nearSha256')
    if 'retreatDepthPx' in row:
        keys += ('tipX', 'tipY', 'trackingMode', 'retreatDepthPx')
    else:
        keys += ('near', 'jawEvidence')
        if row.get('stage') == 'approach' and row['jawEvidence'].get('sideOverlapDepthPx') is None:
            keys += ('tipX', 'tipY', 'trackingMode')
    return digest({key: row[key] for key in keys})


def _check_external(row, base, boundary):
    _require(not row.get('fault') and not row.get('activeCommandId')
             and re.fullmatch('[0-9a-f]{64}', row['nearSha256']), 'stationary_pair_required')
    _require(all(row.get(key) == base.get(key) for key in ('nearObservationMode', 'sideObservationMode')),
             'observation_mode_changed')
    height = row['referenceHeight']
    _require(row['schema'] == SCHEMA and row['viewId'] == LEGACY_SIDE_VIEW
             and finite(height) and height > 0 and height == base['referenceHeight']
             and usable(row, boundary, row['decidedAt'], AGE, AGE), 'changed_view_or_stale_pair')
    validate_geometry(row['external'])
    obj = row['external']['object']
    _require(obj['upright'] and .94*height <= obj['bbox'][3] <= 1.08*height, 'upright_scale_required')
    return obj


def _check_pair(row, base, boundary, *, retreat=False):
    obj = _check_external(row, base, boundary)
    if retreat:
        _require(row['trackingMode'] == 'paired_markers' and finite(row['tipX']) and 0 <= row['tipX'] < 1920
                 and finite(row['tipY'])
                 and 0 <= row['tipY'] <= obj['bbox'][1]-TIP_ABOVE_TOP_PX, 'retreat_not_clear')
    else:
        near = row['near']
        validate_observation(near)
        _require(near['schemaVersion'] in (FRAGMENT_SCHEMA, POSTCLOSE_SCHEMA, MOUNT_SCHEMA)
                 and near['observationContractSha256'] == base['near']['observationContractSha256']
                 and near['imageSha256'] == row['nearSha256'],
                 'near_observation_contract_changed')
    return obj


def _between(frames, before, after):
    if not isinstance(frames, list) or len(frames) != 2:
        return False
    for key, frame in zip(('frameId', 'nearFrameId'), frames):
        session, index = frame.rsplit(':', 1)
        left, lo = before[key].rsplit(':', 1)
        right, hi = after[key].rsplit(':', 1)
        if not (session == left == right and index.isdecimal() and int(lo) < int(index) < int(hi)):
            return False
    return True


def _sequence(previous, row):
    for field, clock in zip(('frameId', 'nearFrameId'), CLOCKS):
        session, index = previous[field].rsplit(':', 1)
        new_session, new_index = row[field].rsplit(':', 1)
        _require(session and session == new_session and index.isdecimal() and new_index.isdecimal()
                 and int(index) < int(new_index)
                 and previous[clock]['sourceLatest'] < row[clock]['sourceEarliest'],
                 'reused_frame_or_changed_session')
    _require(previous['decidedAt'] < row['decidedAt'], 'decision_order_changed')


class _HoldRejected(ValueError):
    def __init__(self, reason, row, **metrics):
        super().__init__(reason)
        self.pair = dict(frames=[row['frameId'], row['nearFrameId']], **metrics)


def _held(row):
    near = row['near']
    if near['nearClosingVisibilityGate']['passed'] is not True:
        raise _HoldRejected('postclose_visibility_failed', row)
    gap, width = near['state'][2], near['objectVisibleWidthPx']
    limit = POLICY['maximumCloseGapAboveObjectWidthPx']
    if not gap <= width + limit:
        raise _HoldRejected('postclose_gap_too_wide', row, gapAboveVisibleWidthPx=gap-width, limitPx=limit)


def _retained(origin, row):
    start, current = origin['near']['state'], row['near']['state']
    shift = math.dist(start[:2], current[:2])
    gap_change = abs(start[2]-current[2])
    if shift > POLICY['maximumGripperRelativeDistancePx'] or gap_change > POLICY['maximumRetentionGapChangePx']:
        raise _HoldRejected('object_slipped', row, shiftPx=shift, gapChangePx=gap_change)


def _source_span(pairs):
    return min(pairs[-1][k]['sourceEarliest'] for k in CLOCKS) - max(pairs[0][k]['sourceLatest'] for k in CLOCKS)


def _maximum_gap(pairs):
    return max(b[k]['sourceLatest']-a[k]['sourceEarliest'] for a, b in zip(pairs, pairs[1:]) for k in CLOCKS)


def _table_origin(obj, grasp_x):
    """탁상 밑면은 열린 상태에 고정한다. 수동 재생에서 검증한 가로 기준만 선택한다."""
    if grasp_x is None:
        return obj
    _require(finite(grasp_x) and 2*abs(grasp_x-obj['center'][0]) < obj['bbox'][2],
             'invalid_grasp_reference')
    return dict(center=[grasp_x, obj['center'][1]], bottom=obj['bottom'], upright=obj['upright'])


def _window(stage, baseline, pairs, after, before_open, grasp_x=None):
    _require(stage in STAGES and isinstance(pairs, list) and len(pairs) >= 2, 'two_new_pairs_required')
    base = _check_pair(baseline, baseline, 0)
    _require(finite(after) and after > baseline['decidedAt'], 'invalid_stop_boundary')
    if stage == 'lift':
        _held(baseline)
    prev = before_open if stage == 'release' else baseline
    if stage == 'release':
        _sequence(baseline, prev)
        before = _check_pair(prev, baseline, baseline['decidedAt'])
        _held(prev)
        _require(prev['decidedAt'] < after, 'invalid_preopen_boundary')
        # A drop while opening can also leave the object at its saved position.
        try:
            _table(base, before)
        except ValueError as exc:
            raise _HoldRejected('before_open_not_at_table', prev,
                                bottomDeltaPx=before['bottom'] - base['bottom'],
                                centerXDeltaPx=before['center'][0] - base['center'][0]) from exc
    objects = []
    for row in pairs:
        _sequence(prev, row)
        objects.append(_check_pair(row, baseline, after, retreat=stage == 'retreat'))
        if stage in ('close', 'lift', 'lower'):
            _held(row)
        prev = row
    span = _source_span(pairs)
    metrics = dict(count=len(pairs), spanSeconds=span,
                   risePx=[base['bottom']-o['bottom'] for o in objects])
    if stage == 'lift':
        _require(min(metrics['risePx']) >= POLICY['minimumObjectRisePx'], 'insufficient_lift')
        _require(all(math.dist(a['center'], b['center']) <= POLICY['maximumStableCenterDistancePx']
                     for a, b in combinations(objects, 2)), 'unstable_lift')
        for row in pairs:
            _retained(baseline, row)
    else:
        _require(grasp_x is None or stage in ('close', 'lower'), 'invalid_grasp_stage')
        stable = final_table_stability(_table_origin(base, grasp_x), objects)
        _require(stable['accepted'], stable['evidence'].get('reason', 'unstable_table'))
        if stage == 'close':
            _require(all(r['near']['state'][2] < baseline['near']['state'][2] for r in pairs),
                     'gap_did_not_decrease')
        if stage == 'release':
            for row in pairs:
                opened = released_for_cycle(before_open, row, baseline, decision_at=row['decidedAt'])
                _require(opened['accepted'], opened['evidence'].get('reason', 'release_unverified'))
    if stage in ('lift', 'lower', 'retreat'):
        _require(span >= POLICY['minimumSourceSeparationSeconds'], 'observation_span_too_short')
        metrics['maximumGapSeconds'] = _maximum_gap(pairs)
        _require(metrics['maximumGapSeconds'] <= AGE, 'observation_gap')
    if stage == 'retreat':
        ranges = [max(row[k] for row in pairs)-min(row[k] for row in pairs) for k in ('tipX', 'tipY')]
        _require(max(ranges) <= MAX_TIP_RANGE_PX, 'retreat_tip_unstable')
        for row in pairs:
            depths = row.get('retreatDepthPx')
            if ('near' in row or 'jawEvidence' in row or not isinstance(depths, list)
                    or len(depths) != 3 or not all(map(finite, depths))
                    or row.get('jawBinding') != _jaw_binding(row)
                    or max(depths)-min(depths) > 4 or max(depths) >= -JITTER):
                raise _HoldRejected('retreat_lower_edge_unverified', row)
        if max(max(r['retreatDepthPx'][i] for r in pairs)-min(r['retreatDepthPx'][i] for r in pairs)
               for i in range(3)) > MAX_TIP_RANGE_PX:
            raise ValueError('retreat_lower_edge_unstable')
        metrics['tipRangePx'] = ranges
        metrics['minLowerEdgeClearancePx'] = -max(max(r['retreatDepthPx']) for r in pairs)
    return metrics


def assess_window(stage, baseline, pairs, *, after, before_open=None, hold_references=(), grasp_x=None):
    """정지 후 한 단계의 영상만 판정한다. 명령이나 이전 단계의 성공을 추론하지 않는다."""
    try:
        metrics = _window(stage, baseline, pairs, after, before_open, grasp_x)
        if stage == 'lower':
            # 탁상 복귀는 닫기 전 외부 영상, 파지 유지는 닫기·들기 뒤의 근접 영상 기준.
            for origin in hold_references:
                _check_pair(origin, baseline, 0)
                for row in pairs:
                    _retained(origin, row)
        return dict(accepted=True, stage=stage, metrics=metrics)
    except _HoldRejected as exc:
        return dict(accepted=False, stage=stage, reason=str(exc), failedPair=exc.pair)
    except (KeyError, TypeError, ValueError, IndexError, AttributeError, OverflowError) as exc:
        return dict(accepted=False, stage=stage, reason=str(exc))


def _jaw_distances(row):
    evidence = row.get('jawEvidence')
    if 'retreatDepthPx' in row or not isinstance(evidence, dict) or row.get('jawBinding') != _jaw_binding(row):
        raise _HoldRejected('jaw_evidence_unbound', row)
    distances = evidence.get('nearContourDistancesPx')
    if (evidence.get('nearGapPx') != row['near']['state'][2]
            or not isinstance(distances, list) or len(distances) != 2
            or not all(finite(v) and v >= 0 for v in distances)):
        raise _HoldRejected('jaw_contours_unverified', row)
    return distances


def _side_overlap_status(row):
    """같은 쌍의 결합 확인 후에만 호출한다. 미검출과 측정값 미달을 구별한다."""
    evidence = row['jawEvidence']
    if evidence.get('sideJawComponentVerified') is not True:
        return 'component_unverified'
    depths = evidence.get('sideOverlapDepthPx')
    if depths is None:
        return 'unobserved'
    if (not isinstance(depths, list) or len(depths) != 3 or not all(finite(d) for d in depths)):
        return 'invalid_measurement'
    return 'in_range' if overlap(depths, row['external']['object']['bbox'][3]) else 'out_of_range'


def _jaw_transition(row, *, released):
    distances = _jaw_distances(row)
    profile = row['jawEvidence'].get('nearProfileDistancesPx')
    if (not isinstance(profile, list) or len(profile) != 2
            or not all(finite(v) and v >= 0 for v in profile)):
        raise _HoldRejected('jaw_profile_unverified', row)
    if released:
        if min(*distances, *profile) <= UNRESOLVED_PX:
            raise _HoldRejected('released_contours_not_clear', row, distancesPx=distances)
        return
    if max(distances) > UNRESOLVED_PX:
        reason = 'one_sided_close' if min(distances) <= UNRESOLVED_PX else 'both_jaws_distant'
        raise _HoldRejected(reason, row, distancesPx=distances)
    if max(profile) > UNRESOLVED_PX:
        raise _HoldRejected('jaw_profile_not_close', row, distancesPx=profile)
    if _side_overlap_status(row) != 'in_range':
        raise _HoldRejected('postclose_side_overlap_unverified', row)


def _joint_rise(closed, raised):
    """같은 측면 구도에서 턱 하단과 물체 밑면이 함께 올라왔는지 검사한다."""
    def lower_edge(row):
        depths = row['jawEvidence'].get('sideDistalDepthPx')
        box = row['external']['object']['bbox']
        if not overlap(depths, box[3]):
            raise _HoldRejected('jaw_depth_unverified', row)
        return [box[1]+d for d in depths]

    rise = closed['external']['object']['bottom'] - raised['external']['object']['bottom']
    jaw = [a-b for a, b in zip(lower_edge(closed), lower_edge(raised))]
    if (min(jaw) < POLICY['minimumObjectRisePx']
            or max(abs(d-rise) for d in jaw) > POLICY['maximumStableCenterDistancePx']):
        raise _HoldRejected('jaw_object_rise_disagreement', raised, objectRisePx=rise, jawRisePx=jaw)
    return jaw


def _release_scene(before, pairs):
    """열기 전후 두 시야의 물체 경계가 유지되어야 한다. 뒤이은 이격은 별도로 본다."""
    def boxes(row):
        return dict(sideBox=row['external']['object']['bbox'], nearBox=row['near']['object']['bbox'])

    for a, b in combinations([before, *pairs], 2):
        if not b['near']['nearClosingVisibilityGate']['passed'] or not stationary_object(boxes(a), boxes(b)):
            raise _HoldRejected('release_scene_changed', b)


def _open_scene(rows, table, boundary, *, closing):
    """열린 턱의 정지 쌍에서 외부 영상 턱끝과 집게 위 물체의 상대 위치를 확인한다."""
    _require(len(rows) == 2 and VisualControl._independent(*rows), 'two_approach_pairs_required')
    _sequence(*rows)
    samples = []
    for row in rows:
        obj = _check_pair(row, table, boundary)
        _jaw_transition(row, released=True)
        evidence = row['jawEvidence']
        depth = evidence['sideDistalDepthPx']
        _require(evidence['sideJawComponentVerified'] is True
                 and overlap(evidence['sideOverlapDepthPx'], obj['bbox'][3])
                 and isinstance(depth, list) and len(depth) == 3 and all(map(finite, depth))
                 and max(depth)-min(depth) <= 4 and min(depth) > 0 and max(depth) < obj['bbox'][3]-4
                 and row['near']['nearClosingVisibilityGate']['passed'] is True,
                 'approach_geometry_unverified')
        distances = evidence['nearContourDistancesPx']
        if closing:
            _require(min(distances) >= 12
                     and centered(dict(nx=row['near']['state'][0], contourDistances=distances)),
                     'preclose_alignment_unverified')
        x, y, w, h = obj['bbox']
        nx, ny, gap = row['near']['state']
        samples.append(dict(obj=(x+w/2, y, y+h), nx=nx, ny=ny, gap=gap, depth=depth, top=y,
                            contours=distances, overlap=evidence['sideOverlapDepthPx']))
    first, last = samples
    _require(all(abs(first[k]-last[k]) <= JITTER for k in ('nx', 'ny', 'gap'))
             and all(abs(a-b) <= JITTER for key in ('obj', 'depth', 'contours', 'overlap')
                     for a, b in zip(first[key], last[key])),
             'approach_scene_unstable')
    return samples


def assess_transition(stage, baseline, pairs, *, after, before_open=None, hold_references=(), grasp_x=None):
    """단독 구간의 통과와 다음 단계에 필요한 양쪽 윤곽을 구분한다."""
    verdict = assess_window(stage, baseline, pairs, after=after, before_open=before_open,
                            hold_references=hold_references, grasp_x=grasp_x)
    if not verdict['accepted'] or stage == 'retreat':
        return verdict
    try:
        if stage == 'lift':
            _jaw_transition(baseline, released=False)
        if stage == 'lower':
            _require(isinstance(hold_references, (tuple, list)) and len(hold_references) == 2,
                     'two_hold_references_required')
            closed, raised = hold_references
            prev = baseline
            for ref in hold_references:
                _sequence(prev, ref)
                _check_pair(ref, baseline, prev['decidedAt'])
                _held(ref)
                _jaw_transition(ref, released=False)
                prev = ref
            _sequence(prev, pairs[0])
            _require(prev['decidedAt'] < after, 'invalid_lower_boundary')
            _table(_table_origin(baseline['external']['object'], grasp_x), closed['external']['object'])
            _require(closed['external']['object']['bottom'] - raised['external']['object']['bottom']
                     >= POLICY['minimumObjectRisePx'], 'insufficient_lift')
            _retained(closed, raised)
            _joint_rise(closed, raised)
        if stage == 'release':
            _jaw_transition(before_open, released=False)
        for row in pairs:
            _jaw_transition(row, released=stage == 'release')
        if stage == 'lift':
            verdict['metrics']['jawRisePx'] = [_joint_rise(baseline, row) for row in pairs]
        if stage == 'release':
            _release_scene(before_open, pairs)
    except _HoldRejected as exc:
        return dict(verdict, accepted=False, reason=str(exc), failedPair=exc.pair)
    except (KeyError, TypeError, ValueError, IndexError, AttributeError, OverflowError):
        return dict(verdict, accepted=False, reason='invalid_jaw_evidence')
    if stage == 'close':
        try:
            _require(_maximum_gap(pairs) <= AGE, 'observation_gap')
            verdict['preLift'] = dict(state='lift_candidate', controlEligible=False, **stability(
                baseline['external']['object'], [r['external']['object'] for r in pairs],
                [r['near']['state'] for r in pairs]))
        except ValueError as exc:
            return dict(verdict, accepted=False, reason=str(exc))
    return verdict


def assess_load_return(table, pairs, *, after, decision_at, table_deg, stopped_degrees, grasp_x=None):
    """열기 전까지의 관측만으로 탁상 복귀와 지지 불명을 구분한다.

    table은 같은 회차의 닫기 전 외부 기준이다. 현재의 양안·M4만 정지 뒤 창에 넣는다.
    각도는 호출자가 5축 OFF와 센서 유효성을 확인한 시간 순서의 값이다. 단독 호출은
    구동 이력이나 기계 정지를 인증하지 않는다. 한 쌍의 위치 단서와 전이 조건을 분리한다.
    """
    out = dict(action='hold', releaseAllowed=False, loadTransferVerified=False, controlEligible=False,
               position='unknown', support='unknown', blockers=[], pairs=[])
    blockers = out['blockers']
    try:
        _require(finite(after) and finite(decision_at) and 0 < after < decision_at, 'invalid_return_clock')
        _require(isinstance(pairs, list) and pairs, 'no_return_pairs')
        base = _table_origin(_check_pair(table, table, 0), grasp_x)
        _require(table['decidedAt'] < after and table.get('unsafeMotionCommandId') is None
                 and table.get('activeAcknowledgedAt') is None
                 and table['near']['nearClosingVisibilityGate']['passed'] is True, 'invalid_table_reference')
        _jaw_transition(table, released=True)
        prev = table
        for row in pairs:
            _sequence(prev, row)
            _require(row['decidedAt'] <= decision_at and row.get('unsafeMotionCommandId') is None
                     and row.get('activeAcknowledgedAt') is None
                     and row.get('previousCommandId') == pairs[0].get('previousCommandId'),
                     'invalid_return_observation')
            obj = _check_pair(row, table, after)
            _held(row)
            _jaw_transition(row, released=False)
            rise = base['bottom']-obj['bottom']
            dx = obj['center'][0]-base['center'][0]
            out['pairs'].append(dict(frames=[row['frameId'], row['nearFrameId']], risePx=rise,
                                     shiftXPx=dx, gapPx=row['near']['state'][2],
                                     contoursPx=list(row['jawEvidence']['nearContourDistancesPx'])))
            prev = row
        tolerance = POLICY['maximumTableBottomDifferencePx']
        centered_x = all(abs(p['shiftXPx']) <= POLICY['maximumTableCenterXDifferencePx'] for p in out['pairs'])
        if len(pairs) == 1:
            # 한 쌍에서는 위치만 판독한다.
            at_table = centered_x and abs(out['pairs'][0]['risePx']) <= tolerance
        else:
            at_table = final_table_stability(base, [r['external']['object'] for r in pairs])['accepted']
        if at_table:
            out['position'] = 'table_height_between_jaws'
        elif centered_x and all(p['risePx'] > tolerance for p in out['pairs']):
            out['position'] = 'above_table_between_jaws'
            blockers.append('above_table')
        else:
            blockers.append('table_position_unverified')
        if not (finite(table_deg) and 0 <= table_deg < 360 and isinstance(stopped_degrees, (list, tuple))
                and stopped_degrees and all(finite(v) and 0 <= v < 360 for v in stopped_degrees)):
            blockers.append('return_angle_unavailable')
        else:
            out['angleDeltaDeg'] = [v-table_deg for v in stopped_degrees]
            if max(map(abs, out['angleDeltaDeg'])) > .5:
                blockers.append('table_pose_lost')
            if len(stopped_degrees) < 2:
                blockers.append('two_off_angles_required')
            elif round(max(stopped_degrees)-min(stopped_degrees), 10) > MAX_STOP_DRIFT_DEG:
                blockers.append('post_stop_drift')
        out['settledPairs'] = sum(min(r[k]['sourceEarliest'] for k in CLOCKS) > after + M4_SETTLE_SECONDS
                                  for r in pairs)
        if out['settledPairs'] != len(pairs):
            blockers.append('settling_interval_missing')
        if not usable(pairs[-1], after, decision_at, AGE, AGE):
            blockers.append('expired_return_observation')
        if len(pairs) < 2:
            blockers.append('two_new_pairs_required')
        else:
            out.update(spanSeconds=_source_span(pairs), maximumGapSeconds=_maximum_gap(pairs))
            if out['spanSeconds'] < POLICY['minimumSourceSeparationSeconds']:
                blockers.append('observation_span_too_short')
            if out['maximumGapSeconds'] > AGE:
                blockers.append('observation_gap')
    except (KeyError, TypeError, ValueError, IndexError, AttributeError, OverflowError) as exc:
        blockers.append(str(exc) if isinstance(exc, ValueError) else 'invalid_return_evidence')
    # 같은 높이에서 물체를 집게가 지지할 수도 있다. 개방 후 장면으로 이 판단을 바꾸지 않는다.
    blockers.append('load_transfer_unverified')
    return dict(out, reason=blockers[0])


def route_blockers(profiles, state):
    """들기 전 현재 각도와 예정 목표에서 왕복·개방·이격의 명령 방향을 검사한다."""
    angle = SequencePort._shoulder_angle(state)
    table_angle = angle
    shoulder = state['shoulderAngle']
    catalog = Catalog(profiles)
    blockers = []
    for stage, label in zip(STAGES[1:], LABELS[1:]):
        if label not in catalog.profiles:
            blockers.append(stage + '_profile_missing')
            if label.startswith('shoulder/'):
                angle = None
            continue
        if angle is not None and label not in catalog.eligible_at(angle):
            blockers.append(stage + '_pose_unsupported')
        elif angle is not None and label.startswith('shoulder/'):
            # 하강과 이격은 이전 목표에 ±0.5° 정지 편차가 있어도 이동이 필요해야 한다.
            delta = abs(profiles[label]['command']['targetDegrees'] - angle)
            if delta <= M4_MIN_DELTA + (0 if stage == 'lift' else .5):
                blockers.append(stage + '_travel_too_small')
        if label.startswith('shoulder/'):
            angle = profiles[label]['command']['targetDegrees']
            if not shoulder['manualDownBoundaryDeg'] + 4 < angle < shoulder['manualUpBoundaryDeg'] - 4:
                blockers.append(stage + '_target_outside_feedback_range')
            if stage == 'lower' and abs(angle - table_angle) > .5:
                blockers.append('lower_target_not_at_table_pose')
    return blockers


def _check_motion(label, command, *angles):
    motor, sign = ACTIONS[label]
    if motor == 4:
        _require(all(sign*(command['targetDegrees']-a) > M4_MIN_DELTA for a in angles),
                 'insufficient_shoulder_motion')


def _check_table_pose(profiles, start, *angles):
    # Limit total drift even if target rounding and stop error have the same sign.
    initial = SequencePort._shoulder_angle(start['off']['state'])
    target = profiles['shoulder/down']['command']['targetDegrees']
    _require(all(abs(v-initial) <= .5 and abs(v-target) <= .5 for v in angles),
             'table_pose_lost')


def _off(snapshot, boot, cursor, boundary):
    state = snapshot['state']
    BoundedActionHTTP.verify_off_cursor(state, boot, cursor, state='ARMED')
    _require(finite(snapshot['at']) and snapshot['at'] >= boundary
             and state['shoulderAngle']['active'] is False, 'unverified_stop_time_or_pose')
    return SequencePort._shoulder_angle(state)


def _continue_observation(row):
    """같은 행동명이 남아 있어도 명시적인 중단·위험 신호가 우선한다."""
    return (not row.get('fault') and row.get('unsafeMotionCommandId') is None
            and row.get('supervisedMotor') is None and row.get('unsafeHoldSinceAdmission', False) is False
            and row.get('motionDecision', 'continue') == row.get('modelDecision', 'continue') == 'continue'
            and 'sideStop' not in row and 'observationExpiredAt' not in row)


def _stationary_context(rows, stage, after, parent_id, bank):
    """모든 정지 관측을 직전 명령과 연결한다. 마지막 이격 관측에는 다음 투표가 없다."""
    _require(all(_continue_observation(row) for row in rows), 'unsafe_motion_before_off')
    oldest = min(rows[0][k]['sourceEarliest'] for k in CLOCKS)
    _require(all(finite(r.get('lastUnsafeHold')) and 0 <= r['lastUnsafeHold'] <= oldest for r in rows),
             'approach_admission_unverified' if stage == 'approach' else 'unsafe_motion_before_off')
    _require(all(row.get('activeCommandId') is None and row.get('activeAcknowledgedAt') is None
                 and row.get('previousCommandId', '') == parent_id and row.get('stage') == stage
                 and row.get('bankSha256') == bank and row.get('candidateVerifiedOffAt') == after
                 and row.get('closeCommandId') == (parent_id if stage == 'lift' else None)
                 for row in rows), 'unbound_stationary_observation')


def _votes(rows, label, after, now, eligible):
    _require(len(rows) >= 2 and VisualControl._independent(*rows[-2:]), 'two_independent_votes_required')
    oldest = min(rows[-2][k]['sourceEarliest'] for k in CLOCKS)
    _require(all(
        _continue_observation(row) and usable(row, after, now, AGE, AGE) and row['decidedAt'] <= now
        and row.get('eligibleActions') == eligible
        and isinstance(row.get('lastDissent'), dict) and finite(row['lastDissent'].get(label, 0))
        and 0 <= row['lastDissent'].get(label, 0) <= oldest
        and row.get('proposal', label) == row['policyAction'] == row['modelAction'] == row['action'] == label
        for row in rows[-2:]), 'fresh_agreeing_model_votes_required')


def _uninterrupted(result):
    return (result['executionState'] == 'known_terminal' and result['dispatchAttempted'] is True
            and result['automaticRetry'] is False
            and all(result.get(k, False) is False for k in ('replayed', 'cancelAttempted', 'cancelConfirmed',
                                                           'closeTransitionBlocked'))
            and not any(k in result for k in ('transitionOutputError', 'observationExpiredAt', 'visualTerminationUnverified',
                                              'recoveredAfterReadError', 'failedReadStage')))


def _no_planned_stop(result):
    return (result.get('plannedStopAttempted', False) is False
            and result.get('plannedStopConfirmed', False) is False
            and result['action']['record']['reason'] != 'planned_stop')


def _check_feedback(result, admitted, stopped, *, approach=False):
    """제출 쌍의 기한부터 OFF까지 이어져야 한다. 늦은 관측이나 같은 쌍으로 기한을 연장하지 않는다."""
    invalid = 'approach_feedback_invalid' if approach else 'motion_feedback_unverified'
    missing = 'approach_feedback_missing' if approach else invalid
    action, feedback = result['action'], result['motionFeedback']
    start = action['startHostBounds']
    ack = last = start['latest']
    end = action['outputOffHostBounds']['latest']
    deadline = min(admitted[k]['sourceEarliest'] for k in CLOCKS) + AGE
    previous = admitted
    count = 0
    observed = False
    _require(isinstance(feedback, list), invalid)
    for poll in feedback:
        at, expiry = poll.get('at'), poll.get('visualDeadline')
        _require(_continue_observation(poll) and poll.get('decision') == 'continue'
                 and poll.get('unsafeHoldSinceAdmission') is False and poll.get('acknowledged') == ack
                 and finite(at) and last <= at <= end and at < deadline and finite(expiry)
                 and type(poll.get('postAckPair')) is bool, invalid)
        last = at
        if not poll['postAckPair']:
            _require(not count and expiry == deadline, invalid)
            continue
        frames = poll['frames']
        _require(ack < at and poll['modelAction'] == poll['effectiveAction'] == result['actionLabel']
                 and poll.get('activeCommandId') == result['commandId']
                 and poll.get('activeAcknowledgedAt') == ack, invalid)
        if not count or frames != [previous['frameId'], previous['nearFrameId']]:
            _require(_between(frames, previous, stopped),
                     'approach_feedback_disconnected' if approach else invalid)
            _require(max(deadline, ack + AGE, at) < expiry <= at + AGE, invalid)
            previous = dict(frameId=frames[0], nearFrameId=frames[1])
            count += 1
            deadline = expiry
        else:
            _require(expiry == deadline, invalid)
        observed |= at < start['earliest'] + action['record']['elapsedMs']/1000
    reported = result.get('observedRunningPairs', count)
    _require(observed and type(reported) is int and reported == count, missing)
    _require(end < deadline, invalid)


def _receipt(result, catalog, index, angle, boot, cursor, rows, used, clock, ordinal, stopped):
    label = LABELS[index]
    cid = result['commandId']
    a = result['action']
    req = canonical_request(a['request'])
    _require(cid not in used and _uninterrupted(result) and result['actionLabel'] == label
             and type(result.get('transitionOffSequence')) is int
             and result['transitionOffSequence'] == cursor
             and req == catalog.request(label, angle, boot, cid)
             and result['admissionPairs'] == [[r['frameId'], r['nearFrameId']] for r in rows[-2:]],
             'unverified_or_repeated_action')
    rec = checked_record(a['record'], req)
    _require(ordinal is None or rec['ordinal'] == ordinal + 1, 'nonconsecutive_action_ordinal')
    if index == 0:
        verified_close_receipt(boot, result)
    else:
        _require(rec['state'] == 'completed', 'action_not_completed')
    baseline = dict(bootId=boot, entries=[dict(sequence=cursor)], dropped=0)
    writes = selected_outputs(a['outputLog'], rec, baseline)['entries']
    last = writes[-1]['sequence']
    bounds = a['outputSequenceBounds']
    _require(writes == a['outputLog']['entries'] and bounds['first'] == cursor+1
             and bounds['last'] == last and bounds['evidenceRef'] == 'host-journal:' + cid,
             'wrong_direction_or_output_interval')
    _require(_no_planned_stop(result),
             'shoulder_not_settled' if req['motor'] == 4 else 'action_not_completed')
    if req['motor'] == 4:
        # 접근 중 계획 정지는 허용해도 하중 복귀·해제에는 정착한 목표 도달이 필요하다.
        _require(rec['targetReached'] and rec['reason'] == 'target_reached', 'shoulder_not_settled')
        if cid.startswith(V2_M4_IDS):
            speed = result['m4PreflightEvidence']['fullStatusReceipt']['json']['shoulderAngle']['motorDefaultSpeed']
            _require(type(speed) is int and speed == m4_bound_speed(cid) and 1000 <= req['durationMs'] <= 1500,
                     'sequence_shoulder_limits')
            check_v2_shoulder(rec, writes)
    transition_output(result, label, req, cursor, None)
    start, end = a['startHostBounds'], a['outputOffHostBounds']
    pose = result['startPoseChecks'][-1]
    _require(finite(result['offConfirmedAt']) and result['offConfirmedAt'] == rows[-1]['candidateVerifiedOffAt']
             and finite(pose['offConfirmedAt']) and result['offConfirmedAt'] <= pose['offConfirmedAt'] <= start['earliest']
             and catalog.eligible_at(pose['shoulderDeg']) == rows[-1]['eligibleActions']
             and catalog.request(label, pose['shoulderDeg'], boot, cid) == req, 'unverified_dispatch_pose')
    _require(clock and clock == start['clockId'] == end['clockId']
             and all(finite(b[k]) for b in (start, end) for k in ('earliest', 'latest'))
             and rows[-1]['decidedAt'] < start['earliest'] <= start['latest'] <= end['latest']
             and start['earliest'] <= end['earliest'] <= end['latest']
             and end['latest']-start['earliest']+.001 >= rec['elapsedMs']/1000,
             'unverified_command_time')
    _check_feedback(result, rows[-1], stopped)
    used.add(cid)
    return last, end['latest'], rec['ordinal']


def replay_postclose(profiles, start, history, *, approach_id=None, correction_id=None, sources=None):
    """재생 전용. 모델이 제안한 다음 행동을 허용하거나 보류한다. 실제 전송은 없다.

    start는 bootId, clockId, bankSha256, cursor, off, pairs(닫기 전 탁상 기준)를 포함한다.
    history의 각 원소는 result(기존 양안 실행기), off, pairs, endOff를 가진다.
    두 OFF 조회는 관측 전후의 {at, state}이다. 각 영상에 previousCommandId와
    policyAction 및 실제 action을 기록한다. 결측 시 재사용 없이 보류한다.
    approach_id와 선택적 correction_id는 모의 실행기가 검증한 선행 명령이다.
    sources를 제공하면 영상과 최근접 투표를 재계산한다. complete는 영상 재생의 완료만 뜻한다.
    이 함수는 선행 접근도 하중 지지도 인증하지 않는다.
    """
    out = dict(stage='close', action='hold', complete=False, controlEligible=False, checks=[],
               stationaryVotesVerified=False, physicalSuccess=None,
               visualReturnObserved=False, loadTransferVerified=False, releaseAllowed=False,
               loadReturn=None, visualReleaseObserved=False)
    try:
        from learning.postclose_sources import verify_sources
        _require(isinstance(history, list) and len(history) <= len(STAGES), 'invalid_history')
        out['stationaryVotesVerified'] = verify_sources(start, history, sources)
        catalog = Catalog(profiles)
        boot, cursor, clock = start['bootId'], start['cursor'], start['clockId']
        _require(type(cursor) is int and 0 <= cursor < 2**32 and re.fullmatch('[0-9a-f]{32}', boot)
                 and isinstance(clock, str) and clock, 'invalid_start_epoch')
        bank = start['bankSha256']
        _require(re.fullmatch('[0-9a-f]{64}', bank), 'invalid_stage_bank')
        first_angle = angle = _off(start['off'], boot, cursor, 0)
        current_state = start['off']['state']
        boundary, rows = start['off']['at'], start['pairs']
        table = rows[-1]
        _open_scene(rows, table, boundary, closing=True)
        _require(approach_id is None or (cursor and isinstance(approach_id, str) and approach_id),
                 'invalid_approach_id')
        _require(correction_id is None or (approach_id and isinstance(correction_id, str)
                 and correction_id and correction_id != approach_id), 'invalid_correction_id')
        _stationary_context(rows, 'close', boundary, correction_id or approach_id, bank)
        held = lifted = before_open = None
        used = {cid for cid in (approach_id, correction_id) if cid}
        ordinal = len(used) or None
        timing = VisualControl(None, AGE, AGE, dispatch_reserve=DISPATCH_RESERVE)
        ready_at = table['decidedAt']
        for i, (stage, label) in enumerate(zip(STAGES, LABELS)):
            out['stage'] = stage
            if i <= 1:
                blockers = route_blockers(profiles, current_state)
                if blockers:
                    return dict(out, reason='return_path_unavailable', blockers=blockers)
            eligible = catalog.eligible_at(angle)
            _require(eligible == catalog.eligible_at(first_angle), 'pose_candidate_menu_changed')
            _require(label in eligible, 'action_unavailable_at_pose')
            command = profiles[label]['command']
            _check_motion(label, command, first_angle, angle)
            if stage != 'lower':
                _check_table_pose(profiles, start, first_angle, angle)
            if i == len(history):
                _votes(rows, label, boundary, ready_at, eligible)
                timing.require_dispatch_reserve(rows[-1], ready_at)
                if stage == 'release':
                    return dict(out, visualProposal=label, reason=out['loadReturn']['reason'])
                return dict(out, action=label, reason='model_proposal_supported' if out['stationaryVotesVerified']
                            else 'recorded_proposal_only')
            step = history[i]
            result = step['result']
            dispatch = result['action']['startHostBounds']['earliest']
            _require(finite(dispatch) and ready_at <= dispatch, 'dispatch_before_observation')
            _votes(rows, label, boundary, dispatch, eligible)
            timing.require_dispatch_reserve(rows[-1], dispatch)
            cursor, end, ordinal = _receipt(result, catalog, i, angle, boot, cursor, rows,
                                           used, clock, ordinal, step['pairs'][0])
            submitted = result['startPoseChecks'][-1]['shoulderDeg']
            _check_motion(label, command, submitted)
            if stage != 'lower':
                _check_table_pose(profiles, start, submitted)
            _require(abs(angle - submitted) <= .5, 'pose_changed_since_observation')
            first_angle = _off(step['off'], boot, cursor, end)
            boundary = step['off']['at']
            _sequence(rows[-1], step['pairs'][0])
            rows = step['pairs']
            _stationary_context(rows, (STAGES+('done',))[i+1], boundary, result['commandId'], bank)
            angle = _off(step['endOff'], boot, cursor, rows[-1]['decidedAt'])
            current_state = step['endOff']['state']
            if stage == 'lower':
                out['loadReturn'] = assess_load_return(
                    table, rows, after=end, decision_at=step['endOff']['at'],
                    table_deg=SequencePort._shoulder_angle(start['off']['state']),
                    stopped_degrees=(first_angle, angle))
            if label.startswith('shoulder/'):
                target = profiles[label]['command']['targetDegrees']
                _require(max(abs(v-target) for v in (first_angle, angle)) <= .5,
                         'post_stop_target_unverified')
            if stage in ('lower', 'release'):
                _check_table_pose(profiles, start, first_angle, angle)
            _require(round(abs(first_angle-angle), 10) <= MAX_STOP_DRIFT_DEG, 'post_stop_drift')
            ready_at = step['endOff']['at']
            _require(usable(rows[-1], boundary, ready_at, AGE, AGE), 'expired_at_final_off')
            check = assess_transition(stage, held if stage == 'lift' else table, rows,
                                      after=boundary, before_open=before_open, hold_references=(held, lifted))
            out['checks'].append(check)
            _require(check['accepted'], check.get('reason'))
            if stage == 'close':
                held = rows[-1]
            elif stage == 'lift':
                lifted = rows[-1]
            elif stage == 'lower':
                before_open = rows[-1]
                out['visualReturnObserved'] = True
            elif stage == 'release':
                out['visualReleaseObserved'] = True
        return dict(out, stage='done', complete=True, reason='visual_cycle_replayed')
    except (KeyError, TypeError, ValueError, IndexError, AttributeError, OverflowError, DeviceReadError,
            OSError, cv2.error) as exc:
        return dict(out, reason=str(exc))
