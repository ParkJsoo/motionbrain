"""탁상 지지 상태의 단일 동작과 재정렬. 파지력과 하중 지지는 판정하지 않는다."""
import numpy as np

from learning.action_execution import SEQUENCE_V2, V2_CLOSE_IDS, V2_CLOSE_PREFIX, V2_PREFIX, finite
from learning.autonomous_output import LiveApproachCatalog, output_check
from learning.dual_view_policy import Catalog, PoseRejected, usable
from learning.near_gripper_tip_observer import MOUNT_SCHEMA, NearGripperTipObserver, needs_extended_tip_window
from learning.pre_lift import MAX_STOP_DRIFT_DEG, stability
from learning.open_side_approach import LEGACY_SIDE_VIEW, observe_side_tip, observe_table_side
from learning.pink_prism_height import pink_prism_box
from learning.relative_response_policy import closed_by_controller, normalized
from learning.sequence_approach import (JITTER, SequenceApproachPolicy, _depth_verified, _jaw, _same_scene,
                                        alignment_stable)
from learning.stationary_pick_policy import (_marked_jaw_projection, _near_evidence, stationary_pick_evidence,
                                             UNRESOLVED_PX)

CLOSE, OPEN = 'gripper/close', 'gripper/open'
REGRIP = 'release_align_close'
MAX_CENTER_OFFSET_PX = 4.25
MAX_CONTOUR_IMBALANCE_PX = 10


def grip_profile(label):
    if label not in (CLOSE, OPEN):
        raise ValueError('invalid_table_operation')
    return dict(command=dict(kind='pulse', motor=1, pwm=-153 if label == CLOSE else 153,
                             durationMs=1500, targetDegrees=0, percent=0))


def grip_contract(plan):
    c = plan['tableGrip']
    label = c['action']
    if 'cancelledClose' in c:
        from learning.partial_release import check_contract
        check_contract(plan)
    if label == REGRIP:
        from learning.table_regrip import regrip_contract
        return regrip_contract(plan)
    if ('depthRoute' in c or plan.get('controllerProfile') != SEQUENCE_V2 or 'jointTiming' in plan
            or 'responsePolicy' not in plan or c.get('tableSupported') is not True
            or type(plan.get('maxActions')) is not int or plan['maxActions'] != 1
            or plan.get('profiles') != {label: grip_profile(label)}
            or c.get('release') != grip_profile(OPEN)
            or not finite(c.get('shoulderDeg')) or not 0 < c['shoulderDeg'] < 360
            or (label == OPEN and not str(c.get('closeId')).startswith(V2_CLOSE_IDS))
            or (label == CLOSE and 'closeId' in c)):
        raise ValueError('table_grip_contract_mismatch')
    return c


class TableGripCatalog(LiveApproachCatalog):
    table_grip = True
    regrip = False
    close_prefix = V2_CLOSE_PREFIX

    def __init__(self, plan):
        self.contract = grip_contract(plan)
        if 'cancelledClose' in self.contract and type(self) is TableGripCatalog:
            raise ValueError('partial_release_catalog_required')
        self.label = self.contract['action']
        super().__init__(plan['profiles'])
        self.timings = {}
        self.sequence_v2 = True

    def _command_at(self, label, angle):
        cmd = super()._command_at(label, angle)
        if 'depthRoute' not in self.contract and abs(self.contract['shoulderDeg']-angle) > .4:
            raise PoseRejected('table_shoulder_pose_changed')
        return cmd

    def command_id(self, label, nonce):
        if label == CLOSE:
            return self.close_prefix + nonce[8:]
        return super().command_id(label, nonce)

    def validate(self, request):
        if request.get('motor') == 4 and getattr(self, 'depth', None):
            return super().validate(request)
        r = Catalog.validate(self, request)
        if (not self.sequence_v2 or self.sequence_mode or not r['commandId'].startswith(V2_PREFIX)
                or (r['motor'] == 1 and r['pwm'] < 0) != r['commandId'].startswith(self.close_prefix)
                or output_check(r, None, False)['violations']):
            raise PoseRejected('invalid_table_grip_command')
        return r

    def check_parent(self, journal, boot, cursor):
        if self.label == OPEN:
            # check_entry가 검증한 기록 중 같은 부팅의 확정 미전송만 제외한다.
            parent = None
            for row in reversed(journal.records()):
                if (row['phase'] == 'not_sent' and row['result'].get('dispatchAttempted') is False
                        and row['request']['action']['bootId'] == boot):
                    continue
                if row['phase'] == 'known_terminal':
                    parent = row['result']
                break
            if (not closed_by_controller(parent) or parent.get('commandId') != self.contract['closeId']
                    or parent['action']['request']['bootId'] != boot
                    or parent['action']['record']['state'] != 'completed'
                    or parent['action']['outputSequenceBounds']['last'] != cursor):
                raise ValueError('table_close_parent_unverified')


def pink_bottom(image, box):
    """기둥 중앙에서 분홍색이 끝나는 행을 찾는다. 단일 HSV 마스크의 마지막 픽셀과 구분한다."""
    x, y, w, h = box
    bottom = y+h
    # 하단 부근에서만 찾는다. 양쪽 턱이나 바닥의 다른 경계까지 확장하지 않는다.
    if w < 20 or h < 12 or bottom+13 > image.height:
        return None
    strip = np.asarray(image.crop((x+3*w//10, bottom-6, x+7*w//10, bottom+13)).convert('RGB'),
                       dtype=np.int16)
    pink = strip[:, :, 0]-strip[:, :, 1]
    drop = pink[:-1]-pink[1:]
    edge = np.argmax(drop, axis=0)
    col = np.arange(len(edge))
    # 위쪽의 분홍 영역과 아래쪽의 약한 색을 모두 확인한다.
    strong = ((edge >= 2) & (edge <= len(pink)-4) & (drop[edge, col] >= 16)
              & (pink[np.maximum(0, edge-2), col] >= 70)
              & (pink[np.minimum(len(pink)-1, edge+3), col] <= 50))
    center = int(np.median(edge))
    if np.count_nonzero(strong & (np.abs(edge-center) <= 1))*4 < len(edge)*3:
        return None
    return bottom-6+center+1


def _wrist_view(f):
    x, y, w, _ = f['nearBox']
    height = f['pinkBottom']-y
    return dict(f, nearBox=[x, y, w, height], objectHeight=height)


def stable(a, b, reason='table_close_trial'):
    if a and b and a.get('closedObserver') != b.get('closedObserver'):
        return False
    if a and b and ('rawNear' in a or 'rawNear' in b):
        if 'rawNear' not in a or 'rawNear' not in b:
            return False
        # 원본에서 불안정한 관측을 배율 변환으로 통과시키지 않는다.
        first, second = dict(a), dict(b)
        first.update(first.pop('rawNear'))
        second.update(second.pop('rawNear'))
        if not stable(first, second, reason):
            return False
    if reason == 'realign_with_wrist' and a and b and ('pinkBottom' in a or 'pinkBottom' in b):
        if 'pinkBottom' not in a or 'pinkBottom' not in b:
            return False
        a, b = _wrist_view(a), _wrist_view(b)
    if not alignment_stable(a, b):
        return False
    if (reason in ('regrip_release', 'table_release', 'partial_release', 'realign_with_wrist')
            and not stationary_object(a, b)):
        return False
    fields = [('contourDistances', 2)]
    if reason == 'table_close_trial':
        fields.append(('edgeOverlapDepth', 3))
    if reason in ('grasp_candidate', 'regrip_release', 'partial_release'):
        fields.append(('sideOverlapDepth', 3))
    return all(len(a.get(k) or []) == len(b.get(k) or []) == size
               and all(abs(x-y) <= JITTER for x, y in zip(a[k], b[k])) for k, size in fields)


def overlap(depths, height):
    return (isinstance(depths, (list, tuple)) and len(depths) == 3 and all(finite(d) for d in depths)
            and min(depths) >= .2*height
            and max(depths) < height-4 and max(depths)-min(depths) <= 4)


def _two_contours(f, minimum):
    distances = f.get('contourDistances')
    return (isinstance(distances, (list, tuple)) and len(distances) == 2
            and all(finite(d) and d >= minimum for d in distances))


def close_geometry_blockers(f):
    """닫기 전 직접 관측 조건. 가린 턱의 모의 투영은 실제 윤곽 깊이를 대체하지 않는다."""
    failures = []
    if f.get('bothVisible') is not True:
        failures.append('jaw_visibility')
    if not _two_contours(f, 12):
        failures.append('near_clearance')
    if not overlap(f.get('edgeOverlapDepth'), f['height']):
        failures.append('direct_edge_overlap')
    if not (f['width']/2-abs(f['sx']) > JITTER):
        failures.append('side_edge_clearance')
    return failures


def _table_geometry(anchor, f, *, withdrawal=None):
    # 4px 이내의 물체 위치, 세 밝기에서 일치한 말단, 탁상과의 영상상 여유.
    side = f['width']/2+4
    right = side if withdrawal is None else max(side, withdrawal['sx']+JITTER)
    return (_same_scene(anchor, f) and _depth_verified(f)
            and f['height'] >= 2*f['width'] and f['height'] > max(f['distalDepth'])+4
            and -side <= f['sx'] <= right
            and f['sy'] > 0 and 0 < f['gap'] <= anchor['gap']+5)


def table_scene(anchor, f):
    return (_table_geometry(anchor, f) and abs(f['nx']) <= 8
            and abs(f.get('rawNear', f)['nx']) <= 8)


def stationary_object(start, f):
    """열기 중 카메라에 고정된 좌표로 양쪽 영상의 물체 경계를 비교한다."""
    def edges(box):
        x, y, w, h = box
        return np.array([x, y, x+w, y+h])

    return bool(_same_scene(start, f) and all(
        len(start.get(k) or []) == len(f.get(k) or []) == 4
        and np.max(np.abs(edges(start[k])-edges(f[k]))) <= JITTER
        for k in ('nearBox', 'sideBox')))


def opening_scene(anchor, start, f, *, withdrawal=None):
    # 턱이 벌어지면 턱 중심도 조금 바뀐다. 물체와 양쪽 턱의 간격을 따로 확인한다.
    return (_table_geometry(anchor, f, withdrawal=withdrawal) and f['bothVisible'] and stationary_object(start, f)
            and f['sy'] <= start['sy']+JITTER
            and max(f['distalDepth']) <= max(start['distalDepth'])+JITTER
            and (abs(f['nx']) <= 8 or (abs(f['nx']-start['nx']) <= JITTER and abs(f['nx']) <= 8+JITTER
                 and (abs(start['nx']) > 8 or f['gap']-start['gap'] > JITTER)))
            and all(f[k] >= start[k]-JITTER for k in ('leftMargin', 'rightMargin', 'gap'))
            and len(f['contourDistances']) == len(start['contourDistances']) == 2
            and all(b >= a-JITTER for a,b in zip(start['contourDistances'], f['contourDistances'])))


def _closed_side(rgb, view_id, anchor):
    # 닫힌 턱이 가린 부분은 원본의 위·아래 분홍 성분과 등록 높이로만 판독한다.
    if view_id != LEGACY_SIDE_VIEW:
        raise ValueError('unregistered_side_view')
    tip, mode = observe_side_tip(rgb, view_id=view_id)
    box = pink_prism_box(rgb, anchor[3])
    if mode != 'paired_markers' or box is None or box[3] < 2*box[2]:
        raise ValueError('closed_prism_unverified')
    x, y, w, _ = box
    return dict(box=list(box), sideOffsetPx=[tip[0]-x-w/2, tip[1]-y],
                trackingMode=mode, toolPoint=list(tip))


def _closing_progress(start, now):
    """새로 보인 낮은 끝점은 양쪽 턱이 실제로 함께 좁아진 장면에서만 쓴다."""
    if (start.get('sideTracking') != 'paired_markers' or close_geometry_blockers(start)
            or not centered(start) or not stationary_object(start, now)
            or not _depth_verified(now) or now.get('bothVisible') is not True
            or not _two_contours(now, 0) or not overlap(now.get('edgeOverlapDepth'), now['height'])):
        return False
    dx, dy = _jaw(now)-_jaw(start)
    left, right = np.subtract(start['contourDistances'], now['contourDistances'])
    gap = start['gap']-now['gap']
    # 등록한 두 구도에서만 적용하는 변화량 일치 검사. 관절각이나 접촉량으로 환산하지 않는다.
    travel = (dy-dx)/2
    return (min(-dx, dy, left, right, gap) > JITTER and abs(dx+dy) <= 2*JITTER
            and travel-JITTER <= gap <= 2*travel+JITTER
            and abs(left-right) <= 2*JITTER and abs(gap-left-right) <= 2*JITTER)


class TableGripPolicy(SequenceApproachPolicy):
    def predict(self, side, near, **kwargs):
        from learning.close_gate import table_vote
        return table_vote(self, super().predict(side, near, **kwargs), near)

    def _observe_vote(self, side, near, close_receipt, active_action):
        if (active_action is None and close_receipt is not None and closed_by_controller(close_receipt)
                and close_receipt['action']['record']['state'] == 'completed'
                and close_receipt['action']['request']['bootId'] == self.boot):
            return self.observe(side, near, postclose=True)
        try:
            return self.observe(side, near)
        except ValueError as exc:
            # 전송 전, 다른 축, 재정렬, 열기 및 보유 판정에는 확장 창을 사용하지 않는다.
            if (str(exc) != 'side_jaw_contour_missing_or_ambiguous' or type(self) is not TableGripPolicy
                    or close_receipt is not None or self.label != CLOSE or not active_action
                    or active_action.get('label') != CLOSE):
                raise
        start = active_action['startFeatures']
        rgb = np.asarray(side.convert('RGB'))
        observed = observe_table_side(rgb, view_id=self.view_id, anchor_box=self.anchor['sideBox'],
                                      closing=True)
        f = self._features_from_side(rgb, near, observed, closing=True)
        f.update(sideTracking=observed['trackingMode'], closingExtension=True)
        if not _closing_progress(start, f):
            raise ValueError('closing_progress_unverified')
        return f

    def observe(self, side, near, *, postclose=False):
        rgb = np.asarray(side.convert('RGB'))
        observed = (_closed_side(rgb, self.view_id, self.anchor['sideBox']) if postclose else
                    observe_table_side(rgb, view_id=self.view_id, anchor_box=self.anchor['sideBox']))
        tips = NearGripperTipObserver(policy_version=6) if postclose else None
        return dict(self._features_from_side(rgb, near, observed, tip_observer=tips),
                    sideTracking=observed['trackingMode'])

    def configure(self, plan):
        c = grip_contract(plan)
        if 'cancelledClose' in c and type(self) is TableGripPolicy:
            raise ValueError('partial_release_policy_required')
        self.label = c['action']
        self.anchor = c['openReference']
        self.progress = 0
        self.closing_peak = None
        self.closing_sync = None
        self.extended_tracking = False
        self.open_clearance = None
        self.braking = False
        self.labels = [self.label]
        self.boot = plan['controllerBootId']
        if (self.view_id != LEGACY_SIDE_VIEW or self.view_id != self.calibrated_view
                or not self._ready(self.anchor)
                or self.responses[CLOSE]['delta'][4] >= 0 or self.responses[OPEN]['delta'][4] <= 0
                or any(4 not in self.responses[k]['progressChannels'] for k in (OPEN, CLOSE))):
            raise ValueError('invalid_table_grip_reference')

    def grip_geometry(self, rgb, encoded, near, f, tip, near_image, *, closing=False):
        if near.get('schemaVersion') == MOUNT_SCHEMA:
            f['closedObserver'] = near['observationContractSha256']
            evidence = stationary_pick_evidence(rgb, encoded, f['sideBox'], near, view_id=self.view_id,
                                                extended_tips=needs_extended_tip_window(near))
            f['profileDistances'] = evidence.get('nearProfileDistancesPx')
            if evidence['sideJawComponentVerified'] is not True:
                raise ValueError('postclose_side_overlap_unverified')
        else:
            evidence = _marked_jaw_projection(rgb, f['sideBox'], self.view_id, sequence_tip=tip,
                                              closing=closing)
            if evidence:
                _near_evidence(evidence, encoded, near)
        if not evidence or not evidence.get('nearContourDistancesPx'):
            raise ValueError('unverified_jaw_contours')
        f.update(contourDistances=evidence['nearContourDistancesPx'], nearBox=near['object']['bbox'],
                 bothVisible=near['nearClosingVisibilityGate']['passed'],
                 edgeOverlapDepth=evidence.get('edgeOverlapDepthPx'),
                 sideOverlapDepth=evidence['sideOverlapDepthPx'])
        if 'sideProjectionProfile' in evidence:
            f['sideProjectionProfile'] = evidence['sideProjectionProfile']
        if ('pinkBottom' in getattr(self, 'recovery_reference', {}) and f['bothVisible']
                and near.get('objectFragments', {}).get('mode') == 'single_visible_component'):
            bottom = pink_bottom(near_image, f['nearBox'])
            if bottom is not None:
                f['pinkBottom'] = bottom

    def _ready(self, f):
        return (table_scene(self.anchor, f) and not close_geometry_blockers(f)
                and super().decide(f, eligible=[])['reason'] == 'preclose_ready')

    def _held(self, f):
        # 닫기 후 전용 관측에서는 분홍 성분과 각 턱의 거리도 보수적으로 대조한다.
        if 'closedObserver' in f:
            distances = f.get('profileDistances')
            if (not isinstance(distances, list) or len(distances) != 2
                    or not all(finite(d) and 0 <= d <= UNRESOLVED_PX for d in distances)):
                return False
        # 양쪽 실제 윤곽과 시연 중 보유 형상이 함께 일치해야 한다.
        return (f.get('bothVisible') is True and _two_contours(f, 0)
                and overlap(f.get('sideOverlapDepth'), f['height'])
                and max(f['contourDistances']) <= UNRESOLVED_PX
                and f['gap'] <= f['objectWidth']+20 and bool(self.held_matches(f, normalized(f))))

    def _post_close(self, f, receipt, prefix):
        if (not closed_by_controller(receipt) or receipt['action']['record']['state'] != 'completed'
                or receipt['action']['request']['bootId'] != self.boot
                or not receipt['commandId'].startswith(prefix)):
            return self.result('hold', 'grip_context_changed', f)
        if 'closedObserver' in f:
            ax, ay, aw, ah = self.anchor['sideBox']
            x, y, w, h = f['sideBox']
            if max(abs(x-ax), abs(x+w-ax-aw), abs(y-ay), abs(y+h-ay-ah)) > 4:
                return self.result('hold', 'table_or_alignment_lost', f)
        return self.result('hold', 'grasp_candidate' if self._held(f) else 'grasp_unverified',
                           f, forceVerified=False, retentionVerified=False)

    def decide(self, f, *, close_receipt=None, active_action=None, eligible=None, compare_goal_set=False):
        if compare_goal_set:
            return self.result('hold', 'table_or_alignment_lost', f)
        if active_action is not None and self.label == OPEN:
            if close_receipt is not None or active_action['label'] != OPEN:
                return self.result('hold', 'grip_context_changed', f)
            return self._moving(active_action['startFeatures'], f)
        if not table_scene(self.anchor, f):
            return self.result('hold', 'table_or_alignment_lost', f)
        if active_action is not None:
            if close_receipt is not None or active_action['label'] != self.label:
                return self.result('hold', 'grip_context_changed', f)
            return self._moving(active_action['startFeatures'], f)
        if close_receipt is not None:
            if self.label != CLOSE:
                return self.result('hold', 'grip_context_changed', f)
            return self._post_close(f, close_receipt, V2_CLOSE_PREFIX)
        if eligible is None or self.label not in eligible:
            return self.result('hold', 'table_action_unavailable', f)
        if self.label == CLOSE:
            if self._ready(f) and centered(f) and stable(self.anchor, f):
                return self.result(CLOSE, 'table_close_trial', f, forceVerified=False)
        elif self.anchor['gap']-f['gap'] >= 20 and f['bothVisible']:
            return self.result(OPEN, 'table_release', f)
        return self.result('hold', 'table_pose_unverified', f)

    def _moving(self, start, f, *, label=None, lead=JITTER):
        label = label or self.label
        closing = label == CLOSE
        sign = -1 if closing else 1
        if ('rawNear' in start) != ('rawNear' in f):
            return self.result('hold', 'grip_motion_unverified', f)
        progress = sign*(f.get('rawNear', f)['gap']-start.get('rawNear', start)['gap'])
        if (not _same_scene(start, f) or progress < self.progress-JITTER
                or not closing and not opening_scene(self.anchor, start, f)
                or closing and (f.get('bothVisible') is not True or not _two_contours(f, 0)
                                or not overlap(f.get('edgeOverlapDepth'), f['height'])
                                or f['sy'] < start['sy']-4
                                or f['gap'] < min(r['gap'] for r in self.held)-5)):
            return self.result('hold', 'grip_motion_unverified', f)
        if closing and type(self) is TableGripPolicy:
            # 확장 창 진입 후 기존 창으로 바뀌면 표식·양안 검증이 끊긴다.
            if self.extended_tracking and f.get('closingExtension') is not True:
                return self.result('hold', 'grip_motion_unverified', f)
            x, y = _jaw(f)
            progress_axes = np.array([-x, y, *np.negative(f['contourDistances'])])
            if self.closing_peak is None:
                self.closing_peak = progress_axes
            self.extended_tracking |= f.get('closingExtension') is True
            if self.extended_tracking and (progress_axes < self.closing_peak-JITTER).any():
                return self.result('hold', 'grip_motion_unverified', f)
            # 각 축의 작은 변화도 마지막 공동 진행 지점부터 누적해서 비교한다.
            if self.closing_sync is None:
                x0, y0 = _jaw(start)
                self.closing_sync = np.array([-x0, y0, *np.negative(start['contourDistances'])])
            delta = progress_axes-self.closing_sync
            if delta.min() > JITTER:
                self.closing_sync = progress_axes
            elif self.extended_tracking and delta.max() > 2*JITTER:
                return self.result('hold', 'grip_motion_unverified', f)
            self.closing_peak = np.maximum(self.closing_peak, progress_axes)
        if not closing:
            # 한쪽이 물체를 다시 향하는 동안 반대쪽만 움직여도 전체 폭은 늘 수 있다.
            distances = [*f['contourDistances'], f['leftMargin'], f['rightMargin'],
                         -f['sy'], -max(f['distalDepth'])]
            peak = self.open_clearance or distances
            if any(v < best-JITTER for v, best in zip(distances, peak)):
                return self.result('hold', 'grip_motion_unverified', f)
            self.open_clearance = [max(v, best) for v, best in zip(distances, peak)]
        # 중간 영상이 덮여도 제동 판단은 유지한다.
        self.progress = max(self.progress, progress)
        if closing:
            brake = (min(f['contourDistances']) <= UNRESOLVED_PX
                     or f['gap'] <= max(r['gap'] for r in self.held)+lead)
        else:
            brake = f['gap'] >= self.anchor['gap']-JITTER
        self.braking |= brake
        if self.braking:
            return self.result('hold', 'visual_brake', f, motionDecision='planned_stop')
        return self.result(label, 'visual_continue', f, motionDecision='continue')


def balanced_contours(f):
    left, right = f['contourDistances']
    return abs(left-right) <= MAX_CONTOUR_IMBALANCE_PX


def centered(f):
    # 성공 시연의 최대 중심 편차 4.25px와 양쪽 실제 윤곽 거리의 차이를 함께 본다.
    return abs(f['nx']) <= MAX_CENTER_OFFSET_PX and balanced_contours(f)


def after_grip(prior, pairs, catalog):
    """명령당 한 번만 진입하는 종단 판정. 후속 구동으로 이어지지 않는다."""
    start = prior['start']
    if 'cancelledClose' in catalog.contract and any(
            p['action'] != 'hold' or p['reason'] != 'partial_release_observed' for p in pairs):
        return 'release_unverified'
    if any(p.get('unsafeMotionCommandId') == prior['commandId'] for p in pairs):
        return 'unsafe_motion_before_off'
    if prior['label'] == OPEN and not stationary_object(pairs[0]['features'], pairs[1]['features']):
        return 'release_unverified'
    for pair in pairs:
        f = pair['features']
        anchor = (catalog.route.anchor if 'calibration' in catalog.contract.get('depthRoute', {})
                  else catalog.contract['openReference'])
        if not table_scene(anchor, f) or not _same_scene(start, f):
            return 'table_or_alignment_lost'
        if prior['label'] == CLOSE:
            if (pair.get('closeCommandId') != prior['commandId'] or pair['action'] != 'hold'
                    or pair['reason'] != 'grasp_candidate' or start['gap']-f['gap'] <= JITTER):
                return 'grasp_unverified'
        elif (pair.get('closeCommandId') or not opening_scene(catalog.contract['openReference'], start, f)
              or f['gap']-start['gap'] < 20
              or min(f['leftMargin'], f['rightMargin']) < 3 or min(f['contourDistances']) <= UNRESOLVED_PX):
            return 'release_unverified'
    if prior['label'] == CLOSE:
        return 'grasp_candidate'
    return 'table_released' if prior['releaseOutputVerified'] else 'table_released_close_locked'


def _table_object(f):
    x, y, w, h = f['sideBox']
    if (not all(finite(v) for v in (x, y, w, h)) or not 0 <= x < x+w <= 1920
            or not 0 <= y < y+h <= 1080 or h < 2*w):
        raise ValueError('invalid_table_object')
    return dict(center=[x+w/2, y+h/2], bottom=y+h, bbox=f['sideBox'], upright=True)


def pre_lift_check(step, prior, reason):
    """V2 닫기 종단. 같은 출력 순번에서 얻은 두 쌍만 심사하고 다음 명령은 만들지 않는다."""
    pairs = step.close_pairs or ()
    out = dict(state='hold', controlEligible=False, commandId=prior['commandId'],
               cursor=prior['last'], reason=reason or 'grasp_unverified',
               frames=[[p['frameId'], p['nearFrameId']] for p in pairs])
    if reason != 'grasp_candidate':
        return out
    if len(pairs) != 2 or any(p.get('preLiftDissent') is not False for p in pairs):
        return dict(out, reason='grip_not_continuous')
    first, last = pairs
    features = [p['features'] for p in pairs]
    if not stationary_object(*features):
        return dict(out, reason='unstable_grasp')
    control = step.control
    if (not all(finite(p.get('decidedAt')) and usable(p, step.boundary, p['decidedAt'],
                                                      control.age, control.skew) for p in pairs)
            or not first['decidedAt'] < last['decidedAt'] <= control.clock()
            or any(first[k]['sourceLatest'] >= last[k]['sourceEarliest'] for k in ('extClock', 'nearClock'))):
        return dict(out, reason='invalid_grasp_clock')
    try:
        raw = [f.get('rawNear', f) for f in features]
        metrics = stability(_table_object(prior['start']), [_table_object(f) for f in features],
                            [[f['nx'], f['ny'], f['gap']] for f in raw])
    except (ValueError, KeyError, TypeError):
        return dict(out, reason='unstable_grasp')
    angle, at = step.off_pose()
    latest = control.latest()
    now = control.clock()
    if (getattr(step.off_pose, 'cursor', prior['last']) != prior['last']
            or not finite(at) or not last['decidedAt'] <= at <= now
            or not all(usable(p, step.boundary, now, control.age, control.skew) for p in pairs)):
        return dict(out, reason='expired_or_changed_grasp_epoch')
    if (not finite(angle) or not finite(step.starting_angle)
            or round(abs(angle-step.starting_angle), 10) > MAX_STOP_DRIFT_DEG):
        return dict(out, reason='post_stop_drift')
    if (not latest or latest.get('fault') or latest.get('preLiftDissent') is not False
            or latest.get('closeCommandId') != prior['commandId']
            or latest.get('candidateVerifiedOffAt') != step.boundary):
        return dict(out, reason='grip_not_continuous')
    return dict(out, state='lift_candidate', offAt=[step.boundary, at],
                stoppedDegrees=[step.starting_angle, angle], **metrics)
