"""탁상 지지 상태의 단일 동작과 재정렬. 파지력과 하중 지지는 판정하지 않는다."""
import numpy as np

from learning.action_execution import SEQUENCE_V2, V2_CLOSE_IDS, V2_CLOSE_PREFIX, V2_PREFIX, finite
from learning.autonomous_output import LiveApproachCatalog, output_check
from learning.dual_view_policy import Catalog, PoseRejected
from learning.open_side_approach import LEGACY_SIDE_VIEW, observe_table_side
from learning.relative_response_policy import closed_by_controller, normalized
from learning.sequence_approach import (JITTER, SequenceApproachPolicy, _depth_verified, _same_scene,
                                        alignment_stable)
from learning.stationary_pick_policy import _marked_jaw_projection, _near_evidence, UNRESOLVED_PX

CLOSE, OPEN = 'gripper/close', 'gripper/open'
REGRIP = 'release_align_close'


def grip_profile(label):
    if label not in (CLOSE, OPEN):
        raise ValueError('invalid_table_operation')
    return dict(command=dict(kind='pulse', motor=1, pwm=-153 if label == CLOSE else 153,
                             durationMs=1500, targetDegrees=0, percent=0))


def grip_contract(plan):
    c = plan['tableGrip']
    label = c['action']
    if label == REGRIP:
        from learning.table_regrip import regrip_contract
        return regrip_contract(plan)
    if (plan.get('controllerProfile') != SEQUENCE_V2 or 'jointTiming' in plan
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
        self.label = self.contract['action']
        super().__init__(plan['profiles'])
        self.timings = {}
        self.sequence_v2 = True

    def _command_at(self, label, angle):
        cmd = super()._command_at(label, angle)
        if abs(self.contract['shoulderDeg']-angle) > .4:
            raise PoseRejected('table_shoulder_pose_changed')
        return cmd

    def command_id(self, label, nonce):
        if label == CLOSE:
            return self.close_prefix + nonce[8:]
        return super().command_id(label, nonce)

    def validate(self, request):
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


def stable(a, b, reason='table_close_trial'):
    if not alignment_stable(a, b):
        return False
    fields = [('contourDistances', 2)]
    if reason == 'table_close_trial':
        fields.append(('edgeOverlapDepth', 3))
    if reason in ('grasp_candidate', 'regrip_release'):
        fields.append(('sideOverlapDepth', 3))
    return all(len(a.get(k) or []) == len(b.get(k) or []) == size
               and all(abs(x-y) <= JITTER for x, y in zip(a[k], b[k])) for k, size in fields)


def overlap(depths, height):
    return (depths is not None and len(depths) == 3 and min(depths) >= .2*height
            and max(depths) < height-4 and max(depths)-min(depths) <= 4)


def table_scene(anchor, f):
    # 4px 이내의 물체 위치, 세 밝기에서 일치한 말단, 탁상과의 영상상 여유.
    return (_same_scene(anchor, f) and _depth_verified(f)
            and f['height'] >= 2*f['width'] and f['height'] > max(f['distalDepth'])+4
            and abs(f['sx']) <= f['width']/2+4 and abs(f['nx']) <= 8
            and f['sy'] > 0 and 0 < f['gap'] <= anchor['gap']+5)


class TableGripPolicy(SequenceApproachPolicy):
    def observe(self, side, near):
        rgb = np.asarray(side.convert('RGB'))
        observed = observe_table_side(rgb, view_id=self.view_id, anchor_box=self.anchor['sideBox'])
        return dict(self._features_from_side(rgb, near, observed), sideTracking=observed['trackingMode'])

    def configure(self, plan):
        c = grip_contract(plan)
        self.label = c['action']
        self.anchor = c['openReference']
        self.progress = 0
        self.braking = False
        self.labels = [self.label]
        self.boot = plan['controllerBootId']
        if (self.view_id != LEGACY_SIDE_VIEW or self.view_id != self.calibrated_view
                or not self._ready(self.anchor)
                or self.responses[CLOSE]['delta'][4] >= 0 or self.responses[OPEN]['delta'][4] <= 0
                or any(4 not in self.responses[k]['progressChannels'] for k in (OPEN, CLOSE))):
            raise ValueError('invalid_table_grip_reference')

    def grip_geometry(self, rgb, encoded, near, f, tip):
        evidence = _marked_jaw_projection(rgb, f['sideBox'], self.view_id, sequence_tip=tip)
        if not evidence or not _near_evidence(evidence, encoded, near).get('nearContourDistancesPx'):
            raise ValueError('unverified_jaw_contours')
        f.update(contourDistances=evidence['nearContourDistancesPx'],
                 bothVisible=near['nearClosingVisibilityGate']['passed'],
                 edgeOverlapDepth=evidence['edgeOverlapDepthPx'],
                 sideOverlapDepth=evidence['sideOverlapDepthPx'])

    def _ready(self, f):
        return (table_scene(self.anchor, f) and f['bothVisible'] is True
                and overlap(f['edgeOverlapDepth'], f['height'])
                and min(f['contourDistances']) >= 12 and f['width']/2-abs(f['sx']) > JITTER
                and super().decide(f, eligible=[])['reason'] == 'preclose_ready')

    def _held(self, f):
        # 양쪽 실제 윤곽과 시연 중 보유 형상이 함께 일치해야 한다.
        return (f['bothVisible'] and overlap(f['sideOverlapDepth'], f['height'])
                and max(f['contourDistances']) <= UNRESOLVED_PX
                and f['gap'] <= f['objectWidth']+20 and bool(self.held_matches(f, normalized(f))))

    def _post_close(self, f, receipt, prefix):
        if (not closed_by_controller(receipt) or receipt['action']['record']['state'] != 'completed'
                or receipt['action']['request']['bootId'] != self.boot
                or not receipt['commandId'].startswith(prefix)):
            return self.result('hold', 'grip_context_changed', f)
        return self.result('hold', 'grasp_candidate' if self._held(f) else 'grasp_unverified',
                           f, forceVerified=False, retentionVerified=False)

    def decide(self, f, *, close_receipt=None, active_action=None, eligible=None, compare_goal_set=False):
        if compare_goal_set or not table_scene(self.anchor, f):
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
        progress = sign*(f['gap']-start['gap'])
        if (not _same_scene(start, f) or progress < self.progress-JITTER
                or closing and (not f['bothVisible'] or not overlap(f['edgeOverlapDepth'], f['height'])
                                or f['sy'] < start['sy']-4
                                or f['gap'] < min(r['gap'] for r in self.held)-5)):
            return self.result('hold', 'grip_motion_unverified', f)
        # 한 세션에 한 번만 움직인다. 중간 영상이 덮여도 제동 판단은 유지한다.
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


def centered(f):
    # 성공 시연의 최대 중심 편차 4.25px와 양쪽 실제 윤곽 거리의 차이를 함께 본다.
    left, right = f['contourDistances']
    return abs(f['nx']) <= 4.25 and abs(left-right) <= 10


def after_grip(prior, pairs, catalog):
    """명령당 한 번만 진입하는 종단 판정. 후속 구동으로 이어지지 않는다."""
    start = prior['start']
    if any(p.get('unsafeMotionCommandId') == prior['commandId'] for p in pairs):
        return 'unsafe_motion_before_off'
    for pair in pairs:
        f = pair['features']
        if not table_scene(catalog.contract['openReference'], f) or not _same_scene(start, f):
            return 'table_or_alignment_lost'
        if prior['label'] == CLOSE:
            if (pair.get('closeCommandId') != prior['commandId'] or pair['action'] != 'hold'
                    or pair['reason'] != 'grasp_candidate' or start['gap']-f['gap'] <= JITTER):
                return 'grasp_unverified'
        elif (pair.get('closeCommandId') or not f['bothVisible'] or f['gap']-start['gap'] < 20
              or min(f['leftMargin'], f['rightMargin']) < 3 or min(f['contourDistances']) <= UNRESOLVED_PX):
            return 'release_unverified'
    if prior['label'] == CLOSE:
        return 'grasp_candidate'
    return 'table_released' if prior['releaseOutputVerified'] else 'table_released_close_locked'
