"""탁상 지지를 유지한 채 열고, 새 정지 관측마다 정렬 또는 닫기 한 번을 선택한다."""
import re

from learning.action_execution import SEQUENCE_V2, V2_CLOSE_IDS, V2_RAMP_PREFIX, V2_SERVO_PREFIX, finite, verified_release_output
from learning.action_journal import digest
from learning.artifacts import _decode_json
from learning.joint_timing import pulse_timing
from learning.m3_sequence_maintenance import _manual_history, verified_unsent
from learning.relative_response_policy import closed_by_controller
from learning.regrip_path import (DOWN, UP, adjustment_progress, check_outputs, checked_history,
                                  path_history, route_choice, route_error, route_scene)
from learning.sequence_approach import JITTER, _descent_room, _jaw, _same_scene, observed_progress, side_progress
from learning.table_grip import (CLOSE, OPEN, REGRIP, TableGripCatalog, TableGripPolicy, after_grip,
                                 _table_geometry, centered, grip_profile, opening_scene, overlap, stable,
                                 stationary_object, table_scene)

BUDGET = 6  # 열기 1회, 이격과 재진입 각 최대 2회, 닫기 1회


def regrip_profiles(*, released=False):
    profiles = {label: grip_profile(label) for label in ((CLOSE,) if released else (OPEN, CLOSE))}
    for label, motor in ((UP, 2), (DOWN, 3)):
        profiles[label] = dict(command=dict(kind='pulse', motor=motor, pwm=178, percent=0,
                                           durationMs=pulse_timing(label)['durationMs'], targetDegrees=0))
    return profiles


def regrip_contract(plan):
    c = plan['tableGrip']
    released = 'completedRelease' in c
    depth = 'depthRoute' in c
    budget = BUDGET-int(released)
    profiles = regrip_profiles(released=released)
    if depth:
        from learning.table_depth import depth_profile, check_route
        supplied = plan.get('profiles')
        shoulder = supplied.get('shoulder/down') if isinstance(supplied, dict) else None
        speed = shoulder.get('motorDefaultSpeed') if isinstance(shoulder, dict) else None
        if type(speed) is not int or speed not in V2_SERVO_PREFIX:
            raise ValueError('invalid_table_regrip_contract')
        check_route(c, plan['controllerBootId'], V2_SERVO_PREFIX[speed])
        budget = 7 if 'sideRecovery' in c['depthRoute'] else 9
        if 'settledOnset' in c['depthRoute']:
            budget = 2
        profiles['shoulder/down'] = depth_profile(speed=speed)
    if released:
        event = c['completedRelease']
        if (not isinstance(event, dict) or set(event) != {'commandId', 'start', 'settled'}
                or not re.fullmatch(r'seq-v2-[0-9a-f]{32}', event['commandId'])
                or not all(isinstance(event[k], dict) for k in ('start', 'settled'))):
            raise ValueError('invalid_completed_release')
    if 'interruptedRelease' in c:
        event = c['interruptedRelease']
        if (not isinstance(event, dict) or set(event) != {'bootId', 'commandId', 'lastFeatures'}
                or not re.fullmatch(r'[0-9a-f]{32}', event['bootId'])
                or event['bootId'] in (plan['controllerBootId'], c['priorBoot'])
                or not re.fullmatch(r'seq-v2-[0-9a-f]{32}', event['commandId'])
                or not isinstance(event['lastFeatures'], dict)):
            raise ValueError('invalid_interrupted_release')
    if (c['action'] != REGRIP or c.get('tableSupported') is not True or 'jointTiming' in plan
            or plan.get('controllerProfile') != SEQUENCE_V2 or 'responsePolicy' not in plan
            or plan.get('profiles') != profiles or c.get('release') != grip_profile(OPEN)
            or type(plan.get('maxActions')) is not int or plan['maxActions'] != budget
            or not finite(c.get('shoulderDeg')) or not 0 < c['shoulderDeg'] < 360
            or not str(c.get('closeId')).startswith(V2_CLOSE_IDS)
            or not re.fullmatch(r'seq-v2-[0-9a-f]{32}', c['closeId'])
            or not re.fullmatch(r'[0-9a-f]{32}', c.get('priorBoot', ''))
            or c['priorBoot'] == plan['controllerBootId']
            or not re.fullmatch(r'[0-9a-f]{64}', c.get('maintenanceSha256', ''))
            or not re.fullmatch(r'[0-9a-f]{64}', c.get('historySha256', ''))):
        raise ValueError('invalid_table_regrip_contract')
    if 'alignmentPath' in c:
        path_history(c, clear)
    return c


class RegripCatalog(TableGripCatalog):
    regrip = True
    close_prefix = V2_RAMP_PREFIX

    def __init__(self, plan, *, policy=None):
        regrip_contract(plan)
        super().__init__(plan)
        self.boot = plan['controllerBootId']
        self.depth = self.contract.get('depthRoute')
        self.resuming = bool(self.depth and 'settledDescent' in self.depth)
        if self.depth:
            from learning.table_depth import FLOOR, SHOULDER
            from learning.joint_timing import descent_timing
            self.servo_min = FLOOR
            # 근접 M3는 영상에 큰 변위가 보이기 전에 정지 검토한다.
            # 첫 미세 변화의 판단 시점(570ms)과 정지 응답 지연(약 100ms)을 반영한다.
            self.timings = {SHOULDER: descent_timing(), DOWN: dict(nearReviewMs=470)}
            if self.resuming:
                # 근접 재진입은 영상에 움직임이 늦게 나타나도 검토 기한을 연장하지 않는다.
                self.timings[SHOULDER].update(nearReviewMs=350, quietReviewMs=350)
                if 'settledOnset' in self.depth:
                    # 첫 검토는 유지하고 전송 지연과 정지 응답 여유를 먼저 뺀다.
                    self.timings[SHOULDER].update(quietReviewMs=430, stopReserveMs=120, tableOnset=True)
        self.released = self.contract.get('completedRelease')
        self.budget = plan['maxActions']
        self.path = self.contract.get('alignmentPath')
        if self.path is not None:
            self.reference = path_history(self.contract, clear)
            from learning.dual_view_capture import load_policy
            self.route = policy or load_policy(plan)
            self.history = checked_history(self.path, self.route.elbow_slope)

            if self.depth:
                self.descent_limits = self.route.descent_limits
                if self.resuming:
                    self.reference = self.depth['settledDescent']['after'][-1]
                    if 'sideRecovery' in self.depth:
                        self.reference = self.route.recovery_reference

    def check_parent(self, journal, boot, cursor):
        # check_entry가 검증한 정비 직전의 닫기·열기 취소와 정비 후 출력을 분리한다.
        c = self.contract
        event = c.get('interruptedRelease')
        count = 2 if event else 1
        recovery = (self.depth or {}).get('sideRecovery', [])
        with journal.lock:
            rows = journal.records()
            if digest(rows) != c['historySha256']:
                raise ValueError('unverified_regrip_history')
            if boot != self.boot:
                raise ValueError('unverified_regrip_boot')
            records = journal.connection.execute(
                'SELECT boot_id,sha256,proof_json FROM m3_sequence_maintenance ORDER BY rowid DESC LIMIT ?',
                (-1 if self.resuming else count+1+int(bool(self.depth)),)
            ).fetchall()
            if recovery and 'settledOnset' in self.depth:
                from learning.table_onset import verified_parent
                rows, cursor = verified_parent(self, rows, boot, cursor)
            if recovery and 'recoveryRestart' in self.depth:
                from learning.table_depth import recovery_restart
                boot, cursor, records = recovery_restart(
                    self.depth['recoveryRestart'], rows, records, boot, cursor, c['shoulderDeg'])
                if journal.connection.execute(
                        'SELECT 1 FROM withdrawn_v2_setup WHERE boot_id=?', (boot,)).fetchone():
                    raise ValueError('recovery_setup_withdrawn')
            # 전체 원장을 먼저 고정한다. 출력 경로를 역추적할 때만 미전송 꼬리를 제외한다.
            if recovery:
                end = len(rows)
                while end and rows[end-1]['phase'] == 'not_sent':
                    verified_unsent(rows[end-1], boot)
                    end -= 1
                rows = rows[:end]
            if any(cp['commandCount'] > len(rows)-count-int(bool(self.released))-len(self.path or [])-int(self.resuming)-len(recovery)
                   for cp in _manual_history(journal.connection)):
                raise ValueError('manual_output_after_close')
        if self.depth:
            from learning.table_depth import restart
            if recovery:
                rows, cursor = check_outputs(recovery, rows, regrip_profiles(released=True),
                                             boot, cursor, first_ordinal=1)
            boot, cursor = restart(self.depth, rows, records, boot, cursor)
            if self.resuming:
                from learning.table_depth import resume_descent
                rows, records = resume_descent(self, rows, records)
                records = records[:count+1]
            else:
                records = records[1:]
        if self.path:
            rows, cursor = check_outputs(self.path, rows, regrip_profiles(released=True), boot, cursor)
        if self.released:
            if not rows or rows[-1]['phase'] != 'known_terminal':
                raise ValueError('missing_release_output')
            result = rows[-1]['result']
            action = result['action']
            if (result['commandId'] != self.released['commandId'] or not verified_release_output(result)
                    or action['request']['bootId'] != boot or action['record']['ordinal'] != 1
                    or action['outputSequenceBounds']['first'] != 6
                    or action['outputSequenceBounds']['last'] != cursor):
                raise ValueError('unverified_release_output')
            rows = rows[:-1]
        if (not self.released and cursor != 5 or len(rows) < count
                or any(row['phase'] != 'known_terminal' for row in rows[-count:])
                or len(records) != count+1
                or records[0][:2] != (boot, c['maintenanceSha256']) or records[count][0] != c['priorBoot']):
            raise ValueError('unverified_regrip_history')
        proof = _decode_json(records[0][2].encode())
        parent = rows[-count]['result']
        if (digest(proof) != c['maintenanceSha256'] or proof['commandCount'] != len(rows)
                or proof['snapshotSha256'] != digest(rows) or proof['executionAuthorized'] is not False
                or not closed_by_controller(parent) or parent['commandId'] != c['closeId']
                or parent['action']['request']['bootId'] != c['priorBoot']
                or parent['action']['record']['state'] != 'completed'):
            raise ValueError('unverified_regrip_close')
        if event:
            result = rows[-1]['result']
            action = result['action']
            record = action['record']
            terminal = proof.get('cancelledHistory', {}).get(event['bootId'], {}).get('terminalRecord', {})
            if (records[1][0] != event['bootId'] or result['commandId'] != event['commandId']
                    or action['request'] != dict(c['release']['command'], bootId=event['bootId'],
                                                 commandId=event['commandId'])
                    or result.get('cancelConfirmed') is not True or record['state'] != 'cancelled'
                    or record['ordinal'] != 1 or not record['outputOff']
                    or terminal != dict(record, taskSuccess=None, visuallySettled=None)):
                raise ValueError('unverified_interrupted_release')

    def menu(self, previous, angle):
        if self.depth:
            from learning.table_depth import depth_menu
            return depth_menu(self, previous, angle)
        if not self.eligible_at(angle):
            return []
        if self.path is not None:
            if not previous:
                return [UP, DOWN] if not self.path else [UP, DOWN, CLOSE]
            if previous['label'] == CLOSE or sum(previous['adjustments'].values()) >= self.budget-1:
                return [CLOSE]
            if sum(previous['adjustments'].values()) == self.budget-2:
                return [DOWN, CLOSE]
            return [UP, DOWN, CLOSE]
        if not previous:
            return [UP] if self.released else [OPEN]
        label = previous['label']
        if label == CLOSE:
            return [CLOSE]
        if label == OPEN and not previous['releaseOutputVerified']:
            return [OPEN]  # 해제 관측만 하고 종료
        counts = previous['adjustments']
        return ([UP] if counts[UP] < 2 and not counts[DOWN] else []) + (
            [DOWN] if counts[DOWN] < 2 else []) + [CLOSE]

    def transition(self, prior, pairs, *, eligible=None):
        """선택과 전송 직전 모두 같은 OFF 이후 진전과 정지 장면을 다시 확인한다."""
        if self.depth:
            from learning.table_depth import transition
            return transition(self, prior, pairs, eligible)
        if self.path is not None and (not prior or prior['label'] != CLOSE):
            for p in pairs:
                f = p['features']
                if not (adjustment_scene(self.contract, f, p['action']) and clear(f)):
                    return 'open_jaws_unverified'
                if p['action'] != 'hold':
                    eligible = self.menu(prior, self.contract['shoulderDeg'])
                    history = prior['alignmentHistory'] if prior else self.history
                    vote = self.route.decide(f, eligible=eligible, alignment_history=history)
                    if (p['action'] not in eligible or p['action'] != vote['action']
                            or p['reason'] != vote['reason'] or p.get('activeCommandId')
                            or p.get('closeCommandId') or p.get('unsafeMotionCommandId')):
                        return 'alignment_choice_changed'
                if not prior:
                    if not stable(self.reference, f, 'realign_with_wrist'):
                        return 'alignment_pose_changed'
                else:
                    error = route_error(prior['alignmentHistory'], f, self.route.elbow_slope)
                    if error:
                        return error
            if not stationary_object(pairs[0]['features'], pairs[1]['features']):
                return 'alignment_pose_changed'
            if not prior and self.path:
                return None
        if not prior:
            if self.released:
                ref = self.released['settled']
                if (not stationary_object(pairs[0]['features'], pairs[1]['features'])
                        or not all(p['action'] == UP and p.get('reason') == 'realign_with_wrist'
                                   and not p.get('activeCommandId') and not p.get('closeCommandId')
                                   and not p.get('unsafeMotionCommandId')
                                   and released_scene(self.released, p['features'])
                                   and stationary_object(ref, p['features'])
                                   and stable(ref, p['features'], 'realign_with_wrist') for p in pairs)):
                    return 'released_pose_unverified'
                return None
            return None if all(p['action'] == OPEN for p in pairs) else 'release_start_unverified'
        label = prior['label']
        if label in (OPEN, CLOSE):
            outcome = after_grip(prior, pairs, self)
            if outcome != 'table_released':
                return outcome
        for p in pairs:
            if p.get('unsafeMotionCommandId') == prior['commandId']:
                return 'unsafe_motion_before_off'
            start, f = prior['start'], p['features']
            if (p.get('closeCommandId') or not _same_scene(start, f)
                    or not adjustment_scene(self.contract, f, p['action']) or not clear(f)):
                return 'open_jaws_unverified'
            if label == OPEN:
                continue
            if not adjustment_progress(start, f, label):
                return 'adjustment_progress_unverified'
        return None


def clear(f):
    return (f['bothVisible'] and 110 <= f['gap'] <= 145 and min(f['contourDistances']) >= 12
            and min(f['leftMargin'], f['rightMargin']) >= 12
            and max(f['distalDepth']) <= 97 and f['sy'] <= 82 and f['ny'] <= 44)


def released_scene(event, f):
    start, ref = event['start'], event['settled']
    return (clear(f) and abs(f['nx']) <= 8 and f['gap']-start['gap'] >= 20
            and opening_scene(ref, start, f, withdrawal=ref))


def adjustment_scene(contract, f, label):
    released = contract.get('completedRelease')
    if not released:
        return table_scene(contract['openReference'], f)
    # 열린 턱은 오른쪽에서 이격을 시작할 수 있다. 재진입과 닫기는 원래 측면 창에서만 한다.
    ref = released['settled']
    if 'alignmentPath' in contract and label in (UP, DOWN):
        return (route_scene(contract['openReference'], ref, f)
                and (label == UP or f['sx'] <= f['width']/2+4))
    return (_same_scene(contract['openReference'], f)
            and abs(f['gap']-ref['gap']) <= JITTER and abs(f['nx']) <= 8
            and _table_geometry(ref, f, withdrawal=ref if label == UP else None))


class RegripPolicy(TableGripPolicy):
    def predict(self, side, near, **kwargs):
        vote = super().predict(side, near, **kwargs)
        if ('settledOnset' in self.contract.get('depthRoute', {}) and not kwargs.get('active_action')
                and vote['action'] != 'hold'):
            # 전송 전 열린 턱만 고정 좌표와 대조한다. 구동 중에는 매번 새 윤곽으로 제동한다.
            import numpy as np
            import cv2
            from learning.table_calibration import verify_fixed_fingers
            try:
                vote['fingerMatch'] = verify_fixed_fingers(self.onset_anchors, np.asarray(near.convert('L')))
            except (ValueError, cv2.error) as exc:
                return self.result('hold', 'onset_finger_mismatch', vote['features'], detail=str(exc))
        return vote

    def observe(self, side, near, *, postclose=False):
        raw = super().observe(side, near, postclose=postclose)
        if 'calibration' not in self.contract.get('depthRoute', {}):
            return raw
        from learning.table_calibration import calibrated
        return calibrated(self, raw)

    def _ready(self, f):
        from learning.table_calibration import other_scale
        return (super()._ready(f) and
                ('rawNear' not in f or super()._ready(other_scale(self, f))))

    def _held(self, f):
        from learning.table_calibration import other_scale
        return (super()._held(f) and
                ('calibration' not in self.contract.get('depthRoute', {}) or
                 'rawNear' in f and super()._held(other_scale(self, f))))

    def configure(self, plan):
        super().configure(plan)
        c = regrip_contract(plan)
        self.labels = list(plan['profiles'])
        self.closed = c['closedReference']
        self.contract = c
        if 'alignmentPath' in c:
            d = self._direction(DOWN)
            if d is None or d[0] <= 0 or d[3] <= 0:
                raise ValueError('invalid_elbow_response')
            self.elbow_slope = float(d[0]/d[1])
            self.history = checked_history(c['alignmentPath'], self.elbow_slope)
        if 'depthRoute' in c:
            from learning.table_depth import configure
            configure(self, c['depthRoute'])
        self.partial = c.get('interruptedRelease', {}).get('lastFeatures')
        if self.partial is not None and not self._partial_scene(self.partial):
            raise ValueError('partial_release_reference_unverified')
        self.last_grip = None
        # 마지막 제동 영상과 정지 영상 사이에 더 닫힌 양은 제동 여유로만 쓴다.
        cue = c['brakeReference']
        self.lead = cue['gap']-self.closed['gap']
        if (not table_scene(self.anchor, self.closed) or not self.closed['bothVisible']
                or not overlap(self.closed['sideOverlapDepth'], self.closed['height'])
                or not table_scene(self.anchor, cue) or not JITTER < self.lead <= 25
                or not self.closed['gap'] < cue['gap'] < self.anchor['gap']-20
                or not 0 < min(cue['contourDistances']) <= 4
                or any(self._direction(k) is None or self._direction(k)[2] <= 0 for k in (UP, DOWN))):
            raise ValueError('unverified_grip_response')
        if 'completedRelease' in c:
            event = c['completedRelease']
            start, ref = event['start'], event['settled']
            if (not (self._partial_scene(start) if self.partial else stable(self.closed, start, 'grasp_candidate'))
                    or not _same_scene(self.anchor, ref) or not released_scene(event, ref)
                    or ref['sx'] > ref['width'] or not self._wrist_needed(ref)):
                raise ValueError('unverified_release_geometry')
            # 턱 간격 기준만 교체한다. 닫기의 측면 겹침과 깊이는 새 영상으로 다시 검사한다.
            self.anchor = dict(self.anchor, gap=ref['gap'])
            if 'calibration' in c.get('depthRoute', {}):
                from learning.table_calibration import register
                register(self, c['depthRoute']['calibration'])
                if 'settledOnset' in c['depthRoute']:
                    from learning.table_onset import configure as configure_onset
                    configure_onset(self, c['depthRoute']['settledOnset'])

    @staticmethod
    def _wrist_needed(f):
        return not centered(f) and f['nx'] < 0 and f['sx'] > 12 and f['sy'] > 20 and f['ny'] > 8

    def _partial_scene(self, f):
        # 마지막 구동 중 관측은 출발 자세가 아니다. 정지한 새 두 쌍에서 남은 여유를 확인한다.
        return (opening_scene(self.anchor, self.closed, f) and opening_scene(self.anchor, self.partial, f)
                and f['gap']-self.closed['gap'] >= 20 and self.anchor['gap']-f['gap'] >= 20
                and f['sy'] >= self.anchor['sy']-JITTER
                and min(f['contourDistances']) > 4 and overlap(f['sideOverlapDepth'], f['height']))

    def decide(self, f, *, close_receipt=None, active_action=None, eligible=None, compare_goal_set=False,
               alignment_history=None):
        if 'depthRoute' in self.contract and close_receipt is None and not compare_goal_set:
            from learning.table_depth import choose
            if not active_action or active_action['label'] != CLOSE:
                return choose(self, f, eligible, active_action, alignment_history)
        opening = active_action is not None and active_action['label'] == OPEN
        partial_start = (self.partial is not None and OPEN in self.labels and active_action is None
                         and eligible == [OPEN] and close_receipt is None)
        label = active_action['label'] if active_action else UP if eligible and UP in eligible else None
        if ('alignmentPath' in self.contract and not active_action and eligible
                and UP not in eligible and DOWN in eligible):
            label = DOWN
        adjusting = (close_receipt is None and label in (UP, DOWN))
        in_scene = adjustment_scene(self.contract, f, label) if adjusting else table_scene(self.anchor, f)
        if compare_goal_set or not (opening or partial_start or in_scene):
            return self.result('hold', 'table_or_alignment_lost', f)
        if partial_start:
            if self._partial_scene(f):
                return self.result(OPEN, 'partial_release', f)
            return self.result('hold', 'release_start_unverified', f)
        if active_action is not None:
            label, start = active_action['label'], active_action['startFeatures']
            if close_receipt is not None or label not in self.labels:
                return self.result('hold', 'grip_context_changed', f)
            if label in (UP, DOWN):
                return self._adjust(label, start, f)
            if label != self.last_grip:
                self.last_grip, self.progress, self.braking = label, 0, False
            return self._moving(start, f, label=label, lead=self.lead)
        if close_receipt is not None:
            return self._post_close(f, close_receipt, V2_RAMP_PREFIX)
        if eligible == [OPEN] and OPEN in self.labels:
            if (f['bothVisible'] and stable(self.closed, f, 'grasp_candidate')
                    and self.anchor['gap']-f['gap'] >= 20):
                return self.result(OPEN, 'regrip_release', f)
            return self.result('hold', 'release_start_unverified', f)
        if not eligible or not clear(f):
            return self.result('hold', 'open_jaws_unverified', f)
        if CLOSE in eligible and centered(f) and self._ready(f):
            return self.result(CLOSE, 'table_close_trial', f, forceVerified=False)
        if 'alignmentPath' in self.contract:
            return route_choice(self, f, eligible, self.history if alignment_history is None else alignment_history)
        # 근접 상태에서 M5 회전 금지. M2로 측면 여유를 만들고 M3로 다시 접근한다.
        # 시연 방향과 현재 오차가 일치할 때만 선택하고, 이격과 재진입은 섞지 않는다.
        if UP in eligible and self._wrist_needed(f):
            return self.result(UP, 'realign_with_wrist', f,
                               alignmentEdge=abs(self.center_band-abs(f['nx'])) <= JITTER)
        if (DOWN in eligible and min(f['distalDepth']) < 70 and f['sx'] <= 12
                and f['nx'] <= 0 and self._room(f)
                and f['sy'] <= 42 and f['ny'] <= 32):
            return self.result(DOWN, 'realign_with_elbow', f)
        return self.result('hold', 'grip_alignment_unverified', f)

    def _room(self, f):
        return abs(f['nx']) <= self.center_band and _descent_room(f, self.goals)

    def _adjust(self, label, a, f):
        up = label == UP
        sign = -1 if up else 1
        if (not _same_scene(a, f) or not clear(f) or not clear(a)
                or not up and (not self._room(a) or not self._room(f))
                or min(sign*(f['sy']-a['sy']), sign*(_jaw(f)[1]-_jaw(a)[1]),
                       sign*(f['ny']-a['ny']), f['nx']-a['nx']) < -JITTER
                or all(sign*(y-x) < -JITTER for x,y in zip(a['distalDepth'], f['distalDepth']))
                or up and max(f['sx']-a['sx'], _jaw(f)[0]-_jaw(a)[0]) > JITTER):
            return self.result('hold', 'adjustment_motion_unverified', f)
        if 'alignmentPath' in self.contract and (up and f['sx'] <= JITTER
                or not up and f['sx'] >= f['width']/2-JITTER):
            return self.result('hold', 'visual_brake', f, motionDecision='planned_stop')
        if (observed_progress(a, f, label) or up and side_progress(a, f)
                or not up and (f['sx']-a['sx'] > JITTER or max(f['distalDepth']) >= 70)
                or f['nx']-a['nx'] > JITTER):
            return self.result('hold', 'visual_brake', f, motionDecision='planned_stop')
        return self.result(label, 'visual_continue', f, motionDecision='continue')
