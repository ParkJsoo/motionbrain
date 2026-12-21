"""탁상 지지를 유지한 채 열고, 새 정지 관측마다 정렬 또는 닫기 한 번을 선택한다."""
import re

from learning.action_execution import SEQUENCE_V2, V2_CLOSE_IDS, V2_RAMP_PREFIX, finite
from learning.action_journal import digest
from learning.artifacts import _decode_json
from learning.joint_timing import pulse_timing
from learning.m3_sequence_maintenance import _manual_history
from learning.relative_response_policy import closed_by_controller
from learning.sequence_approach import (JITTER, _descent_room, _jaw, _same_scene, observed_progress,
                                        side_progress)
from learning.table_grip import (CLOSE, OPEN, REGRIP, TableGripCatalog, TableGripPolicy, after_grip,
                                 centered, grip_profile, opening_scene, overlap, stable, table_scene)

UP, DOWN = 'wrist/up', 'elbow/down'
BUDGET = 6  # 열기 1회, 이격과 재진입 각 최대 2회, 닫기 1회


def regrip_profiles():
    profiles = {label: grip_profile(label) for label in (OPEN, CLOSE)}
    for label, motor in ((UP, 2), (DOWN, 3)):
        profiles[label] = dict(command=dict(kind='pulse', motor=motor, pwm=178, percent=0,
                                           durationMs=pulse_timing(label)['durationMs'], targetDegrees=0))
    return profiles


def regrip_contract(plan):
    c = plan['tableGrip']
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
            or plan.get('profiles') != regrip_profiles() or c.get('release') != grip_profile(OPEN)
            or type(plan.get('maxActions')) is not int or plan['maxActions'] != BUDGET
            or not finite(c.get('shoulderDeg')) or not 0 < c['shoulderDeg'] < 360
            or not str(c.get('closeId')).startswith(V2_CLOSE_IDS)
            or not re.fullmatch(r'seq-v2-[0-9a-f]{32}', c['closeId'])
            or not re.fullmatch(r'[0-9a-f]{32}', c.get('priorBoot', ''))
            or c['priorBoot'] == plan['controllerBootId']
            or not re.fullmatch(r'[0-9a-f]{64}', c.get('maintenanceSha256', ''))
            or not re.fullmatch(r'[0-9a-f]{64}', c.get('historySha256', ''))):
        raise ValueError('invalid_table_regrip_contract')
    return c


class RegripCatalog(TableGripCatalog):
    regrip = True
    close_prefix = V2_RAMP_PREFIX

    def __init__(self, plan):
        regrip_contract(plan)
        super().__init__(plan)
        self.boot = plan['controllerBootId']

    def check_parent(self, journal, boot, cursor):
        # check_entry가 검증한 닫기와 선택적인 단일 열기 취소만 허용한다.
        c = self.contract
        event = c.get('interruptedRelease')
        count = 2 if event else 1
        with journal.lock:
            rows = journal.records()
            if any(cp['commandCount'] > len(rows)-count for cp in _manual_history(journal.connection)):
                raise ValueError('manual_output_after_close')
            records = journal.connection.execute(
                'SELECT boot_id,sha256,proof_json FROM m3_sequence_maintenance ORDER BY rowid DESC LIMIT ?',
                (count+1,)
            ).fetchall()
        if (cursor != 5 or boot != self.boot or len(rows) < count
                or any(row['phase'] != 'known_terminal' for row in rows[-count:])
                or digest(rows) != c['historySha256'] or len(records) != count+1
                or records[0][:2] != (boot, c['maintenanceSha256']) or records[count][0] != c['priorBoot']):
            raise ValueError('unverified_regrip_history')
        proof = _decode_json(records[0][2].encode())
        parent = rows[-count]['result']
        if (digest(proof) != c['maintenanceSha256'] or proof['commandCount'] != len(rows)
                or proof['snapshotSha256'] != c['historySha256'] or proof['executionAuthorized'] is not False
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
        if not self.eligible_at(angle):
            return []
        if not previous:
            return [OPEN]
        label = previous['label']
        if label == CLOSE:
            return [CLOSE]
        if label == OPEN and not previous['releaseOutputVerified']:
            return [OPEN]  # 해제 관측만 하고 종료
        counts = previous['adjustments']
        return ([UP] if counts[UP] < 2 and not counts[DOWN] else []) + (
            [DOWN] if counts[DOWN] < 2 else []) + [CLOSE]

    def transition(self, prior, pairs):
        """선택과 전송 직전 모두 같은 OFF 이후 진전과 정지 장면을 다시 확인한다."""
        if not prior:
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
                    or not table_scene(self.contract['openReference'], f) or not clear(f)):
                return 'open_jaws_unverified'
            if label == OPEN:
                continue
            sign = 1 if label == DOWN else -1
            if (not observed_progress(start, f, label) or sign*(f['ny']-start['ny']) <= JITTER
                    or min(sign*(b-a) for a,b in zip(start['distalDepth'], f['distalDepth'])) <= JITTER
                    or abs(f['nx']) > abs(start['nx'])+JITTER
                    or label == UP and not side_progress(start, f)):
                return 'adjustment_progress_unverified'
        return None


def clear(f):
    return (f['bothVisible'] and 110 <= f['gap'] <= 145 and min(f['contourDistances']) >= 12
            and min(f['leftMargin'], f['rightMargin']) >= 12
            and max(f['distalDepth']) <= 97 and f['sy'] <= 82 and f['ny'] <= 44)


class RegripPolicy(TableGripPolicy):
    def configure(self, plan):
        super().configure(plan)
        c = regrip_contract(plan)
        self.labels = list(plan['profiles'])
        self.closed = c['closedReference']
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

    def _partial_scene(self, f):
        # 마지막 구동 중 관측은 출발 자세가 아니다. 정지한 새 두 쌍에서 남은 여유를 확인한다.
        return (opening_scene(self.anchor, self.closed, f) and opening_scene(self.anchor, self.partial, f)
                and f['gap']-self.closed['gap'] >= 20 and self.anchor['gap']-f['gap'] >= 20
                and f['sy'] >= self.anchor['sy']-JITTER
                and min(f['contourDistances']) > 4 and overlap(f['sideOverlapDepth'], f['height']))

    def decide(self, f, *, close_receipt=None, active_action=None, eligible=None, compare_goal_set=False):
        opening = active_action is not None and active_action['label'] == OPEN
        partial_start = self.partial is not None and active_action is None and eligible == [OPEN] and close_receipt is None
        if compare_goal_set or not (opening or partial_start or table_scene(self.anchor, f)):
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
        if eligible == [OPEN]:
            if (f['bothVisible'] and stable(self.closed, f, 'grasp_candidate')
                    and self.anchor['gap']-f['gap'] >= 20):
                return self.result(OPEN, 'regrip_release', f)
            return self.result('hold', 'release_start_unverified', f)
        if not eligible or not clear(f):
            return self.result('hold', 'open_jaws_unverified', f)
        if CLOSE in eligible and centered(f) and self._ready(f):
            return self.result(CLOSE, 'table_close_trial', f, forceVerified=False)
        # 근접 상태에서 M5 회전 금지. M2로 측면 여유를 만들고 M3로 다시 접근한다.
        # 시연 방향과 현재 오차가 일치할 때만 선택하고, 이격과 재진입은 섞지 않는다.
        if (UP in eligible and not centered(f) and f['nx'] < 0
                and f['sx'] > 12 and f['sy'] > 20 and f['ny'] > 8):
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
        if (observed_progress(a, f, label) or up and side_progress(a, f)
                or not up and (f['sx']-a['sx'] > JITTER or max(f['distalDepth']) >= 70)
                or f['nx']-a['nx'] > JITTER):
            return self.result('hold', 'visual_brake', f, motionDecision='planned_stop')
        return self.result(label, 'visual_continue', f, motionDecision='continue')
