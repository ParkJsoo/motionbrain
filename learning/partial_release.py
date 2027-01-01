"""취소된 단발 닫기 이후, 분리 정비가 끝난 새 부팅에서만 한 번 열기."""
import numpy as np

from learning.action_execution import V2_CLOSE_PREFIX
from learning.action_journal import digest
from learning.artifacts import _decode_json
from learning.cancelled_grip import _cancelled, _observations
from learning.instruction_guard import PARTIAL_RELEASE
from learning.live_observation import shoulder_sample
from learning.m3_maintenance import _hex, _require
from learning.m3_sequence_maintenance import SCHEMA, _manual_history, check_entry
from learning.open_side_approach import observe_table_side
from learning.sequence_approach import JITTER, _jaw
from learning.stationary_pick_policy import UNRESOLVED_PX
from learning.table_grip import (OPEN, TableGripCatalog, TableGripPolicy, _closing_progress,
                                 _two_contours, opening_scene, overlap, stable, stationary_object, table_scene)


def check_contract(plan):
    _require(plan.get('taskInstruction') == PARTIAL_RELEASE, 'partial_release_instruction_required')
    c = plan['tableGrip']
    event = c['cancelledClose']
    _require(c['action'] == OPEN and set(c) == {'action', 'closeId', 'tableSupported', 'openReference',
                                              'shoulderDeg', 'release', 'cancelledClose'}
             and isinstance(event, dict) and set(event) == {'priorBoot', 'maintenanceSha256', 'historySha256',
                                                           'receipt', 'admission', 'settled', 'snapshots'}
             and _hex(plan['controllerBootId'], 32) and _hex(event['priorBoot'], 32)
             and plan['controllerBootId'] != event['priorBoot'] and _hex(plan['gripperBootId'], 32)
             and all(_hex(event[k], 64) for k in ('maintenanceSha256', 'historySha256'))
             and all(isinstance(event[k], list) and len(event[k]) == 2
                     for k in ('admission', 'settled', 'snapshots'))
             and c['closeId'].startswith(V2_CLOSE_PREFIX) and _hex(c['closeId'][len(V2_CLOSE_PREFIX):], 24)
             and event['receipt']['commandId'] == c['closeId'], 'invalid_cancelled_close_plan')
    _require(all(s['cameraBoot'] == plan['gripperBootId']
                 and abs(shoulder_sample(s['status'])-c['shoulderDeg']) <= .1 for s in event['snapshots']),
             'partial_release_pose_changed')
    anchor = c['openReference']
    _require(digest(anchor) == digest(event['admission'][-1]['features'])
             and all(_partial(anchor, t['features']) for t in event['settled']), 'invalid_partial_reference')


def _visible(anchor, f):
    return (f.get('sideTracking') == 'paired_markers' and f.get('bothVisible') is True
            and _two_contours(f, 0) and min(f['contourDistances']) > UNRESOLVED_PX
            and min(f['leftMargin'], f['rightMargin']) > UNRESOLVED_PX
            and overlap(f.get('edgeOverlapDepth'), f['height']) and table_scene(anchor, f)
            and stationary_object(anchor, f))


def _partial(anchor, f):
    return (_visible(anchor, f) and overlap(f.get('sideOverlapDepth'), f['height'])
            and f.get('closingExtension') is True and _closing_progress(anchor, f)
            and anchor['gap']-f['gap'] >= 20)


class PartialReleaseCatalog(TableGripCatalog):
    """기존 정상 닫기·열기와 분리한다. 정비 근거와 실제 마지막 취소가 일치해야 한다."""
    def __init__(self, plan):
        super().__init__(plan)
        self.boot = plan['controllerBootId']
        self.checked = False
        self.consumed = False

    def check_parent(self, journal, boot, cursor):
        self.checked = False
        event = self.contract['cancelledClose']
        prior = event['priorBoot']
        _require(boot == self.boot and cursor == 5, 'partial_release_empty_boot_required')
        check_entry(journal, boot, cursor)
        with journal.lock:
            rows = journal.records()
            records = journal.connection.execute(
                'SELECT boot_id,sha256,proof_json FROM m3_sequence_maintenance ORDER BY rowid DESC LIMIT 2'
            ).fetchall()
            _require(len(records) == 2 and records[0][:2] == (boot, event['maintenanceSha256'])
                     and records[1][0] == prior and digest(rows) == event['historySha256']
                     and not any(p['commandCount'] >= len(rows) for p in _manual_history(journal.connection)),
                     'partial_release_history_changed')
        proof = _decode_json(records[0][2].encode())
        _require(digest(proof) == event['maintenanceSha256'] and proof['schemaVersion'] == SCHEMA
                 and proof['motorDisconnected'] is True and proof['executionAuthorized'] is False
                 and proof['commandCount'] == len(rows) and proof['snapshotSha256'] == digest(rows),
                 'partial_release_maintenance_required')
        req, result = _cancelled(rows, event['receipt'])
        before = proof.get('cancelledHistory', {}).get(prior, {})
        _require(req['bootId'] == prior and req['commandId'] == self.contract['closeId']
                 and before.get('terminalRecord') == dict(result['action']['record'],
                                                          taskSuccess=None, visuallySettled=None),
                 'partial_release_cancel_mismatch')
        _observations(req, result, before, event['receipt'], event['admission'], event['settled'],
                      event['snapshots'], {})
        self.checked = True

    def validate(self, request):
        r = super().validate(request)
        _require(self.checked and r['bootId'] == self.boot, 'partial_release_parent_required')
        return r

    def check_reservation(self, row):
        _require(self.checked and not self.consumed and row.get('sequenceCursor') == 5
                 and row.get('sequenceOrdinal') == 1,
                 'partial_release_output_changed')
        self.consumed = True


class PartialReleasePolicy(TableGripPolicy):
    def configure(self, plan):
        super().configure(plan)
        self.stopped = [t['features'] for t in plan['tableGrip']['cancelledClose']['settled']]
        self.start = None
        self.sync = np.zeros(5)
        self.peak = np.zeros(9)
        self.returned = False

    def _observe_vote(self, side, near, close_receipt, active_action):
        if close_receipt is not None or active_action is not None and active_action['label'] != OPEN:
            raise ValueError('partial_release_context_changed')
        try:
            return self.observe(side, near)
        except ValueError as exc:
            if str(exc) != 'side_jaw_contour_missing_or_ambiguous':
                raise
        rgb = np.asarray(side.convert('RGB'))
        observed = observe_table_side(rgb, view_id=self.view_id, anchor_box=self.anchor['sideBox'], closing=True)
        f = self._features_from_side(rgb, near, observed, closing=True)
        return dict(f, sideTracking=observed['trackingMode'], closingExtension=True)

    def _matches(self, f):
        return _partial(self.anchor, f) and all(stable(old, f, 'partial_release') for old in self.stopped)

    def decide(self, f, *, close_receipt=None, active_action=None, eligible=None, compare_goal_set=False):
        reject = self.result('hold', 'partial_release_unverified', f)
        if (compare_goal_set or close_receipt is not None or not _visible(self.anchor, f)):
            return reject
        if active_action is None:
            if self.start is None:
                if eligible == [OPEN] and self._matches(f):
                    return self.result(OPEN, 'partial_release', f)
                return reject
            if f.get('closingExtension') or not self._progress(f):
                return reject
            if f['gap']-self.start['gap'] >= 20 and self.peak[:4].min() > JITTER:
                return self.result('hold', 'partial_release_observed', f)
            return reject
        start = active_action['startFeatures']
        if active_action['label'] != OPEN or not self._matches(start):
            return reject
        if self.start is None:
            self.start = start
        if (start != self.start or self.returned and f.get('closingExtension')
                or not self._progress(f)):
            return reject
        if not f.get('closingExtension'):
            self.returned = True
        # 과거 열기의 제동 판정 뒤에도 약 6px 더 벌어졌다. 추가 진행의 상한은 아니다.
        if self.anchor['gap']-f['gap'] <= 6:
            self.braking = True
        return self._moving(start, f)

    def _progress(self, f):
        # 마지막 공동 진행 이후 한쪽 영상만 계속 움직이거나 OFF 뒤 역행하면 보류한다.
        start = self.start
        if not opening_scene(self.anchor, start, f):
            return False
        dx, dy = _jaw(f)-_jaw(start)
        left, right = np.subtract(f['contourDistances'], start['contourDistances'])
        gap = f['gap']-start['gap']
        delta = np.array([dx, -dy, left, right, gap,
                          f['leftMargin']-start['leftMargin'], f['rightMargin']-start['rightMargin'],
                          max(start['distalDepth'])-max(f['distalDepth']), start['sy']-f['sy']])
        change = delta[:5]-self.sync
        # 근접 영상은 두 턱의 합인 폭으로 진행을 판단하고 각 윤곽 방향도 확인한다.
        together = (min(change[0], change[1], change[4]) > JITTER
                    and min(change[2], change[3]) > 0)
        if ((delta < self.peak-JITTER).any() or abs(dx+dy) > 2*JITTER or abs(left-right) > 2*JITTER
                or abs(gap-left-right) > 2*JITTER or gap > dx-dy+JITTER
                or gap < (dx-dy)/2-JITTER or change.max() > 2*JITTER and not together):
            return False
        if together:
            self.sync = delta[:5]
        self.peak = np.maximum(self.peak, delta)
        return True
