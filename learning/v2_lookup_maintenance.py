"""조회 실패에 따른 V2 취소의 호스트 원장 전이와 DISARM 직후 정지 증거."""
from learning import v2_http_cancel_v1
from learning.action_execution import BoundedActionExecutor
from learning.action_journal import digest
from learning.artifacts import _decode_json
from learning.m3_maintenance import _expect, _idle, _initial_outputs, _require


def timed_lookup(row):
    return row['result'].get('lookupFailure', {}).get('stage') in ('mbr1', 'http-v2')


def verify_lookup_history(db, row):
    """미결 저장 후 실제 취소 응답만 추가된 원장 이력을 확인한다."""
    timed = timed_lookup(row)
    full = timed or v2_http_cancel_v1.requires_dispatch_history(row)
    history = db.execute('SELECT before_json, after_json FROM action_history WHERE command_id=? '
                         'ORDER BY id DESC LIMIT ?', (row['commandId'], 4 if full else 1)).fetchall()
    pending = dict(row['result'], cancelConfirmed=False)
    if timed:
        del pending['cancelHostBounds']
    del pending['cancelApplied'], pending['cancelRecord']
    pending_row = dict(row, result=pending)
    _require(history and digest(_decode_json(history[0][0].encode())) == digest(pending_row)
             and digest(_decode_json(history[0][1].encode())) == digest(row), 'v2_lookup_history_changed')
    if full:
        # reserve는 phase만 바꾼다. 첫 save부터 정확히 세 전이여야 하며 복제한 꼬리도 거부한다.
        awaiting = BoundedActionExecutor._result(row['commandId'], 'not_sent', 'awaiting_confirmation')
        validating = dict(row, phase='validating', result=awaiting)
        dispatch = BoundedActionExecutor._result(row['commandId'], 'outcome_unknown', 'dispatch_reserved', True,
                                                  outputBaseline=pending['outputBaseline'])
        reserved = dict(row, phase='dispatching', result=dispatch)
        _require(len(history) == 3
                 and digest(_decode_json(history[2][0].encode())) == digest(validating)
                 and digest(_decode_json(history[2][1].encode())) == digest(reserved)
                 and digest(_decode_json(history[1][0].encode())) == digest(reserved)
                 and digest(_decode_json(history[1][1].encode())) == digest(pending_row),
                 'v2_lookup_dispatch_changed')


def verify_host_result(row, host, record, cursor, failure, **bounds):
    """실행기 최종 미결 행과 호스트 로그의 취소 적용 증거를 함께 대조한다."""
    expected = BoundedActionExecutor._result(
        row['commandId'], 'outcome_unknown', 'TransientDeviceReadError', True,
        outputBaseline=dict(verifiedOffSequence=cursor, dropped=0),
        lookupFailure=failure, cancelAttempted=True, cancelConfirmed=True,
        cancelApplied=True, cancelRecord=record, **bounds)
    forbidden = {'action', 'cancelError', 'plannedStopAttempted', 'plannedStopConfirmed',
                 'plannedStopApplied', 'stopHostBounds', 'lookupOutstandingAtStop',
                 'lookupOutstandingAtCancel', 'streamAck', 'lookupAck', 'startHostBounds', 'cancelHostBounds'}
    _require(digest(row['result']) == digest(expected) == digest({k: host.get(k) for k in expected})
             and not (forbidden - expected.keys()).intersection(host),
             'stream_receipt_changed' if bounds else 'v2_lookup_cancel_row_changed')


def verify_lookup_cancel(row, before, record, cursor, last, initial):
    """명령·출력 검증을 통과한 같은 부팅의 정지와 저장 형식만 인정한다."""
    disarmed = before.get('afterDisarm')
    boot = record['bootId']
    _expect(disarmed, 'v2_lookup_disarm_required', boot=boot, cursor=last)
    _require(digest(disarmed['ring']) == digest(before['outputs'])
             and digest(disarmed['cap']) == digest(before['capability']), 'v2_lookup_disarm_changed')
    uptime = _idle(disarmed['state'], boot, last)
    _require(_initial_outputs(before['outputs'], boot, last) <= record['startedAtMs']
             < record['endedAtMs'] <= uptime < initial, 'v2_lookup_disarm_time_invalid')

    if timed_lookup(row):
        from learning.v2_stream_maintenance import verify_timed_cancel
        verify_timed_cancel(row, before, record, cursor)
    else:
        host = before.get('hostAction')
        _require(isinstance(host, dict) and not {'lookupProfile', 'streamProfile'}.intersection(host),
                 'v2_lookup_host_required')
        failure = v2_http_cancel_v1.verify_cancel(row, before, record, cursor)
        verify_host_result(row, host, record, cursor, failure)
