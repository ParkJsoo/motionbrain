"""기존 미결과 감독 하강 한 건만 있는 가상 원장 및 제어기 응답."""
from copy import deepcopy
import hashlib
import json
import unittest

from learning.action_execution import SCHEMA, _action_evidence, selected_output_window
from learning.action_journal import digest
from learning.m3_return_review import verify_return_before
from learning.m3_trial import trial_request
from tests.test_m3_maintenance import _status
from tests.test_m3_trial import NEW, proof


def return_fixture():
    original, review = proof()
    return cancelled_fixture([original], review, NEW, rise=False)


def cancelled_fixture(prior, review, boot, *, rise, sampling=False, count=None):
    request = trial_request(boot, returning=rise, sampling=sampling)
    if count is None:
        count = 13 if rise else 18
    cursor = 10 + count
    cid = request['commandId']
    record = dict(request, ordinal=1, state='cancelled', reason='cancelled', targetDegrees=0.,
                  startedAtMs=2000, endedAtMs=2940, elapsedMs=940, overrunMs=0,
                  outputOff=True, targetReached=False)
    record['requestedPwm'] = record.pop('pwm')
    log = deepcopy(review['current']['outputs'])
    for i in range(count):
        log['entries'].append(dict(sequence=6+i, actionOrdinal=1, motor=3, pwm=(-1 if rise else 1)*min(10*(i+1), 178),
                                   atMs=2020+50*i, reason='driver_write'))
    for motor in range(1, 6):
        log['entries'].append(dict(sequence=5+count+motor, actionOrdinal=1, motor=motor, pwm=0,
                                   atMs=2939, reason='forced_off'))
    host = 'e'*32

    def bounds(method, lo, hi):
        return dict(clockId=host, earliest=lo, latest=hi, method=method, evidenceRef='host-journal:causal-http')

    action = _action_evidence(request, record, selected_output_window(log, record, 5, 0),
                              bounds('submit_round_trip', 10.2, 10.25), bounds('terminal_round_trip', 10.2, 11.18))
    result = dict(schemaVersion=SCHEMA, commandId=cid, executionState='known_terminal', action=action,
                  reason='controller_output_off', dispatchAttempted=True, automaticRetry=False,
                  physicalArrivalVerified=False, trainingEligible=False, cancelAttempted=True, cancelConfirmed=True,
                  lookupOutstandingAtCancel=rise, cancelHostBounds=bounds('cancel_round_trip', 11.12, 11.18))
    row = dict(commandId=cid, phase='known_terminal', result=result, expiresAt=30.,
               fingerprint=hashlib.sha256(json.dumps(request, sort_keys=True).encode()).hexdigest(),
               request=dict(action=deepcopy(request), executorSchema=SCHEMA, createdMonotonic=10., m3Review=review))
    rows = prior + [row]
    cap = dict(review['current']['capability'], recordCount=1)
    reads = []
    for i, (path, value) in enumerate((
            ('/collection_status', _status(boot, cursor, 3100)), ('/action_outputs', log), ('/actions', cap),
            ('/actions', dict(record, taskSuccess=None, visuallySettled=None)),
            ('/collection_status', _status(boot, cursor, 3300)))):
        body = json.dumps(value).encode()
        start = 11.3 + i*.05
        reads.append(dict(method='GET', device='controller', path=path, status=200, hostClockId=host,
                          query=dict(commandId=cid, bootId=boot) if i == 3 else {},
                          headers={'content-length': str(len(body)), 'content-type': 'application/json'},
                          bytes=len(body), sha256=hashlib.sha256(body).hexdigest(), json=deepcopy(value),
                          requestStartedMonotonic=start, headersAvailableMonotonic=start+.01,
                          bodyReadCompletedMonotonic=start+.02, receivedMonotonic=start+.03))
    events = dict(after=reads, verifiedOff=True, disarmed=True, trainingEligible=False, autonomous=False,
                  measurementVerified=False, armAttempt=9.8, disarmAttempt=11.2, result=deepcopy(result),
                  preflight=dict(_status(boot, 5, 1800), state='ARMED'), postCapability=deepcopy(cap),
                  postRecord=deepcopy(record), cursor=cursor, captureExit='capture_process_failed', error='ValueError',
                  abort=('ValueError m3_tracking_failed_m3_return_rise_observed' if rise
                         else 'ValueError m3_camera_lost'))
    current = dict(review['current'], initialCapability=deepcopy(cap), capability=deepcopy(cap),
                   initialStatus=_status(boot, cursor, 3700), outputStatus=_status(boot, cursor, 3800), outputs=log)
    return rows, {}, dict(events=events, current=current, snapshotSha256=digest(rows),
                          resolutionSnapshotSha256=digest({}))


class ReturnReviewTest(unittest.TestCase):
    def test_only_returns_previous_request_without_changing_any_evidence(self):
        rows, resolutions, before = return_fixture()
        original = deepcopy((rows, resolutions, before))
        request = verify_return_before(rows, resolutions, before)
        self.assertEqual(request, trial_request(NEW))
        request['pwm'] = -178
        self.assertEqual((rows, resolutions, before), original)
        self.assertEqual(rows[0]['phase'], 'outcome_unknown')

    def test_prior_unresolved_and_only_one_downward_trial_required_even_with_updated_snapshot(self):
        for change in (lambda rows, res: rows.clear(),
                       lambda rows, res: rows.pop(),
                       lambda rows, res: rows.reverse(),
                       lambda rows, res: rows.append(deepcopy(rows[-1])),
                       lambda rows, res: rows.insert(-1, dict(rows[0], phase='not_sent')),
                       lambda rows, res: rows[0].update(phase='known_terminal'),
                       lambda rows, res: res.update({rows[0]['commandId']: {}}),
                       lambda rows, res: res.update({rows[-1]['commandId']: {}}),
                       lambda rows, res: rows[-1].update(phase='outcome_unknown'),
                       lambda rows, res: rows[-1].update(fingerprint='f'*64),
                       lambda rows, res: rows[-1]['request']['action'].update(pwm=-178),
                       lambda rows, res: rows[-1]['request']['m3Review'].update(operatorReviewed=False),
                       lambda rows, res: rows[-1]['request']['m3Review']['before'].update(rowSha256='f'*64)):
            rows, res, before = return_fixture()
            change(rows, res)
            before.update(snapshotSha256=digest(rows), resolutionSnapshotSha256=digest(res))
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_return_before(rows, res, before)

    def test_bind_post_gets_and_camera_failure_to_exact_journal_result(self):
        for change in (lambda e: e.update(disarmed=1), lambda e: e.update(verifiedOff=False),
                       lambda e: e.update(measurementVerified=True), lambda e: e.update(autonomous=True),
                       lambda e: e.update(trainingEligible=True), lambda e: e.update(captureExit=None),
                       lambda e: e.update(abort=None), lambda e: e.update(cursor=29),
                       lambda e: e.update(abort='ValueError operator_stop_requested'),
                       lambda e: e.update(abort='ValueError m3_camera_lost '),
                       lambda e: e['result'].update(cancelConfirmed=False),
                       lambda e: e['after'].reverse(), lambda e: e['after'].pop(),
                       lambda e: e['after'][2].update(method='POST'),
                       lambda e: e['after'][3].update(query={}),
                       lambda e: e['after'][1].update(hostClockId='c'*32),
                       lambda e: e['after'][1].update(requestStartedMonotonic=11.1),
                       lambda e: e['after'][3]['json'].update(taskSuccess=True),
                       lambda e: e['postRecord'].update(elapsedMs=941),
                       lambda e: e['postCapability'].update(active=True),
                       lambda e: e['preflight'].update(state='IDLE')):
            rows, res, before = return_fixture()
            change(before['events'])
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_return_before(rows, res, before)

    def test_both_post_gets_bound_to_submit_cancel_and_elapsed_interval(self):
        rows, res, before = return_fixture()
        reads = before['events']['after']

        def verify(first, last):
            reads[0]['json']['uptimeMs'] = first
            reads[-1]['json']['uptimeMs'] = last
            verify_return_before(rows, res, before)

        # 이 시계 배치에서는 취소 시각이 하한, 제출 시각이 상한을 결정한다.
        verify(3058, 3258)
        verify(3132, 3332)
        verify(3100, 3268)
        for first, last in ((3057, 3258), (3153, 3352), (3058, 3257), (3132, 3353)):
            with self.subTest(first=first, last=last), self.assertRaisesRegex(ValueError, 'cancel_time'):
                verify(first, last)
        for first, last in ((3133, 3332), (3132, 3333), (3152, 3352)):
            with self.subTest(first=first, last=last), self.assertRaisesRegex(ValueError, 'start_time'):
                verify(first, last)
        with self.assertRaisesRegex(ValueError, 'read_gap'):
            verify(3100, 3267)

    def test_tampered_cancel_cannot_be_reused_even_when_events_and_snapshot_match(self):
        for change in (lambda r: r.update(replayed=True), lambda r: r.update(cancelConfirmed=1),
                       lambda r: r.update(cancelAttempted=False), lambda r: r.update(automaticRetry=True),
                       lambda r: r.update(dispatchAttempted=False), lambda r: r.update(trainingEligible=True),
                       lambda r: (r['cancelHostBounds'].update(earliest=11.17),
                                  r['action']['startHostBounds'].update(latest=10.21)),
                       lambda r: r['action']['outputOffHostBounds'].update(latest=11.19),
                       lambda r: r['action']['outputSequenceBounds'].update(first=7),
                       lambda r: r['action']['request'].update(motor=2),
                       lambda r: r['action']['record'].update(state='completed'),
                       lambda r: r['action']['record'].update(reason='operator_override'),
                       lambda r: r['action']['record'].update(outputOff=False),
                       lambda r: r['action']['outputLog']['entries'][0].update(atMs=2021)):
            rows, res, before = return_fixture()
            change(rows[-1]['result'])
            before['snapshotSha256'] = digest(rows)
            before['events']['result'] = deepcopy(rows[-1]['result'])
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_return_before(rows, res, before)

    def test_preserved_outputs_require_all_eighteen_steps_and_exact_five_stops(self):
        for index, change in ((0, dict(atMs=55)), (5, dict(actionOrdinal=True)), (6, dict(atMs=2000)),
                              (22, dict(pwm=177)), (22, dict(atMs=2939)), (23, dict(motor=3)),
                              (25, dict(pwm=1)), (27, dict(reason='driver_write'))):
            rows, res, before = return_fixture()
            events, log = before['events'], before['current']['outputs']
            log['entries'][index].update(change)
            events['after'][1]['json'] = deepcopy(log)
            rows[-1]['result']['action']['outputLog']['entries'] = deepcopy(log['entries'][5:])
            events['result'] = deepcopy(rows[-1]['result'])
            before['snapshotSha256'] = digest(rows)
            with self.subTest(index=index, change=change), self.assertRaises(ValueError):
                verify_return_before(rows, res, before)

    def test_fresh_new_read_of_same_boot_after_last_disarmed_status(self):
        for change in (lambda b: b.update(snapshotSha256='a'*64),
                       lambda b: b.update(resolutionSnapshotSha256='b'*64),
                       lambda b: b['current']['outputs']['entries'].pop(),
                       lambda b: b['current']['outputs']['entries'][6].update(atMs=2071),
                       lambda b: b['current']['initialCapability'].update(bootId='c'*32),
                       lambda b: b['current']['capability'].update(recordCount=True),
                       lambda b: b['current']['capability'].update(recordCount=2),
                       lambda b: b['current']['capability'].update(stopOverrun=True),
                       lambda b: b['current']['initialStatus'].update(uptimeMs=3300),
                       lambda b: b['current'].update(readDurationSeconds=.097)):
            rows, res, before = return_fixture()
            change(before)
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_return_before(rows, res, before)

    def test_position_and_idle_checks_cover_each_status(self):
        for i in range(5):
            for change in (lambda s: s['shoulderAngle'].update(angleDeg=190.501),
                           lambda s: s['shoulderAngle'].update(angleDeg=189.499),
                           lambda s: s['motors']['M3'].update(speed=False),
                           lambda s: s['outputProof'].update(stable=False),
                           lambda s: s['sensor'].update(imuOk=False),
                           lambda s: s['teleop'].update(controlActive=True)):
                rows, res, before = return_fixture()
                e, c = before['events'], before['current']
                status = [e['preflight'], e['after'][0]['json'], e['after'][4]['json'],
                          c['initialStatus'], c['outputStatus']][i]
                status['shoulderAngle']['angleDeg'] = 190.5
                verify_return_before(rows, res, before)
                change(status)
                with self.subTest(status=i, change=change), self.assertRaises(ValueError):
                    verify_return_before(rows, res, before)
