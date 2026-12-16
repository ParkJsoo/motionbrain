import copy
import unittest

from learning.shoulder_route_data import audit_roundtrip, stationary_pairs


def state(angle, t):
    return dict(state='IDLE', uptimeMs=t, motorEnabled=False,
                motors={f'M{i}':dict(enabled=False, speed=0) for i in range(1, 6)},
                teleop=dict(deadman=False, controlActive=False),
                shoulderAngle=dict(angleDeg=angle, ageMs=15, active=False, sensorFresh=True,
                                   sensorReady=True, sensorConnected=True))


def entry():
    return dict(cap=dict(bootId='a'*32, active=False, enabled=True, profile='dual_view_sequence_v1',
                         recordCount=0, stopOverrun=False),
                cursor=0, state=state(218., 1),
                ring=dict(bootId='a'*32, clockDomain='controller_boot_millis', evidence='driver_write',
                          entries=[], dropped=0))


def leg(before, target):
    after = copy.deepcopy(before)
    after['cap']['recordCount'] += 1
    ordinal = after['cap']['recordCount']
    down = target < before['state']['shoulderAngle']['angleDeg']
    t = before['state']['uptimeMs']+10
    after['state'] = state(target, t+1100)
    cid = 'sample-'+str(ordinal)
    req = dict(kind='shoulder', bootId='a'*32, commandId=cid, durationMs=2000,
               motor=4, percent=75, targetDegrees=target, pwm=0)
    rec = dict(req, requestedPwm=0, ordinal=ordinal, startedAtMs=t, endedAtMs=t+1000,
               elapsedMs=1000, overrunMs=0, state='completed', reason='target_reached',
               outputOff=True, targetReached=True)
    del rec['pwm']
    writes = [dict(sequence=before['cursor']+i+1, atMs=t+i*400, motor=4, pwm=pwm,
                   reason='driver_write', actionOrdinal=ordinal)
              for i, pwm in enumerate((-10 if down else 10, 0))]
    writes.extend(dict(sequence=before['cursor']+2+i, atMs=t+1000, motor=i, pwm=0,
                       reason='forced_off', actionOrdinal=ordinal) for i in range(1,6))
    after['ring']['entries'].extend(writes)
    after['cursor'] += len(writes)
    action = dict(request=req, record=rec, startHostBounds=dict(clockId='host',latest=t/1000),
                  outputOffHostBounds=dict(clockId='host',latest=t/1000+1), outputLog=dict(after['ring'], entries=writes),
                  outputSequenceBounds=dict(first=before['cursor']+1, last=after['cursor'],
                                            evidenceRef='host-journal:'+cid))
    evidence = dict(verified=True, schemaVersion='motionbrain.m4_preflight.v1', request=req,
                    fullStatusReceipt=dict(status=200,json=dict(shoulderAngle=dict(motorDefaultSpeed=100))))
    return before, dict(commandId=cid, m4PreflightEvidence=evidence, action=action, executionState='known_terminal',
                        actionLabel='shoulder/down' if down else 'shoulder/up',
                        dispatchAttempted=True, automaticRetry=False), after


class RouteTest(unittest.TestCase):
    def test_connected_only(self):
        a = leg(entry(), 217.)
        b = leg(copy.deepcopy(a[2]), 218.)
        self.assertFalse(audit_roundtrip(a,b)['controlEligible'])
        b[0]['cap']['profile'] = b[2]['cap']['profile'] = 'other'
        with self.assertRaisesRegex(ValueError, 'disconnected'):
            audit_roundtrip(a,b)

    def test_cancel_and_altered_output(self):
        a = leg(entry(), 217.)
        b = leg(a[2], 218.)
        b[1]['cancelAttempted'] = True
        with self.assertRaisesRegex(ValueError, 'incomplete'):
            audit_roundtrip(a,b)
        b[1]['cancelAttempted'] = False
        b[1]['action']['outputLog']['entries'] = []
        with self.assertRaisesRegex(ValueError, 'unverified'):
            audit_roundtrip(a,b)

    def test_reject_wrong_sign_excess_and_partial_stop(self):
        for pwm in (10, -76):
            a = leg(entry(), 217.)
            a[2]['ring']['entries'][0]['pwm'] = pwm
            with self.assertRaisesRegex(ValueError, 'unverified_action_drive'):
                audit_roundtrip(a, leg(a[2], 218.))
        a = leg(entry(), 217.)
        a[2]['ring']['entries'][-1]['reason'] = 'driver_write'
        with self.assertRaisesRegex(ValueError, 'unverified_five_axis_stop'):
            audit_roundtrip(a, leg(a[2], 218.))

    def test_stale_final_angle(self):
        a = leg(entry(), 217.)
        a[2]['state']['shoulderAngle']['ageMs'] = 101
        with self.assertRaisesRegex(ValueError, 'unverified'):
            audit_roundtrip(a, leg(a[2], 218.))

    def test_sensor_precedes_both_frames_and_expires(self):
        before, after = entry(), entry()
        after['state']['uptimeMs'] = 2000
        samples = [dict(start=t, end=t+.05, state=state(218., i+10)) for i,t in enumerate([1.,1.4])]
        def frame(i,t):
            clock = dict(sourceEarliest=t, sourceLatest=t+.01, availableAt=t+.02)
            return dict(frameId=f's:{i}', nearFrameId=f'n:{i}', extClock=clock, nearClock=clock,
                        decidedAt=t+.1, features=dict(sx=1))
        rows = [frame(0,.9),frame(1,1.42),frame(2,2.2)]
        def run():
            return stationary_pairs(before,after,samples,rows,session='s',camera_boot='n',max_age=.69,max_skew=.69)
        self.assertEqual([x['sensorIndex'] for x in run()['pairs']], [0])
        self.assertEqual([x['reason'] for x in run()['excluded']], ['no_prior_reading','sensor_age'])
        rows[0] = frame(0, samples[0]['end'])
        self.assertEqual(run()['excluded'][0]['reason'], 'no_prior_reading')
        rows[0]['activeAcknowledgedAt'] = .1
        with self.assertRaisesRegex(ValueError,'nonstationary'):
            run()
        del rows[0]['activeAcknowledgedAt']
        rows[2]['frameId'] = 's:1'
        with self.assertRaisesRegex(ValueError,'invalid_frame'):
            run()
        samples[1]['state']['motors']['M2']['enabled'] = True
        with self.assertRaisesRegex(ValueError,'idle_sensor'):
            run()


class RollingEvidenceTest(unittest.TestCase):
    def test_archive_across_wraps(self):
        from learning.shoulder_route_data import _verified_output, snapshot
        before = entry()
        for i in range(32):
            _, result, after = leg(before, 217. if i % 2 == 0 else 218.)
            ring = after['ring']
            if len(ring['entries']) > 128:
                ring['entries'] = ring['entries'][-128:]
                ring['dropped'] = after['cursor'] - 128
                result['action']['outputLog'].update(dropped=0, historicalDropped=ring['dropped'])
            _verified_output(before, result, after, allow_rolled=True)
            before = after
        with self.assertRaises(ValueError):
            snapshot(after)
        _, result, after = leg(before, 217.)
        ring = after['ring']
        ring['entries'] = ring['entries'][-128:]
        ring['dropped'] += 7
        log = result['action']['outputLog']
        log.update(dropped=0, historicalDropped=ring['dropped'])
        for problem in ('overwrite', 'gap', 'metadata', 'ordinal'):
            damaged = copy.deepcopy((before, result, after))
            first, row, last = damaged
            if problem == 'overwrite':
                last['ring']['entries'][0]['pwm'] = 99
            elif problem == 'gap':
                last['ring']['entries'].pop(0)
                last['ring']['dropped'] += 1
            elif problem == 'metadata':
                row['action']['outputLog']['historicalDropped'] -= 1
            else:
                last['ring']['entries'][-1]['actionOrdinal'] -= 1
            with self.assertRaises(ValueError):
                _verified_output(*damaged, allow_rolled=True)
