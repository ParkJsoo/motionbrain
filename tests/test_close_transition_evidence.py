"""합성한 V2 관측·원장·제어기 출력 사이의 결합을 검사한다."""
from copy import deepcopy
import hashlib
import json
import unittest

from learning.action_execution import SCHEMA, SEQUENCE_V2, V2_CLOSE_PREFIX
from learning.close_transition_evidence import verify_outputs
from learning.table_grip import CLOSE, OPEN, grip_profile
from tests.test_shoulder_route_data import state


BOOT = 'b'*32


def _idle(at, entries, count, locked=False):
    cursor = len(entries)
    ring = dict(bootId=BOOT, clockDomain='controller_boot_millis', evidence='driver_write',
                entries=deepcopy(entries[-128:]), dropped=max(0, cursor-128))
    status = state(214., int(at*1000))
    status.update(schemaVersion='collection.v1', outputProof=dict(
        schemaVersion='driver_cursor.v1', bootId=BOOT, stable=True, sequenceBefore=cursor, sequenceAfter=cursor))
    cap = dict(profile=SEQUENCE_V2, bootId=BOOT, active=False, enabled=True, recordCount=count,
               recordCapacity=32, stopOverrun=False, sequenceLocked=locked)
    return dict(boot=BOOT, at=at, ring=ring, cap=cap, state=status, cursor=cursor)


def episode(*, closing=True, cancel=False, prior=5, preemptive=False):
    label, motor = (CLOSE, 1) if closing else ('elbow/down', 3)
    command = dict(kind='pulse', motor=motor, pwm=-153 if closing else 153,
                   durationMs=1500, percent=0, targetDegrees=0)
    plan = dict(controllerBootId=BOOT, controllerProfile=SEQUENCE_V2, maxActions=1 if closing else 2,
                profiles={label: dict(command=command)}, maxAge=.69, maxSkew=.69, minDispatchVisualReserve=.4)
    if preemptive:
        from learning.joint_timing import ONSET_MS, PREEMPTIVE_PROFILE, pulse_timing
        from tests.test_autonomous_output import profile
        plan.update(maxActions=1, responsePolicy={}, jointTiming=PREEMPTIVE_PROFILE,
                    profiles={k: profile(k, 204 if k == 'base/right' else 178, pulse_timing(k)['durationMs'])
                              for k in ONSET_MS})
        label = preemptive
        command = plan['profiles'][label]['command']
    if closing:
        plan.update(responsePolicy={}, tableGrip=dict(action=label, tableSupported=True,
                    shoulderDeg=214., release=grip_profile(OPEN)))
    writes = [dict(sequence=i+1, motor=i%5+1, atMs=10, pwm=0, reason='forced_off', actionOrdinal=0)
              for i in range(prior)]
    before = _idle(1, writes, 0)
    rows, actions, journal = [], [], {}
    for i in range(1, plan['maxActions']+1):
        cid = (V2_CLOSE_PREFIX if closing else 'seq-v2-00000000') + str(i)*24
        req = dict(command, bootId=BOOT, commandId=cid)
        start = 2*i
        cursor = len(writes)
        for n, pwm in enumerate([-10 if command['pwm'] < 0 else 10, 0, 0, 0, 0, 0]):
            writes.append(dict(sequence=len(writes)+1, motor=n or motor, atMs=start*1000+(100 if n else 10),
                               pwm=pwm, reason='forced_off' if n else 'driver_write', actionOrdinal=i))
        for j in range(3):
            t = start-.2+j*.13
            clock = dict(sourceEarliest=t, sourceLatest=t, availableAt=t)
            rows.append(dict(frameId=f's:{len(rows)}', nearFrameId=f'n:{len(rows)}', action=label,
                             modelAction=label, candidateVerifiedOffAt=start-.3, eligibleActions=[label],
                             activeCommandId=cid if j == 2 else None, activeAcknowledgedAt=start+.01 if j == 2 else None,
                             decidedAt=t, nearClock=clock, extClock=clock))
        ids = [[r['frameId'], r['nearFrameId']] for r in rows[-3:]]
        rec = dict(req, requestedPwm=req['pwm'], ordinal=i, startedAtMs=start*1000, endedAtMs=start*1000+100,
                   elapsedMs=100, overrunMs=0, targetReached=False, outputOff=True,
                   state='cancelled' if cancel else 'completed', reason='cancelled' if cancel else 'planned_stop')
        del rec['pwm']
        action = dict(request=req, record=rec, startHostBounds=dict(clockId='host', earliest=start, latest=start+.01),
                      outputOffHostBounds=dict(clockId='host', earliest=start, latest=start+.12),
                      outputSequenceBounds=dict(first=cursor+1, last=len(writes), evidenceRef='host-journal:'+cid),
                      outputLog=dict(entries=writes[cursor:], bootId=BOOT, clockDomain='controller_boot_millis',
                                     dropped=0, evidence='driver_write'))
        result = dict(commandId=cid, action=action, dispatchAttempted=True, automaticRetry=False,
                      executionState='known_terminal')
        if cancel:
            result.update(cancelAttempted=True, cancelConfirmed=True)
        else:
            result.update(plannedStopAttempted=True, plannedStopConfirmed=True)
        journal[cid] = dict(commandId=cid, phase='known_terminal', result=deepcopy(result),
                            fingerprint=hashlib.sha256(json.dumps(req, sort_keys=True).encode()).hexdigest(),
                            request=dict(executorSchema=SCHEMA, action=req, sequenceProfile=SEQUENCE_V2,
                                         createdMonotonic=start-.04))
        feedback = dict(postAckPair=True, frames=ids[-1], decision='cancel' if cancel else 'planned_stop',
                        at=start+.07, activeCommandId=cid, acknowledged=start+.01)
        result.update(actionLabel=label, offConfirmedAt=start-.3, admissionPairs=ids[:2],
                      alignedPoseAdmissions=[ids[:2]], startPoseChecks=[dict(shoulderDeg=214., offConfirmedAt=start-.02)],
                      observedRunningPairs=1, motionFeedback=[feedback])
        if cancel:
            result['closeTransitionBlocked'] = True
        else:
            result['transitionOffSequence'] = cursor
        actions.append(result)
    return plan, rows, actions, journal, before, _idle(start+1, writes, i, cancel)


class EvidenceTests(unittest.TestCase):
    def test_preemptive_replay_rejects_otherwise_valid_downward_output(self):
        self.assertIsNone(verify_outputs(*episode(closing=False, preemptive='elbow/up')))
        with self.assertRaisesRegex(ValueError, 'invalid_preemptive_output'):
            verify_outputs(*episode(closing=False, preemptive='elbow/down'))

    def test_second_admission_requires_a_new_off_check_after_settling(self):
        plan, rows, actions, journal, before, after = episode(closing=False)
        ready = actions[0]['action']['outputOffHostBounds']['latest'] + .6
        for boundary in (ready-.001, ready):
            actions[1]['offConfirmedAt'] = boundary
            for row in rows[-3:]:
                row['candidateVerifiedOffAt'] = boundary
            args = plan, rows, actions, journal, before, after
            if boundary < ready:
                with self.assertRaisesRegex(ValueError, 'invalid_output_clock'):
                    verify_outputs(*args)
            else:
                self.assertIsNone(verify_outputs(*args))

    def test_pose_and_vote_must_still_match_at_submission(self):
        for case in ('dissent', 'late_pose', 'angle'):
            with self.subTest(case=case), self.assertRaises(ValueError):
                args = episode()
                _, rows, actions, *_ = args
                pose = actions[0]['startPoseChecks'][-1]
                if case == 'dissent':
                    rows.insert(2, dict(rows[1], frameId='s:extra', nearFrameId='n:extra',
                                        action='hold', decidedAt=1.98, fault=True))
                elif case == 'late_pose':
                    pose['offConfirmedAt'] = 2.01
                else:
                    pose['shoulderDeg'] += .5
                verify_outputs(*args)

    def test_reused_admission_and_invalid_post_ack_cannot_prove_a_stop(self):
        for case in ('reuse', 'wrong_off', 'late', 'gap', 'pre_ack', 'fault', 'unsafe', 'side_stop'):
            with self.subTest(case=case), self.assertRaises(ValueError):
                args = episode(closing=False)
                _, rows, actions, *_ = args
                a, b = actions
                if case == 'reuse':
                    b['admissionPairs'] = b['alignedPoseAdmissions'][-1] = a['admissionPairs']
                elif case == 'wrong_off':
                    rows[-3]['candidateVerifiedOffAt'] -= .01
                elif case == 'late':
                    rows[-2]['decidedAt'] = 4.01
                elif case == 'gap':
                    rows.insert(-2, dict(rows[-3], frameId='s:extra', nearFrameId='n:extra'))
                elif case == 'pre_ack':
                    rows[-1]['extClock'] = dict(sourceEarliest=3.90, sourceLatest=3.99, availableAt=4.)
                elif case == 'fault':
                    rows[-1]['fault'] = True
                elif case == 'unsafe':
                    rows[-1]['unsafeMotionCommandId'] = b['commandId']
                else:
                    b['motionFeedback'][-1]['sideStop'] = True
                verify_outputs(*args)

    def test_completed_and_cancelled_are_distinct(self):
        for args in (episode(), episode(closing=False), episode(cancel=True, prior=126)):
            original = deepcopy(args)
            self.assertIsNone(verify_outputs(*args))
            self.assertEqual(original, args)
        with self.assertRaises(ValueError):
            verify_outputs(*episode(closing=False, cancel=True))

    def test_reject_splices_and_discontinuities(self):
        for change in ('journal', 'incomplete', 'boot', 'phase', 'clock', 'skip', 'order', 'drive',
                       'profile', 'stop', 'feedback', 'off'):
            with self.subTest(change=change), self.assertRaises(ValueError):
                args = episode(closing=False)
                plan, rows, actions, journal, before, after = args
                row = journal[actions[0]['commandId']]
                if change == 'journal':
                    row['result']['action']['record']['elapsedMs'] += 1
                elif change == 'incomplete':
                    del row['result']['action']
                elif change == 'boot':
                    before['boot'] = 'f'*32
                elif change == 'phase':
                    row['phase'] = 'outcome_unknown'
                elif change == 'clock':
                    after['at'] = rows[-1]['decidedAt']
                elif change == 'skip':
                    actions.pop(0)
                elif change == 'order':
                    actions.reverse()
                elif change == 'drive':
                    after['ring']['entries'][5]['pwm'] += 1
                elif change == 'profile':
                    plan['profiles']['elbow/down']['command']['pwm'] = 154
                elif change == 'stop':
                    actions[-1]['motionFeedback'][-1]['decision'] = 'cancel'
                elif change == 'feedback':
                    actions[-1]['motionFeedback'][-1]['frames'] = actions[0]['motionFeedback'][-1]['frames']
                else:
                    after['state']['motors']['M1']['enabled'] = True
                verify_outputs(*args)

    def test_cancel_requires_lock_and_intact_window(self):
        for change in ('unlocked', 'missing', 'changed', 'continued'):
            with self.subTest(change=change), self.assertRaises(ValueError):
                args = episode(cancel=True, prior=126)
                _, _, actions, _, _, after = args
                if change == 'unlocked':
                    after['cap']['sequenceLocked'] = False
                elif change == 'missing':
                    after['ring']['entries'].pop(0)
                elif change == 'changed':
                    after['ring']['entries'][0]['pwm'] = 50
                else:
                    actions.append(actions[0])
                verify_outputs(*args)
