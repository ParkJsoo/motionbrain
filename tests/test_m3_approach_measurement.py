"""모의 시계·카메라와 네이티브 제어기 기록으로 접근 계측 한 건을 검증한다."""
from contextlib import nullcontext, redirect_stdout
from copy import deepcopy
import hashlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from learning import powered_elbow_measurement as m
from learning.action_execution import selected_output_window
from learning.dual_view_policy import run_actions
from tests.test_bounded_service_native import NativeServiceFixture
from tests.test_dual_view_policy import pair
from tests.test_powered_elbow_measurement import FakeClock, plan
from tools import run_dual_view_policy as cli


def approach_plan():
    p = plan()
    p['profiles']['shoulder/up']['command']['targetDegrees'] = 217
    del p['poweredElbowStartCursor'], p['poweredElbowMeasurement']
    p.update(m3ApproachMeasurement=deepcopy(m.APPROACH), sideSampleFps=8,
             gripperSerial=dict(port='/dev/fixture', hardwareMac='0'*12))
    return p


def catalog(p):
    return m.PoweredElbowCatalog(p, p['profiles'], approach=True)


class ApproachTest(NativeServiceFixture, unittest.TestCase):
    variants = ('m3_approach',)

    def event(self, case='normal'):
        _, rec, full = self.run_case('m3-'+case, 'm3_approach')
        p = dict(approach_plan(), controllerBootId=rec['bootId'])
        c = catalog(p)
        req = c.request(m.LABEL, 218., rec['bootId'], c.measurement_id)
        cid = c.measurement_id
        log = selected_output_window(full, rec, 5, 0)
        start = dict(clockId='same-clock', earliest=1., latest=1.08)
        action = dict(request=req, record=rec, outputLog=log, outputSequenceBounds=dict(first=6, last=21),
                      startHostBounds=start, outputOffHostBounds=dict(start, latest=1.7))
        trace = []
        sample = dict(pair(m.LABEL, 1.15, 3), activeCommandId=cid, activeAcknowledgedAt=1.08,
                      policyAction=m.LABEL, reason='predicted_close_coordinate_gain')
        control = m.PoweredElbowControl(lambda:sample,.69,.69,clock=lambda:1.3)
        feedback = control.feedback(m.LABEL, .2, trace, admitted_pair=pair(m.LABEL, .9, 2))
        self.assertEqual(feedback(req, 1.08), 'continue')
        sample['extClock']['sourceEarliest'] = 0
        return c, dict(commandId=cid, actionLabel=m.LABEL, action=action, executionState='known_terminal',
                       dispatchAttempted=True, automaticRetry=False, motionFeedback=trace,
                       admissionPairs=[['side-1','near-1'],['side-2','near-2']])

    def test_only_dedicated_mode_with_fresh_epoch_can_propose(self):
        p = approach_plan()
        c = catalog(p)
        self.assertEqual(set(c.eligible_at(218.49)),m.MENU-{'shoulder/up'})
        self.assertEqual(set(c.profiles), {m.LABEL})
        self.assertEqual(c.required_profile, 'm3_approach_v1')
        self.assertEqual(c.measurement_id, 'm3-approach-'+'b'*32)
        for edit in [dict(poweredElbowMeasurement=m.COMMAND), dict(poweredElbowStartCursor=5),
                     dict(m3ApproachMeasurement=dict(m.APPROACH,startCursor=6)), dict(sideSampleFps=4),
                     dict(m3ApproachMeasurement=dict(m.APPROACH,command=m.COMMAND)),
                     dict(recoverCancelledReads=True), dict(maxActions=True), dict(maxActions=2),
                     dict(m3ApproachMeasurement=dict(m.APPROACH,profile='m3_stop_window_v1'))]:
            with self.subTest(edit=edit), self.assertRaises(ValueError):
                catalog(dict(p,**edit))
        with self.assertRaises(ValueError):
            m.PoweredElbowCatalog(p,p['profiles'])
        with self.assertRaises(ValueError):
            c.request(m.LABEL, 218., 'a'*32, c.measurement_id)
        with self.assertRaises(ValueError):
            c.check_entry(6, Mock())
        port = Mock()
        ctrl = m.PoweredElbowControl(lambda:pair('base/left',99.9,1), .69,.69,clock=lambda:100.)
        self.assertEqual(run_actions(ctrl,c,port,'b'*32,lambda:(218.,99.5),1,Mock()), 'hold_or_uncommissioned')
        port.propose.assert_not_called()

    def test_native_success_and_deadline_failure_stay_separate(self):
        for case in ('normal', 'wrap', 'cost-9', 'cost-10', 'late'):
            c, event = self.event(case)
            report = m.timing(event,5,approach=True)
            self.assertEqual(report['drivenPairs'],1)
            self.assertEqual(report['normal'],case in ('normal','wrap','cost-9'))
            self.assertFalse(report['trainingEligible'])
            self.assertEqual(report['formalTrials'],0)
            if not report['normal']:
                pose = Mock()
                self.assertFalse(m.observe_result(None,pose,event,None,c)['complete'])
                pose.assert_not_called()
            with self.assertRaises(ValueError):
                m.timing(event,5)

    def test_both_source_clocks_must_follow_first_drive_and_precede_cutoff(self):
        c, event = self.event()
        report = m.timing(event,5,approach=True)
        first = 1.08+(report['firstDriveMs']+1)/1000
        cutoff = 1.+(report['firstZeroMs']-1)/1000
        row = event['motionFeedback'][0]
        for edit in [dict(extClock=None),dict(nearClock=dict(row['nearClock'],sourceEarliest=first)),
                     dict(extClock=dict(row['extClock'],availableAt=1.31)),dict(at=cutoff),
                     dict(activeCommandId='another'),dict(activeAcknowledgedAt=1.09),
                     dict(frames=['side-2','near-3']),dict(modelAction='hold'),dict(effectiveAction='hold')]:
            changed = dict(event, motionFeedback=[dict(row,**edit)])
            with self.subTest(edit=edit):
                self.assertFalse(m.timing(changed,5,approach=True)['normal'])
        event['motionFeedback'] += [dict(row,at=1.31), dict(row,at=1.32,frames=['side-3','near-4'])]
        self.assertEqual(m.timing(event,5,approach=True)['drivenPairs'],1)
        event['motionFeedback'].append(dict(row, decision='cancel'))
        self.assertFalse(m.timing(event,5,approach=True)['normal'])

    def test_delayed_zero_timestamp_cannot_extend_driven_interval(self):
        _, event = self.event('cost-9')
        action = event['action']
        for write in action['outputLog']['entries'][-6:]:
            write['atMs'] = max(action['record']['startedAtMs'] + 544, write['atMs'])
        for at, expected in [(1.538,True), (1.539,False), (1.542,False)]:
            with self.subTest(at=at):
                event['motionFeedback'][0]['at'] = at
                self.assertEqual(m.timing(event,5,approach=True)['normal'], expected)

    def test_one_good_poll_does_not_mask_contradictory_evidence(self):
        _, event = self.event()
        row = event['motionFeedback'][0]
        for pairs in ([], [row['frames']]*2, [['a','b'],['c','b']]):
            self.assertFalse(m.timing(dict(event,admissionPairs=pairs),5,approach=True)['normal'])
        for edit in (dict(at=3.4),dict(at=1.29),dict(activeCommandId='other'),
                     dict(activeAcknowledgedAt=1.07),dict(nearClock=None)):
            with self.subTest(edit=edit):
                bad = dict(event,motionFeedback=[row,dict(row,**edit)])
                self.assertFalse(m.timing(bad,5,approach=True)['normal'])
        waiting = dict(row,postAckPair=False,reason='awaiting_post_ack_pair',at=1.09,
                       frames=event['admissionPairs'][-1],activeCommandId=None,activeAcknowledgedAt=None)
        event['motionFeedback'] = [waiting, row, dict(row,at=1.58)]
        self.assertTrue(m.timing(event,5,approach=True)['normal'])
        waiting['activeCommandId'] = 'other'
        self.assertFalse(m.timing(event,5,approach=True)['normal'])
        early = dict(row,nearClock=dict(row['nearClock'],sourceEarliest=1.081))
        event['motionFeedback'] = [early,dict(row,at=1.31)]
        self.assertFalse(m.timing(event,5,approach=True)['normal'])

    def test_unowned_delivery_not_eligible(self):
        c, event = self.event()
        for edit in (dict(replayed=True),dict(dispatchAttempted=False),dict(automaticRetry=True),
                     dict(executionState='outcome_unknown')):
            with self.assertRaises(ValueError):
                m.timing(dict(event,**edit),5,approach=True)
        self.assertFalse(m.observe_result(None,None,dict(event,cancelAttempted=True),None,c)['complete'])
        event['action']['outputOffHostBounds']['clockId'] = 'other'
        with self.assertRaises(ValueError):
            m.timing(event,5,approach=True)

    def test_post_stop_pairs_are_distinct_and_bound_to_the_new_pose(self):
        c, event = self.event()
        for bad in ('none','reused','stale','foreign','backwards','missing','publish-delay','clock-change'):
            clock = FakeClock()
            def latest():
                at = clock.now
                sample = dict(pair('hold',at,at),features=dict.fromkeys(m.FIELDS,1.),
                              eligibleActions=c.eligible_at(218.),candidateVerifiedOffAt=100.)
                if bad=='reused': sample['nearFrameId']='near-3'
                if bad=='stale': sample['candidateVerifiedOffAt']=99.
                if bad=='foreign': sample['eligibleActions']=[]
                if bad=='backwards': sample['extClock']=dict.fromkeys(sample['extClock'],100.01)
                if bad=='missing': sample['nearFrameId']=None
                if bad=='clock-change': sample['nearFrameId']='same'
                return sample
            control = m.PoweredElbowControl(latest,.69,.69,clock=clock.monotonic)
            pose = Mock(side_effect=lambda:(218.,clock.now))
            with self.subTest(bad=bad):
                if bad in ('reused','foreign','backwards','missing','clock-change'):
                    with self.assertRaises(ValueError):
                        m.after_off(control,pose,event,Mock(),c,sleep=clock.sleep)
                elif bad=='publish-delay':
                    result=m.after_off(control,pose,event,lambda *_: clock.sleep(2.97),c,sleep=clock.sleep)
                    self.assertFalse(result['complete'])
                    self.assertEqual(len(result['pairs']),2)
                else:
                    result=m.after_off(control,pose,event,Mock(),c,sleep=clock.sleep)
                    self.assertEqual(len(result['pairs']),4 if bad=='none' else 0)
                    self.assertEqual(result['complete'],bad=='none')
                    self.assertEqual(pose.call_count,2)

    def test_cli_requires_plan_flag_digest_and_matching_controller_before_capture(self):
        with tempfile.TemporaryDirectory() as d, redirect_stdout(io.StringIO()) as out:
            path = Path(d)/'plan.json'
            p = dict(approach_plan(), helper='mock', helperSha256='unused', controllerUrl='http://offline.invalid')
            path.write_text(json.dumps(p))
            args = ['--plan',str(path)]
            with self.assertRaises(ValueError):
                cli.main(args)
            with self.assertRaises(ValueError):
                cli.main(args+['--measure-powered-elbow'])
            args += ['--measure-m3-approach']
            with patch.object(cli,'load_policy', return_value=Mock(labels=list(m.MENU))), patch.object(cli,'verified'), \
                    patch.object(cli,'BoundedActionHTTP') as port, patch.object(cli,'multiprocessing') as mp, \
                    patch.object(cli,'capture_parent',return_value=nullcontext(Path(d))), \
                    patch.dict(cli.os.environ,MOTIONBRAIN_HTTP_TOKEN='mock'):
                self.assertEqual(cli.main(args),0)
                self.assertEqual(json.loads(out.getvalue())['requiredProfile'],m.M3_APPROACH_PROFILE)
                with self.assertRaisesRegex(ValueError,'confirmed_plan'):
                    cli.main(args+['--execute'])
                port.assert_not_called()
                port.return_value.reader.capability.return_value = dict(bootId='b'*32,enabled=True,
                        active=False,profile='dual_view_timer_v1')
                digest=hashlib.sha256(path.read_bytes()).hexdigest()
                with self.assertRaisesRegex(ValueError,'owner_unavailable'):
                    cli.main(args+['--execute','--confirm-plan-sha256',digest])
                self.assertEqual(port.call_args.kwargs['required_profile'],m.M3_APPROACH_PROFILE)
                mp.get_context.return_value.Process.return_value.start.assert_not_called()

    def test_cli_records_native_outcome_and_requires_final_off_check(self):
        for case, final_off, expected in [('normal',True,0), ('normal',False,1), ('cost-10',True,1)]:
            with self.subTest(case=case, final_off=final_off), tempfile.TemporaryDirectory() as d:
                c, event = self.event(case)
                boot = event['action']['request']['bootId']
                path = Path(d)/'plan.json'
                p = dict(approach_plan(), controllerBootId=boot, helper='mock', helperSha256='unused',
                         controllerUrl='http://offline.invalid')
                path.write_text(json.dumps(p))
                args = ['--plan',str(path),'--measure-m3-approach','--execute','--confirm-plan-sha256',
                        hashlib.sha256(path.read_bytes()).hexdigest()]
                clock = FakeClock()
                pose = Mock(cursor=5)
                def read_pose():
                    if pose.call_count > 1:
                        self.assertEqual(pose.cursor,21)
                    if pose.call_count == 3 and not final_off:
                        raise ValueError('all_off_epoch_unverified')
                    return 218.,clock.now
                pose.side_effect = read_pose
                def simulated(control, catalog, executor, controller, off_pose, budget, record, **kwargs):
                    self.assertEqual((controller,budget,catalog.measurement_id),(boot,1,c.measurement_id))
                    def fresh():
                        clock.sleep(.1)
                        return dict(pair('hold',clock.now,clock.now),features=dict.fromkeys(m.FIELDS,1.),
                                    eligibleActions=c.eligible_at(218.),candidateVerifiedOffAt=100.)
                    control.latest, control.clock = fresh, clock.monotonic
                    record(event)
                    return 'device_stopped' if case=='cost-10' else 'action_budget'
                with patch.object(cli,'load_policy',return_value=Mock(labels=list(m.MENU))), \
                        patch.object(cli,'verified'), patch.object(cli,'multiprocessing') as mp, \
                        patch.object(cli,'BoundedActionHTTP') as port, patch.object(cli,'IdlePose',return_value=pose), \
                        patch.object(cli,'BoundedActionExecutor') as executor, patch.object(cli,'ActionLookupWorker'), \
                        patch.object(cli,'run_actions',side_effect=simulated) as run, redirect_stdout(io.StringIO()), \
                        patch.object(cli,'capture_parent',return_value=nullcontext(Path(d))), \
                        patch.dict(cli.os.environ,MOTIONBRAIN_HTTP_TOKEN='mock'):
                    mp.get_context.return_value.Process.return_value.pid = None
                    mp.get_context.return_value.Process.return_value.is_alive.return_value = False
                    executor.return_value.journal.readiness.return_value = dict(ready=True)
                    port.return_value.reader.capability.return_value = dict(bootId=boot,enabled=True,
                        active=False,profile=m.M3_APPROACH_PROFILE)
                    self.assertEqual(cli.main(args),expected)
                    run.assert_called_once()
                    executor.return_value.close.assert_called_once()
                evidence, = Path(d).glob('*/m3-approach.json')
                saved = json.loads(evidence.read_text())
                self.assertEqual(saved['complete'],expected==0)
                self.assertEqual(saved['terminal'],event['action']['record']['state'])
                self.assertEqual(pose.call_count,1 if case=='cost-10' else 3)
