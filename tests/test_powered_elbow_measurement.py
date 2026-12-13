"""실물용 M3 반응 계측의 모의 시간·영상·출력 검증."""
from unittest.mock import Mock
import unittest

from learning import powered_elbow_measurement as m
from learning.dual_view_policy import ACTIONS
from tests.test_action_execution import FakeClock
from tests.test_dual_view_policy import command, pair


def plan():
    profiles = {k:dict(command=command(*ACTIONS[k])) for k in m.MENU}
    profiles[m.LABEL] = dict(command=dict(m.COMMAND, durationMs=550))
    return dict(controllerBootId='b'*32, poweredElbowStartCursor=21,profiles=profiles, poweredElbowMeasurement=m.COMMAND.copy(),
                external=dict(viewConfigurationId=m.LEGACY_SIDE_VIEW), scene=dict(object='pink-prism'),
                maxAge=.69, maxSkew=.69, minDispatchVisualReserve=.4, seconds=20, maxActions=1,
                responsePolicy=dict(approachEvaluation='close_coordinates'), gripperSerial=dict(port='fixture'),
                useDevicePoseLimits=True, poseAwareCandidates=True, ackAlignedGripperCapture=True,
                asyncActionLookup=True, overlapPoseWithCapture=True, refreshExpiredDispatch=True)


def receipt(elapsed=540):
    cid = 'powered-m3-'+'b'*32+'-21'
    req = dict(m.COMMAND, bootId='b'*32, commandId=cid)
    rec = dict(req, ordinal=2, startedAtMs=100, endedAtMs=100+elapsed, elapsedMs=elapsed,
               outputOff=True, targetReached=False, requestedPwm=95, overrunMs=elapsed-540,
               state='completed' if elapsed==540 else 'timed_out',
               reason='duration_elapsed' if elapsed==540 else 'deadline_exceeded')
    del rec['pwm']
    edges = [dict(sequence=22+i,actionOrdinal=2,atMs=130+50*i,motor=3,pwm=min(95,(i+1)*10),
                  reason='driver_write') for i in range(10)]
    edges.extend(dict(sequence=32+i,actionOrdinal=2,atMs=640,motor=k,pwm=0,reason='forced_off')
                 for i,k in enumerate([3,1,2,3,4,5]))
    log = dict(bootId=req['bootId'],evidence='driver_write',clockDomain='controller_boot_millis',
               dropped=0,entries=edges)
    return dict(commandId=cid,actionLabel=m.LABEL,executionState='known_terminal',automaticRetry=False,
                action=dict(request=req,record=rec,outputLog=log,outputSequenceBounds=dict(first=22,last=37),
                            startHostBounds=dict(earliest=1.,latest=1.08),outputOffHostBounds=dict(latest=1.7)),
                motionFeedback=[dict(postAckPair=True,at=1.38,acknowledged=1.08,decision='continue',
                    frames=['side','near'],activeCommandId=cid,activeAcknowledgedAt=1.08)])


class PoweredTest(unittest.TestCase):
    def test_menu_preserved_one_short_command_only(self):
        p = plan()
        c = m.PoweredElbowCatalog(p,p['profiles'])
        self.assertEqual(set(c.eligible_at(229)),m.MENU-{'shoulder/up'})
        self.assertEqual(set(c.profiles),{m.LABEL})
        self.assertEqual(c.request(m.LABEL,229,'a'*32,'probe')['durationMs'],540)
        self.assertEqual(p['profiles'][m.LABEL]['command']['durationMs'],550)
        with self.assertRaises(ValueError):
            c.validate(dict(c.request(m.LABEL,229,'a'*32,'probe'),durationMs=550))
        for k,v in [('maxActions',2),('maxAge',.7),('gripperSerial',None),
                    ('asyncActionLookup',False),('poweredElbowMeasurement',dict(m.COMMAND,pwm=96))]:
            with self.assertRaises(ValueError):
                m.PoweredElbowCatalog(dict(p,**{k:v}),p['profiles'])

    def test_same_epoch_is_not_reusable(self):
        p=plan()
        c=m.PoweredElbowCatalog(p,p['profiles'])
        journal=Mock()
        journal.readiness.return_value={'ready':True}
        c.check_entry(21,journal)
        journal.readiness.assert_called_once_with(receipt()['commandId'])
        with self.assertRaises(ValueError):
            c.check_entry(22,journal)
        journal.readiness.return_value={'ready':False}
        with self.assertRaises(ValueError):
            c.check_entry(21,journal)

    def test_interruption_is_preserved_without_wait(self):
        for state in ('cancelled','failed'):
            event=receipt()
            event['action']['record'].update(state=state,reason='interrupted')
            r=m.observe_result(None,None,event,None,None)
            self.assertFalse(r['complete'])
            self.assertEqual(r['terminal'],state)

    def test_veto_does_not_promote_a_different_action(self):
        f=dict(sx=66,sy=-179,nx=-2,ny=42,gap=131,leftMargin=42,rightMargin=46,
               objectWidth=25, objectHeight=25)
        for label,feat,want in [(m.LABEL,f,m.LABEL),(m.LABEL,dict(f,sy=-40),'hold'),
                                (m.LABEL,dict(f,rightMargin=0),'hold'),(m.LABEL,None,'hold'),
                                ('wrist/down',f,'wrist/down')]:
            v=dict(action=label,reason='predicted_close_coordinate_gain',features=feat)
            m.guard_vote(v)
            self.assertEqual(v['action'],want)

    def test_only_fresh_same_command_can_sustain(self):
        clock=FakeClock()
        start=pair(m.LABEL,99.98,1)
        for key,val,expected in [('activeCommandId','measure','continue'),('activeCommandId','other','cancel'),
                                 ('activeAcknowledgedAt',99.,'cancel'),('action','hold','cancel'),
                                 ('fault',True,'cancel')]:
            clock.now=100.
            observed=dict(pair(m.LABEL,100.1,2),activeCommandId='measure',activeAcknowledgedAt=100.05)
            observed[key]=val
            c=m.PoweredElbowControl(lambda:observed,.69,.69,clock=clock.monotonic)
            check=c.feedback(m.LABEL,99.,[],admitted_pair=start)
            clock.now=100.2
            self.assertEqual(check(dict(commandId='measure'),100.05),expected)
            clock.now=101.
            self.assertEqual(check(dict(commandId='measure'),100.05),'cancel')

    def test_timeout_is_preserved_including_within_outer_limit(self):
        for ms in [540,541,550,551]:
            report=m.timing(receipt(ms),21)
            self.assertEqual(report['normal'],ms==540)
            self.assertEqual(report['terminalWithin550Ms'],ms<=550)
            self.assertTrue(report['offWithin550Ms'])
        for key,val in [('at',1.54),('activeCommandId','stale'),('decision','cancel')]:
            event=receipt()
            event['motionFeedback'][0][key]=val
            self.assertFalse(m.timing(event,21)['normal'])

    def test_reject_truncated_reversed_or_foreign_outputs(self):
        for index,edit in [(0,dict(pwm=-10)), (1,dict(actionOrdinal=1)),
                           (10,dict(atMs=639)),(15,dict(motor=4))]:
            event=receipt()
            event['action']['outputLog']['entries'][index].update(edit)
            with self.assertRaises(ValueError):
                m.timing(event,21)
        with self.assertRaises(ValueError):
            m.timing(receipt(),22)

    def test_post_off_requires_new_context_and_unique_frames(self):
        clock=FakeClock()
        p=plan()
        c=m.PoweredElbowCatalog(p,p['profiles'])
        for late in [False,True]:
            clock.now=100.
            def last():
                t=clock.now
                return dict(pair('hold',t,t),features=dict.fromkeys(m.FIELDS,1.),
                            candidateVerifiedOffAt=99. if late else 100.)
            ctrl=m.PoweredElbowControl(last,.69,.69,clock=clock.monotonic)
            report=m.after_off(ctrl,lambda:(229.,clock.now),receipt(),lambda *_:None,c,sleep=clock.sleep)
            self.assertEqual(report['complete'],not late)
