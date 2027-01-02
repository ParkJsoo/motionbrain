"""실제 V2 영상 선택·정지 경로, 가상 시계와 모의 드라이버 기록."""
import json
import threading
import unittest
from unittest.mock import Mock, patch

from learning.action_execution import V2_CLOSE_PREFIX, V2_RAMP_PREFIX
from learning.action_journal import digest
from learning.dual_view_capture import effective_vote, response_vote, verified_close_receipt
from learning.dual_view_policy import VisualControl, run_actions
from learning.table_grip import REGRIP, OPEN, CLOSE, stable
from learning.table_regrip import BUDGET, UP, DOWN, RegripPolicy, regrip_profiles
from tests.test_action_execution import FakeClock
from tests.test_dual_view_policy import pair
from tests.test_relative_response_policy import artifact
from tests.test_table_grip import opened, held, plan, menu, simulated_bracket


def unbalanced():
    return dict(opened(), sx=26, nx=-7.3, leftMargin=25, rightMargin=41, contourDistances=[28,41])


def partial():
    return dict(held(), sx=-14, sy=99, nx=-7.1, ny=-20, gap=71, distalDepth=[117]*3,
                leftMargin=-11, rightMargin=7, contourDistances=[2,12], sideOverlapDepth=[117]*3)


def separating():
    return dict(partial(), gap=94, nx=-8.3, leftMargin=-2, rightMargin=12,
                contourDistances=[5,24], sy=94, sx=-8, ny=-12, distalDepth=[112]*3,
                sideOverlapDepth=[112]*3)


def regrip():
    p = plan()
    c = dict(p['tableGrip'], action=REGRIP, priorBoot='7'*32, closeId=V2_CLOSE_PREFIX+'1'*24,
             historySha256='2'*64, maintenanceSha256='3'*64, openReference=unbalanced(),
             closedReference=partial(), brakeReference=dict(partial(),gap=91,contourDistances=[4,23]))
    return dict(p, tableGrip=c, profiles=regrip_profiles(), maxActions=BUDGET)


def controller(p):
    model = artifact()
    model['centeringBandPx'] = 5.71
    model['closeGoals'] = [dict(point=[.4,.3,-.05,.14], source='open', profile='observed_deep')]
    model['heldGoals'] = [dict(point=[0,.44,0,0], source='held', gap=60)]
    for label, delta in [(CLOSE, -74), (OPEN, 74)]:
        model['responses'][label].update(delta=[0,0,0,0,delta], progressChannels=[4])
    for label, y in [(UP,-20),(DOWN,20)]:
        model['responses'][label].update(delta=[y/4,y,1,y/2,0], progressChannels=[1,3])
    model['responses']['shoulder/down'].update(delta=[-2,12,0,.92,-.5], progressChannels=[1])
    policy = RegripPolicy(model, approach_evaluation='close_coordinates')
    policy.configure(p)
    return policy


class RegripTest(unittest.TestCase):
    def setUp(self):
        self.p = regrip()
        self.boot = self.p['controllerBootId']
        self.policy = controller(self.p)
        self.menu = menu(self.p)
        self.clock = FakeClock()
        self.frames, self.rows, self.events, self.dissent = [], [], {}, {}
        self.cursor = 5

    def test_reject_other_profiles_and_old_close_id(self):
        self.assertEqual(self.menu.menu(None, 214.5), [OPEN])
        self.assertFalse(self.menu.menu(None, 215.1))
        for change in (dict(maxActions=7), dict(profiles={**self.p['profiles'],'base/left':{}}),
                       dict(controllerBootId='7'*32)):
            with self.assertRaises(ValueError):
                menu(dict(self.p, **change))
        with self.assertRaises(ValueError):
            self.menu.request(CLOSE,214.5,self.boot,V2_CLOSE_PREFIX+'2'*24)
        self.assertEqual(self.menu.command_id(CLOSE,'2'*32),V2_RAMP_PREFIX+'2'*24)

    def test_alignment_and_braking_derived_from_settled_response(self):
        self.assertEqual(self.policy.decide(partial(),eligible=[OPEN])['action'],OPEN)
        self.assertEqual(self.policy.decide(unbalanced(),eligible=[OPEN])['action'],'hold')
        self.assertEqual(self.policy.decide(unbalanced(),eligible=[CLOSE])['action'],'hold')
        self.assertEqual(self.policy.decide(unbalanced(),eligible=[UP,DOWN,CLOSE])['action'],UP)
        self.assertEqual(self.policy.decide(dict(opened(),contourDistances=[12,34]),eligible=[CLOSE])['action'],'hold')
        active = dict(label=CLOSE,startFeatures=opened())
        vote = self.policy.decide(dict(opened(),gap=80,contourDistances=[9,11]),active_action=active)
        self.assertEqual(vote['motionDecision'],'planned_stop')
        vote = self.policy.decide(dict(opened(),gap=84),active_action=active)
        self.assertNotIn('motionDecision',vote)
        self.assertFalse(self.policy._held(partial()))

    def test_inflight_pair_remains_motion_evidence_when_off_arrives(self):
        cid = V2_RAMP_PREFIX+'f'*24
        active = dict(commandId=cid,after=1.,action=dict(label=CLOSE,startFeatures=opened()))
        close = dict(receipt=dict(commandId=cid),after=2.)
        with patch.object(self.policy,'observe',side_effect=[held(),opened()]):
            for reversed_motion in (False,True):
                v = response_vote(self.policy,None,None,1.9,active,close)
                self.assertIsNone(v['closeCommandId'])
                frame = dict(pair(v['action'],2.,1),**v,decidedAt=2.)
                effective_vote(frame,{},.69,.69,stops=self.events,sequence_v2=True)
                self.assertEqual(frame['unsafeMotionCommandId'],cid if reversed_motion else None)
        self.assertEqual(response_vote(self.policy,None,None,1.9,None,close)['reason'],'await_post_close_pair')

    def test_open_checks_stationary_object_and_both_jaws(self):
        active = dict(label=OPEN,startFeatures=partial())
        self.assertEqual(self.policy.decide(dict(partial(),nx=-8.46,gap=70,leftMargin=-12),
                                           active_action=active)['action'],'hold')
        f = separating()
        self.assertEqual(self.policy.decide(f,active_action=active)['action'],OPEN)
        for change in (dict(nearBox=[127,99,48,70]), dict(nearBox=None), dict(bothVisible=False),
                       dict(sideBox=[1,1,10,20]), dict(nx=-10.2), dict(gap=88),
                       dict(gap=98,contourDistances=[2,30]), dict(gap=98,leftMargin=-6),
                       dict(sx=-14,sy=100,distalDepth=[118]*3)):
            vote = self.policy.decide(dict(f,**change),active_action=active)
            self.assertEqual(vote['action'],'hold')
            self.assertNotIn('motionDecision',vote)
        self.assertEqual(self.policy.decide(f,eligible=[OPEN])['action'],'hold')
        for label in (UP,DOWN,CLOSE):
            self.assertEqual(self.policy.decide(f,active_action=dict(active,label=label))['action'],'hold')

    def test_partial_release_needs_new_stable_observations_and_room(self):
        f = separating()
        event = dict(bootId='8'*32,commandId='seq-v2-'+'9'*32,lastFeatures=f)
        self.p['tableGrip']['interruptedRelease'] = event
        self.policy = controller(self.p)
        self.menu = menu(self.p)
        self.assertEqual(self.policy.decide(f,eligible=[OPEN])['reason'],'partial_release')
        for change in (dict(gap=115),dict(gap=87),dict(sideOverlapDepth=None),
                       dict(sx=-14,sy=100,distalDepth=[118]*3,sideOverlapDepth=[118]*3),
                       dict(nearBox=[120,99,48,70]),dict(contourDistances=[2,24])):
            self.assertEqual(self.policy.decide(dict(f,**change),eligible=[OPEN])['action'],'hold')
        self.assertEqual(self.run_path([f,opened()],early=True),'table_released_close_locked')
        self.assertEqual(len(self.rows),1)

    def test_release_overlap_and_reentry_window(self):
        a,b = [dict(partial(),sideOverlapDepth=[x]*3) for x in (115,119)]
        votes = [self.policy.decide(f,eligible=[OPEN]) for f in (a,b)]
        self.assertEqual([v['action'] for v in votes],[OPEN,OPEN])
        self.assertFalse(stable(a,b,votes[0]['reason']))
        start = dict(unbalanced(),sx=6,sy=28,ny=8,nx=-5.2,distalDepth=[48]*3)
        for f in (dict(start,sx=-20),dict(start,nx=-6.2)):
            self.assertEqual(self.policy.decide(f,eligible=[DOWN,CLOSE])['action'],'hold')
            vote = self.policy.decide(f,active_action=dict(label=DOWN,startFeatures=start))
            self.assertEqual(vote['reason'],'adjustment_motion_unverified')

    def test_post_release_checks_both_edges_between_new_observations(self):
        prior = dict(label=OPEN,commandId='id',start=partial(),releaseOutputVerified=True)
        pairs = [dict(action=UP,reason='realign_with_wrist',
                      features=dict(unbalanced(),nearBox=[x,99,48,70])) for x in (122,126)]
        self.assertEqual(self.menu.transition(prior,pairs),'release_unverified')

    def test_partial_release_timer_allows_new_alignment_then_close(self):
        f = separating()
        self.p['tableGrip']['interruptedRelease'] = dict(
            bootId='8'*32,commandId='seq-v2-'+'9'*32,lastFeatures=f)
        self.policy = controller(self.p)
        self.menu = menu(self.p)
        self.assertEqual(self.run_path([f,opened(),held()]),'grasp_candidate')
        self.assertEqual([row['actionLabel'] for row in self.rows],[OPEN,CLOSE])

    def test_cancelled_open_needs_exact_maintenance_and_no_intervening_manual_motion(self):
        history = self.enterContext(patch('learning.table_regrip._manual_history',return_value=[]))
        self.run_path([partial(),opened(),held()])
        close = self.rows[-1]
        old, new = '8'*32, '6'*32
        event = dict(bootId=old,commandId='seq-v2-'+'a'*32,lastFeatures=separating())
        c = self.p['tableGrip']
        request = dict(c['release']['command'],bootId=old,commandId=event['commandId'])
        rec = dict(state='cancelled',ordinal=1,outputOff=True,commandId=event['commandId'])
        cancelled = dict(commandId=event['commandId'],cancelConfirmed=True,action=dict(request=request,record=rec))
        rows = [dict(phase='known_terminal',result=x) for x in (close,cancelled)]
        terminal = dict(rec,taskSuccess=None,visuallySettled=None)
        proof = dict(commandCount=2,snapshotSha256=digest(rows),executionAuthorized=False,
                     cancelledHistory={old:dict(terminalRecord=terminal)})
        c.update(closeId=close['commandId'],priorBoot=self.boot,interruptedRelease=event,
                 maintenanceSha256=digest(proof),historySha256=digest(rows))
        journal = Mock(lock=threading.RLock())
        journal.records.return_value = rows
        journal.connection.execute.return_value.fetchall.return_value = [
            (new,digest(proof),json.dumps(proof)),(old,'',''),(self.boot,'','')]
        catalog = menu(dict(self.p,controllerBootId=new))
        catalog.check_parent(journal,new,5)
        history.return_value = [dict(commandCount=1)]
        with self.assertRaisesRegex(ValueError,'manual_output_after_close'):
            catalog.check_parent(journal,new,5)
        history.return_value = []
        event['commandId'] = 'seq-v2-'+'b'*32
        with self.assertRaisesRegex(ValueError,'unverified_interrupted_release'):
            catalog.check_parent(journal,new,5)

    def test_restart_binds_close_and_maintenance(self):
        history = self.enterContext(patch('learning.table_regrip._manual_history',return_value=[]))
        self.run_path([partial(),opened(),held()])
        row = self.rows[-1]
        bind = self.p['tableGrip']
        bind.update(closeId=row['commandId'],priorBoot=self.boot)
        journal = Mock(lock=threading.RLock())
        journal.records.return_value = [dict(phase='known_terminal',result=row)]
        bind['historySha256'] = digest(journal.records())
        proof = dict(commandCount=1,snapshotSha256=bind['historySha256'],executionAuthorized=False)
        bind['maintenanceSha256'] = digest(proof)
        new = '6'*32
        records = [(new,digest(proof),json.dumps(proof)),(self.boot,'','')]
        journal.connection.execute.return_value.fetchall.return_value = records
        catalog = menu(dict(self.p,controllerBootId=new))
        catalog.check_parent(journal,new,5)
        history.return_value = [dict(commandCount=1)]
        with self.assertRaisesRegex(ValueError, 'manual_output_after_close'):
            catalog.check_parent(journal,new,5)
        history.return_value = []
        for boot,cursor in [(self.boot,5),(new,6)]:
            with self.assertRaises(ValueError):
                catalog.check_parent(journal,boot,cursor)
        records[-1] = ('5'*32,'','')
        with self.assertRaises(ValueError):
            catalog.check_parent(journal,new,5)
        records[-1] = (self.boot,'','')
        journal.records.return_value.append(dict(phase='not_sent'))
        with self.assertRaises(ValueError):
            catalog.check_parent(journal,new,5)

    def publish(self,f,active=None,cid=None,ack=None):
        self.clock.sleep(.1)
        receipt = None
        if self.rows and self.rows[-1]['actionLabel'] == CLOSE:
            receipt = verified_close_receipt(self.boot,self.rows[-1])
        vote = self.policy.decide(f,eligible=self.labels,active_action=active,close_receipt=receipt,
                                  alignment_history=self.history)
        simulated_bracket(vote)
        frame = dict(pair(vote['action'],self.clock.now,len(self.frames)),**vote,
                     activeCommandId=cid,activeAcknowledgedAt=ack,decidedAt=self.clock.now,
                     closeCommandId=receipt and receipt['commandId'],candidateVerifiedOffAt=self.boundary)
        effective_vote(frame,self.dissent,.69,.69,stops=self.events,sequence_v2=True)
        if self.frames:
            frame['previousPair'] = self.frames[-1]
        self.frames.append(frame)

    def after(self,labels,boundary,*,alignment_history=None):
        self.history = alignment_history
        self.labels,self.boundary = labels,boundary
        for _ in range(2):
            self.publish(self.path[len(self.rows)])

    def propose(self,request):
        self.assertIn(request['motor'],(1,2,3,4) if self.menu.depth else (1,2,3))

    def confirm(self,cid,*,confirmed_request,dispatch_guard,motion_feedback,**kwargs):
        req = confirmed_request
        dispatch_guard(req)
        self.clock.sleep(.03)
        ack = self.clock.now
        label = self.frames[-1]['action']
        start = self.frames[-1]['features']
        active = dict(label=label,startFeatures=start)
        self.assertEqual(motion_feedback(req,ack),'continue')
        if req['motor']==4:
            active = self.active_context
        index = len(self.rows)+1
        timer = label == OPEN and not self.early
        if timer:
            for i in range(13):
                self.publish(dict(start,gap=start['gap']+i*(119-start['gap'])/12), active, cid, ack)
                self.assertEqual(motion_feedback(req,ack),'continue')
            self.clock.sleep(.1)
        else:
            target = opened() if label == OPEN else self.path[index]
            if label == UP and start == target:
                # 이격 중 제동했으나 정지 후 원위치로 돌아온 경우
                target = dict(start, sx=start['sx']-5, sy=start['sy']-7, ny=start['ny']-4,
                              distalDepth=[d-7 for d in start['distalDepth']])
            self.publish(target,active,cid,ack)
            if label == 'shoulder/down' and self.menu.timings[label].get('tableOnset') and target == start:
                self.assertEqual(motion_feedback(req,ack),'continue')
                self.publish(target,active,cid,ack)
                self.clock.sleep(.156)
                self.assertEqual(motion_feedback(req,ack),'continue')
                self.clock.sleep(.075)
            self.assertEqual(motion_feedback(req,ack),'planned_stop')
        start_ms = 2000*index
        elapsed = 1397 if timer else 100
        rec = {k:v for k,v in req.items() if k != 'pwm'}
        rec.update(ordinal=index, requestedPwm=req['pwm'], startedAtMs=start_ms, endedAtMs=start_ms+elapsed,
                   elapsedMs=elapsed, overrunMs=0, state='completed', targetReached=False, outputOff=True,
                   reason='duration_elapsed' if timer else 'planned_stop')
        speeds = list(range(10,151,10))+[153] if timer else [10 if req['pwm']>0 else -10]
        writes = [dict(atMs=start_ms+(i+1)*50,motor=req['motor'],pwm=speed,reason='driver_write')
                  for i,speed in enumerate(speeds)]
        writes.extend(dict(atMs=start_ms+elapsed,motor=i,pwm=0,reason='forced_off')
                      for i in ([1] if timer else [])+[1,2,3,4,5])
        for w in writes:
            self.cursor += 1
            w.update(sequence=self.cursor,actionOrdinal=index)
        action = dict(request=req,record=rec,outputLog=dict(entries=writes,dropped=0,bootId=self.boot,
                      evidence='driver_write'),startHostBounds=dict(clockId='clock',latest=ack),
                      outputOffHostBounds=dict(clockId='clock',latest=self.clock.now),
                      outputSequenceBounds=dict(first=writes[0]['sequence'],last=self.cursor))
        result = dict(commandId=cid,executionState='known_terminal',action=action,automaticRetry=False)
        if not timer:
            result.update(plannedStopAttempted=True,plannedStopConfirmed=True)
        return result

    def run_path(self,path,early=False):
        self.path,self.early = path,early
        control = VisualControl(lambda:self.frames[-1],.69,.69,clock=self.clock.monotonic)
        return run_actions(control,self.menu,self,self.boot,lambda:(self.angles[len(self.rows)] if self.menu.depth else 214.5,self.clock.now),self.p['maxActions'],
                           self.rows.append,sleep=self.clock.sleep,on_off_pose=self.after,on_active=self.active if self.menu.depth else lambda *a:None)

    def released_start(self):
        f = dict(unbalanced(), sx=36, sy=36, gap=142, ny=32, nx=-6.84, distalDepth=[58]*3,
                 edgeOverlapDepth=None, leftMargin=28, rightMargin=44, contourDistances=[33,44])
        c = self.p['tableGrip']
        c['completedRelease'] = dict(commandId='seq-v2-'+'4'*32,start=partial(),settled=f)
        self.p.update(maxActions=BUDGET-1,profiles=regrip_profiles(released=True))
        self.menu = menu(self.p)
        self.policy = controller(self.p)
        return f

    def resume_path(self):
        from learning.table_regrip import RegripCatalog
        ref = self.released_start()
        middle = dict(ref, sx=24, sy=22, ny=27, nx=-6.4, distalDepth=[42]*3)
        f = dict(middle, sx=19, sy=13, ny=23, nx=-6, distalDepth=[34]*3)
        self.p['tableGrip']['alignmentPath'] = [
            dict(commandId='seq-v2-'+str(i)*32, label=UP, start=a, settled=b)
            for i,(a,b) in enumerate(((ref,middle),(middle,f)), 2)]
        self.policy = controller(self.p)
        self.menu = RegripCatalog(self.p, policy=self.policy)
        return f

    def test_shared_budget_crosses_top_and_rechecks_center_before_close(self):
        f = self.resume_path()
        near = dict(f, sx=9, sy=1, ny=18, nx=-5.3, distalDepth=[22]*3)
        above = dict(near, sx=1, sy=-11, ny=13, nx=-5, distalDepth=[10]*3)
        entering = dict(above,sx=7,sy=19,ny=21,nx=-4.6,distalDepth=[40]*3)
        target = dict(opened(),gap=142,ny=30)
        self.assertEqual(self.run_path([f,near,above,entering,target,held()]),'grasp_candidate')
        self.assertEqual([r['actionLabel'] for r in self.rows],[UP,UP,DOWN,DOWN,CLOSE])

    def test_same_pose_shifts_action_with_remaining_depth_and_measured_drift(self):
        f = self.resume_path()
        labels = self.menu.menu(None,214.5)
        pose = dict(f, sx=7, nx=-5)
        self.assertEqual(self.policy.decide(pose,eligible=labels)['action'],DOWN)
        self.assertEqual(self.policy.decide(dict(pose,sx=8),eligible=labels)['action'],UP)
        high = dict(pose,sy=-32,distalDepth=[-23]*3)
        self.assertEqual(self.policy.decide(high,eligible=labels)['action'],UP)
        for change in (dict(bothVisible=False),dict(gap=137),dict(distalDepth=None),
                       dict(leftMargin=4),dict(sy=-36,distalDepth=[-15]*3)):
            self.assertEqual(self.policy.decide(dict(pose,**change),eligible=labels)['action'],'hold')
        self.assertEqual(self.policy.decide(f,eligible=[DOWN,CLOSE])['action'],'hold')
        self.assertEqual(self.policy.decide(dict(opened(),nx=-5,gap=142),eligible=[CLOSE])['action'],'hold')

    def test_resumed_path_refuses_changed_stationary_pose_and_cycle(self):
        from learning.regrip_path import route_error
        f = self.resume_path()
        vote = self.policy.decide(f,eligible=[UP,DOWN,CLOSE])
        self.assertIsNone(self.menu.transition(None,[vote,vote]))
        moved = dict(vote,features=dict(f,nearBox=[133,95,44,70]))
        self.assertEqual(self.menu.transition(None,[moved,moved]),'alignment_pose_changed')
        wrong = dict(vote,action=DOWN)
        self.assertEqual(self.menu.transition(None,[wrong,wrong]),'alignment_choice_changed')
        self.assertEqual(route_error([(UP,f)],dict(f,sx=15,distalDepth=[10]*3),.25),
                         'withdrawal_without_room_gain')
        raised = dict(f,sx=3,sy=-9,ny=14,distalDepth=[12]*3)
        self.assertEqual(route_error([(DOWN,raised),(UP,f)],raised,.25),'alignment_cycle_without_gain')
        self.assertEqual(route_error([(DOWN,raised)],dict(f,sx=28),.25),'elbow_excursion_exceeded')
        self.assertEqual(self.run_path([f,f]),'withdrawal_without_room_gain')
        self.assertEqual(len(self.rows),1)

    def test_prior_output_chain_checks_ids_cursor_profile_and_termination(self):
        from learning.regrip_path import check_outputs
        f = self.resume_path()
        raised = dict(f, sx=4, sy=-7, ny=13, nx=-5.3, distalDepth=[14]*3)
        target = dict(opened(),gap=142,ny=29)
        self.assertEqual(self.run_path([f,raised,target,held()]), 'grasp_candidate')
        rows = [dict(phase='known_terminal',request=dict(action=a['action']['request']),result=a)
                for a in self.rows[:2]]
        for row in rows:
            row['result']['action']['record']['ordinal'] += 1
        path = [dict(label=a['actionLabel'],commandId=a['commandId']) for a in self.rows[:2]]
        def check(cursor):
            return check_outputs(path,[{},*rows],self.p['profiles'],self.boot,cursor)
        cursor = self.rows[1]['action']['outputSequenceBounds']['last']
        self.assertEqual(check(cursor),([{}],5))
        with self.assertRaises(ValueError):
            check(cursor-1)
        for altered,change in ((rows[0],dict(phase='outcome_unknown')),
                               (path[0],dict(commandId=path[1]['commandId'])),
                               (rows[0]['result'],dict(plannedStopConfirmed=False)),
                               (rows[1]['result'],dict(cancelAttempted=True)),
                               (rows[1]['result']['action']['record'],dict(ordinal=4))):
            with patch.dict(altered,change), self.assertRaises(ValueError):
                check(cursor)

    def test_large_elbow_drift_does_not_spend_the_last_action_blindly(self):
        f = self.resume_path()
        middle = dict(f,sx=7.5,sy=-1,ny=17,nx=-5.6,distalDepth=[18]*3)
        above = dict(f,sx=2,sy=-10,ny=13,nx=-5.1,distalDepth=[10]*3)
        # 실측 이격 두 건 뒤 과거 M3 변화량을 대입한 반례. 실제 새 궤적은 아니다.
        wide = dict(f,sx=23,sy=21,ny=22,nx=-4.4,distalDepth=[43]*3)
        self.assertEqual(self.run_path([f,middle,above,wide]),'alignment_cycle_without_gain')
        self.assertEqual([a['actionLabel'] for a in self.rows],[UP,UP,DOWN])

    def test_new_elbow_cost_changes_choice_in_camera_and_parent(self):
        from learning.regrip_path import motion_samples
        from learning.dual_view_capture import publish_candidates, _read_context
        import multiprocessing
        f = self.resume_path()
        start = dict(f,sx=-4,sy=-18,ny=9,nx=-5.2,distalDepth=[3]*3)
        landed = dict(f,sx=6,sy=-2,ny=15,nx=-4.9,distalDepth=[19]*3)
        labels = [UP,DOWN,CLOSE]
        self.assertEqual(self.policy.decide(landed,eligible=labels)['action'],DOWN)
        history = self.menu.history+[(DOWN,start)]
        box = multiprocessing.Array('c',8192)
        publish_candidates(box,'session',self.boot,labels,1.,alignment_history=motion_samples(history))
        with patch.object(self.policy,'observe',return_value=landed):
            v = response_vote(self.policy,None,None,2.,None,None,
                              candidates=_read_context(box,'session',self.boot))
        self.assertEqual(v['action'],UP)
        prior = dict(alignmentHistory=history,label=DOWN,start=start,commandId='id',
                     adjustments={UP:0,DOWN:1})
        self.assertIsNone(self.menu.transition(prior,[v,v]))
        old = self.policy.decide(landed,eligible=labels)
        self.assertEqual(self.menu.transition(prior,[old,old]),'alignment_choice_changed')

    def test_wrist_gain_uses_the_elbow_slope_measured_before_withdrawal(self):
        f = self.resume_path()
        a = dict(f,sx=3,sy=1,ny=13,nx=-5.2,distalDepth=[22]*3)
        b = dict(f,sx=14,sy=29,ny=24,nx=-4.9,distalDepth=[50]*3)
        c = dict(f,sx=7,sy=9,ny=15,nx=-4.9,distalDepth=[30]*3)
        self.assertEqual(self.run_path([f,a,b,c]),'withdrawal_without_room_gain')
        self.assertEqual([r['actionLabel'] for r in self.rows],[UP,DOWN,UP])

    def test_cycle_blocked_in_both_directions_and_across_restart(self):
        from learning.regrip_path import checked_history
        f = dict(self.resume_path(),nx=-5.3)
        above = dict(f,sx=3,sy=-4,ny=13,nx=-5.3,distalDepth=[17]*3)
        self.assertEqual(self.run_path([f,above,f]),'alignment_cycle_without_gain')
        self.assertEqual([r['actionLabel'] for r in self.rows],[UP,DOWN])
        with self.assertRaisesRegex(ValueError,'alignment_cycle_without_gain'):
            checked_history([dict(label=DOWN,start=above,settled=f),
                             dict(label=UP,start=f,settled=above)],.25)

    def test_path_requires_verified_step_and_release(self):
        self.resume_path()
        c = self.p['tableGrip']
        for path in (None, c['alignmentPath'][1:], c['alignmentPath']*3,
                     [dict(c['alignmentPath'][0],label=DOWN)]):
            with self.assertRaises(ValueError):
                controller(dict(self.p,tableGrip=dict(c,alignmentPath=path)))
        del c['completedRelease']
        with self.assertRaises(ValueError):
            controller(dict(self.p,profiles=regrip_profiles(),maxActions=BUDGET))

    def active(self, request, vote, at):
        from learning.dual_view_capture import publish_active_context, _read_context
        import multiprocessing
        if request:
            mailbox = multiprocessing.Array('c',8192)
            publish_active_context(mailbox,'depth',self.boot,request,vote,at)
            self.active_context = _read_context(mailbox,'depth',self.boot)['action']

    def depth_start(self):
        from learning.table_depth import depth_profile
        from tools.run_dual_view_policy import live_catalog
        ref = self.released_start()
        f = dict(ref, sx=20, sy=15, ny=23, nx=-3.4, distalDepth=[36]*3,
                 contourDistances=[37,43])
        c = self.p['tableGrip']
        c['alignmentPath'] = [dict(commandId='seq-v2-'+'2'*32,label=UP,start=ref,settled=f)]
        b = dict(f, sx=22,sy=28,ny=22,nx=-4,distalDepth=[49]*3)
        c['depthRoute'] = dict(releaseBoot='8'*32, releaseCursor=46, maintenanceSha256='9'*64,
                               samples=[dict(source='sample',before=[f,f],after=[b,b])])
        self.p['profiles']['shoulder/down'] = depth_profile()
        self.p['maxActions'] = 9
        self.policy = controller(self.p)
        self.menu = live_catalog(self.p,self.p['profiles'],policy=self.policy)
        return f

    def resume_descent(self):
        from learning.autonomous_output import SERVO_PREFIX
        from tools.run_dual_view_policy import live_catalog
        f = self.depth_start()
        a = dict(f,sx=22,sy=33,ny=22,nx=-4.3,distalDepth=[54]*3)
        c = self.p['tableGrip']
        c['shoulderDeg'] = 212.95
        c['depthRoute']['settledDescent'] = dict(source=SERVO_PREFIX+'a'*24,
                                                   before=[f,f],after=[a,a])
        self.policy = controller(self.p)
        self.menu = live_catalog(self.p,self.p['profiles'],policy=self.policy)
        return a

    def test_legacy_and_full_scale_depth_plans_do_not_share_command_ids(self):
        from learning.table_depth import depth_profile
        from tools.run_dual_view_policy import live_catalog
        self.resume_descent()
        label = 'shoulder/down'
        step = self.p['tableGrip']['depthRoute']['settledDescent']
        for speed, percent, wrong in [(255, 60, 204), (204, 75, 255)]:
            self.p['profiles'][label] = depth_profile(speed=speed)
            step['source'] = f'auto-m4-{speed}-d3e970a1' + 'a'*24
            catalog = live_catalog(self.p, self.p['profiles'], policy=self.policy)
            req = catalog.request(label, 214.45, self.boot, step['source'])
            self.assertEqual(req['percent'], percent)
            self.assertEqual(catalog.review()[label]['plannedPwmMagnitude'], 153)
            step['source'] = f'auto-m4-{wrong}-d3e970a1' + 'a'*24
            with self.assertRaisesRegex(ValueError, 'invalid_settled_descent'):
                live_catalog(self.p, self.p['profiles'], policy=self.policy)

    def test_settled_descent_recovers_center_before_descending_and_closing(self):
        a = self.resume_descent()
        self.assertAlmostEqual(self.menu.descent_limits[1], .9)
        labels = self.menu.menu(None,212.95)
        self.assertFalse(self.menu.menu(None,214.45))
        for nx in (-4.3,-4.18,-4.23):
            vote = self.policy.decide(dict(a,nx=nx),eligible=labels)
            self.assertEqual(vote['action'],UP)
            self.assertIsNone(self.menu.transition(None,[vote,vote]))
        b = dict(a,sx=14,sy=20,ny=18,nx=-3.9,distalDepth=[41]*3)
        c = dict(b,sx=5,sy=7,ny=14,nx=-3.4,distalDepth=[28]*3)
        d = dict(c,sx=20,sy=33,ny=21,nx=-1.5,distalDepth=[54]*3)
        e = dict(d,sx=21,sy=44,ny=20,nx=-2,distalDepth=[65]*3)
        goal = dict(opened(),sx=22,nx=-2.5,gap=142)
        self.angles = [212.95]*4+[212.12,211.35,211.35]
        self.assertEqual(self.run_path([a,b,c,d,e,goal,held()]),'grasp_candidate')
        self.assertEqual([r['actionLabel'] for r in self.rows],
                         [UP,UP,DOWN,'shoulder/down','shoulder/down',CLOSE])

    def side_recovery(self):
        from tools.run_dual_view_policy import live_catalog
        a = self.resume_descent()
        b = dict(a,sx=6,sy=0,ny=8,nx=-3.5,distalDepth=[21]*3)
        c = dict(a,sx=30,sy=37,ny=21,nx=-3.4,distalDepth=[61]*3)
        self.p['tableGrip']['depthRoute']['sideRecovery'] = [
            dict(commandId='seq-v2-'+str(i)*32, label=k, before=[x,x], after=[y,y])
            for i,(k,x,y) in enumerate(((UP,a,b),(DOWN,b,c)),1)]
        self.p['maxActions'] = 7
        self.policy = controller(self.p)
        self.menu = live_catalog(self.p,self.p['profiles'],policy=self.policy)
        return c

    def calibrated_start(self):
        from tools.run_dual_view_policy import live_catalog
        old = self.side_recovery()
        route = self.p['tableGrip']['depthRoute']
        route['recoveryRestart'] = dict(priorBoot='6'*32, priorCursor=69, maintenanceSha256='4'*64)
        raw = dict(old, sideBox=[759,649,60,180], gap=147.7, sx=18, nx=-2.4, ny=15)
        route['calibration'] = dict(boot=self.boot, samples=[
            dict(source=str(i)*64, scales=[1.044,1.032], features=dict(raw)) for i in (1,2)])
        self.policy = controller(self.p)
        self.menu = live_catalog(self.p,self.p['profiles'],policy=self.policy)
        return raw

    def onset_start(self):
        from learning.autonomous_output import SERVO_PREFIX
        from learning.table_calibration import calibrated
        from tools.run_dual_view_policy import live_catalog
        raw = self.calibrated_start()
        f = calibrated(self.policy,raw)
        self.enterContext(patch('learning.table_onset.load_anchors', return_value=[]))
        def observation(t, i):
            return dict(pair('shoulder/down',t,i),decidedAt=t+.05,features=dict(f),
                        candidateVerifiedOffAt=.1 if i<=2 else 2.8)
        self.menu.depth['settledOnset'] = dict(commandId=SERVO_PREFIX+'a'*24,
            startDeg=212.95,settledDeg=212.87,images={},before=[observation(.6,1),observation(.8,2)],
            after=[observation(3.,3),observation(3.2,4)])
        self.p['maxActions'] = 2
        self.policy = controller(self.p)
        self.menu = live_catalog(self.p,self.p['profiles'],policy=self.policy)
        return f

    def test_onset_checks_finger_registration_before_dispatch_only(self):
        from PIL import Image
        import numpy as np
        f = self.onset_start()
        label = 'shoulder/down'
        image = np.random.default_rng(38).integers(0,256,(240,320),dtype=np.uint8)
        self.policy.onset_anchors = [image, image.copy()]
        near = Image.fromarray(image)
        shifted = Image.fromarray(np.roll(image,1,axis=1))
        with patch.object(self.policy,'observe',return_value=f):
            self.assertEqual(self.policy.predict(None,near,eligible=[label])['action'],label)
            vote = self.policy.predict(None,shifted,eligible=[label])
            self.assertEqual((vote['action'],vote['reason']),('hold','onset_finger_mismatch'))
            active = dict(label=label,startFeatures=f,descentLimits=self.policy.descent_limits)
            self.assertEqual(self.policy.predict(None,shifted,active_action=active)['reason'],'visual_continue')

    def test_onset_requires_settled_evidence_and_only_one_new_descent(self):
        f = self.onset_start()
        step = self.menu.depth['settledOnset']
        self.assertEqual(self.menu.menu(None,212.87),['shoulder/down'])
        prior = dict(label='shoulder/down',lastTarget=212.125,
                     alignmentHistory=self.menu.history+[('shoulder/down',f)])
        self.assertEqual(self.menu.menu(prior,212.1),[CLOSE])
        self.assertEqual(self.policy.decide(f,eligible=list(self.p['profiles']),
                                            alignment_history=prior['alignmentHistory'])['action'],'hold')
        for obj,change in [(step,dict(settledDeg=211.5)),(step,dict(before=step['before']*2)),
                           (step['after'][1],dict(nearFrameId=step['after'][0]['nearFrameId'])),
                           (step['before'][0],dict(activeCommandId='other')),
                           (step['after'][1],dict(frameId=step['before'][0]['frameId'])),
                           (step['after'][0],dict(nearFrameId=step['before'][1]['nearFrameId'])),
                           (step['after'][1]['features'],dict(sy=41,distalDepth=[65]*3)),
                           (step['before'][0]['features'],dict(nx=-2.1)),
                           (self.p,dict(maxActions=7))]:
            with self.subTest(change=list(change)), patch.dict(obj,change), self.assertRaises(ValueError):
                controller(self.p)

    def test_onset_does_not_mask_height_changes_with_wrist_landmark(self):
        from learning.table_onset import still
        f = self.onset_start()
        first = dict(f,pinkBottom=168)
        last = dict(first,nearBox=[124,99,48,66],objectHeight=66/1.044,
                    rawNear=dict(f['rawNear'],objectHeight=66))
        self.assertTrue(stable(first,last,'realign_with_wrist'))
        self.assertFalse(still(first,last))

    def test_onset_requires_angle_and_visual_gain_before_closing(self):
        from learning.table_calibration import calibrated
        f = self.onset_start()
        goal = calibrated(self.policy,dict(opened(),sideBox=f['sideBox'],gap=147.7,nx=-2.9))
        end = calibrated(self.policy,dict(held(),sideBox=f['sideBox'],gap=62.5))
        self.angles = [212.95,212.12,212.12]
        self.assertEqual(self.run_path([f,goal,end]),'grasp_candidate')
        self.assertEqual([r['actionLabel'] for r in self.rows],['shoulder/down',CLOSE])

    def test_onset_no_angle_progress_still_collects_two_off_pairs(self):
        f = self.onset_start()
        self.angles = [212.95,212.87]
        self.assertEqual(self.run_path([f,f]),'shoulder_progress_unverified')
        self.assertEqual(len(self.rows),1)
        self.assertEqual(self.labels,[])
        self.assertTrue(all(x['action']=='hold' and x['candidateVerifiedOffAt']==self.boundary
                            for x in self.frames[-2:]))

    def test_onset_checks_confirmed_parent_and_post_settle_times(self):
        from learning.table_onset import verified_parent
        self.onset_start()
        cid = self.menu.depth['settledOnset']['commandId']
        req = self.menu.request('shoulder/down',212.95,self.boot,cid)
        rec = dict(req,ordinal=1,startedAtMs=1000,endedAtMs=1441,elapsedMs=441,overrunMs=0,
                   state='completed',targetReached=False,outputOff=True,reason='planned_stop')
        rec['requestedPwm'] = rec.pop('pwm')
        writes = [dict(atMs=1050,motor=4,pwm=-10,sequence=6,reason='driver_write')]
        writes += [dict(atMs=1441,motor=m,pwm=0,sequence=6+m,reason='forced_off') for m in range(1,6)]
        action = dict(request=req,record=rec,outputLog=dict(entries=writes),
                      startHostBounds=dict(clockId='clock',earliest=1.,latest=1.1),
                      outputOffHostBounds=dict(clockId='clock',latest=1.6),
                      outputSequenceBounds=dict(first=6,last=11))
        receipt = dict(status=200,json=dict(shoulderAngle=dict(motorDefaultSpeed=255,angleDeg=212.95)))
        evidence = dict(verified=True,schemaVersion='motionbrain.m4_preflight.v1',request=req,
                        fullStatusReceipt=receipt,collectionStatusReceipt=receipt)
        result = dict(action=action,commandId=cid,executionState='known_terminal',plannedStopConfirmed=True,
                      plannedStopAttempted=True,automaticRetry=False,m4PreflightEvidence=evidence)
        row = dict(commandId=cid,phase='known_terminal',request=dict(action=req),result=result)
        def check(cursor=11):
            return verified_parent(self.menu,[row],self.boot,cursor)
        self.assertEqual(check(),([],5))
        with patch.dict(receipt['json']['shoulderAngle'], motorDefaultSpeed=204), self.assertRaises(ValueError):
            check()
        with self.assertRaises(ValueError):
            check(12)
        for obj,change in [(result,dict(cancelAttempted=True)),(rec,dict(targetReached=True)),
                           (row,dict(phase='not_sent')),(result,dict(plannedStopConfirmed=False)),
                           (self.menu.depth['settledOnset']['before'][1],dict(decidedAt=1.05)),
                           (action['outputOffHostBounds'],dict(latest=1.81)),(writes[-1],dict(pwm=10))]:
            with self.subTest(change=change),patch.dict(obj,change),self.assertRaises(ValueError):
                check()

    def test_onset_review_requires_two_quiet_pairs_by_350ms_and_stop_reserve(self):
        f = self.onset_start()
        label = 'shoulder/down'
        timing = self.menu.timings[label]
        self.assertEqual((timing['nearReviewMs'],timing['quietReviewMs']),(350,430))
        start = dict(pair(label,99.8,1),features=f)
        def live(t,i):
            return dict(pair(label,t,i),modelAction=label,reason='visual_continue',features=f,
                        motionDecision='continue',activeCommandId='id',activeAcknowledgedAt=100.,
                        lastUnsafeHold=0.,decidedAt=t+.04)
        for delay,late,changed,expected in ((97,False,False,430),(130,False,False,400),
                                           (97,True,False,350),(97,False,True,350)):
            first = live(100.02,2)
            sample = dict(live(100.25,3),previousPair=first,decidedAt=100.351 if late else 100.344)
            if changed:
                first['features'] = dict(f,nearBox=[131,99,48,70])
            self.clock.now = 100-delay/1000
            trace = []
            control = VisualControl(lambda:sample,.69,.69,clock=self.clock.monotonic)
            check = control.feedback(label,99.,trace,admitted_pair=start,sequence_v2=True,
                                     near_review_ms=350,shoulder_timing=timing)
            self.clock.now = 100.356
            request = dict(commandId='id')
            if expected>350:
                self.assertEqual(check(request,100.),'continue')
                self.assertAlmostEqual(trace[-1]['shoulderReviewBy'],100+expected/1000)
                self.clock.now = 100+expected/1000+.001
            self.assertEqual(check(request,100.),'planned_stop')

    def test_recalibration_requires_two_consistent_views_on_verified_restart(self):
        self.calibrated_start()
        route = self.menu.depth
        cal = route['calibration']
        a,b = cal['samples']
        for record, change in [(cal,dict(boot='0'*32)), (b,dict(source=a['source'])),
                               (a,dict(scales=[1.02,1.05])), (b,dict(scales=[1.051]*2)),
                               (b['features'],dict(sideBox=[759,652,60,180])),
                               (a['features'],dict(nx=-4.3)), (a['features'],dict(gap=149)),
                               (b['features'],dict(bothVisible=False))]:
            with self.subTest(change=change), patch.dict(record,change), self.assertRaises(ValueError):
                controller(self.p)
        del route['recoveryRestart']
        with self.assertRaisesRegex(ValueError,'calibration_requires_restart'):
            controller(self.p)

    def test_recalibration_keeps_clearance_and_fixed_scale(self):
        raw = self.calibrated_start()
        from learning.table_calibration import calibrated
        with patch('learning.table_grip.TableGripPolicy.observe',return_value=raw):
            start = self.policy.observe(None,None)
        self.assertAlmostEqual(start['gap'],147.7/1.044)
        self.assertEqual(start['rawNear']['gap'],147.7)
        self.assertEqual(self.menu.menu(None,212.95), ['shoulder/down'])
        self.assertEqual(self.menu.depth['sideRecovery'][-1]['after'][-1]['sx'],30)
        for change in (dict(nx=-4.3),dict(leftMargin=12),dict(gap=149),dict(sideBox=[760,640,60,180]),
                       dict(sx=21),dict(contourDistances=[32,42.3])):
            f = calibrated(self.policy,dict(raw,**change))
            vote = self.policy.decide(f,eligible=list(self.p['profiles']))
            self.assertEqual(vote['action'],'hold')
        active = dict(label='shoulder/down',startFeatures=start,descentLimits=self.policy.descent_limits)
        self.assertEqual(self.policy.decide(start,active_action=active)['motionDecision'],'continue')
        self.assertEqual(self.policy.decide(calibrated(self.policy,dict(raw,gap=149)),
                                           active_action=active)['action'],'hold')

    def test_recalibration_cannot_mask_reverse_motion_or_ambiguous_grip(self):
        from learning.table_calibration import calibrated
        from learning.visual_servo import descent_cost
        raw = self.calibrated_start()
        a = calibrated(self.policy,raw)
        b = calibrated(self.policy,dict(raw,ny=12.92))
        self.assertFalse(stable(a,b,'realign_with_wrist'))
        active = dict(label='shoulder/down',startFeatures=a,descentLimits=self.policy.descent_limits)
        self.assertEqual(self.policy.decide(b,active_action=active)['reason'],'depth_motion_unverified')
        with self.assertRaisesRegex(ValueError,'unverified_descent_response'):
            descent_cost(a,dict(b,sy=45,distalDepth=[69]*3))
        for changes in (dict(gap=67.5),dict(gap=62,contourDistances=[4.16,2])):
            self.assertFalse(self.policy._held(calibrated(self.policy,dict(held(),**changes))))

    def test_recalibrated_close_checks_raw_gap_reversal(self):
        from learning.table_calibration import calibrated
        raw = self.calibrated_start()
        f = dict(opened(),sideBox=raw['sideBox'],gap=147.7,nx=-2.9)
        start = calibrated(self.policy,f)
        for gap,reason in [(130,'visual_continue'),(132.08,'grip_motion_unverified')]:
            observed = calibrated(self.policy,dict(f,gap=gap))
            self.assertEqual(self.policy._moving(start,observed,label=CLOSE)['reason'],reason)

    def test_recalibration_runs_descent_then_checks_close_in_new_scene(self):
        from learning.table_calibration import calibrated
        raw = self.calibrated_start()
        goal = dict(opened(),sideBox=raw['sideBox'],gap=147.7,nx=-2.9)
        end = dict(held(),sideBox=raw['sideBox'],gap=62.5)
        self.angles = [212.95,212.12,212.12]
        self.assertEqual(self.run_path([calibrated(self.policy,x) for x in (raw,goal,end)]),'grasp_candidate')
        self.assertEqual([r['actionLabel'] for r in self.rows],['shoulder/down',CLOSE])

    def test_finger_registration_refines_translation_at_fixed_scale(self):
        import cv2
        import numpy as np
        from learning.table_calibration import _peak_offset, _registered_score, finger_scales
        self.assertEqual(_peak_offset([1.,1.,0.],1),0.)
        self.assertEqual(_peak_offset([2.,1.,0.],0),0.)
        self.assertAlmostEqual(_peak_offset([0.,3.,2.],1),.25)
        rng = np.random.default_rng(37)
        reference = cv2.GaussianBlur(rng.integers(0,256,(240,320),dtype=np.uint8),(7,7),1.2)
        def translate(dx,dy):
            matrix = np.array([[1.,0.,dx],[0.,1.,dy]])
            return cv2.warpAffine(reference,matrix,(320,240),borderMode=cv2.BORDER_REPLICATE)

        moved = translate(.33,1.25)
        area, patch = moved[:140,12:127], reference[:120,32:107]
        score = cv2.minMaxLoc(cv2.matchTemplate(area,patch,cv2.TM_CCOEFF_NORMED))[1]
        self.assertLess(score,.98)
        self.assertGreaterEqual(_registered_score(area,patch,1.,20,1),.98)
        self.assertTrue(all(abs(s-1) <= .01 for s in finger_scales(reference,moved)))
        for other in (translate(12.,1.),translate(0.,7.),translate(10.4,1.),translate(0.,5.4)):
            with self.assertRaisesRegex(ValueError,'finger_match_unverified'):
                finger_scales(reference,other)
        moved[25:60,210:270] = 0
        with self.assertRaisesRegex(ValueError,'finger_match_unverified'):
            finger_scales(reference,moved)

    def test_registered_fingers_are_fixed_to_both_verified_raw_sources(self):
        import hashlib
        import cv2
        import numpy as np
        from learning.table_calibration import verify_registered_fingers
        ref = np.random.default_rng(37).integers(0,256,(240,320),dtype=np.uint8)
        def source(img):
            data = cv2.imencode('.png',img)[1].tobytes()
            return dict(source=hashlib.sha256(data).hexdigest(),scales=[1.,1.]), data

        second = ref.copy()
        second[150:] = 0
        a, b = source(ref), source(second)
        def check(x,y,frame):
            return verify_registered_fingers(ref,[x[0],y[0]],[x[1],y[1]],frame)

        self.assertGreaterEqual(check(a,b,second),.999)
        with self.assertRaisesRegex(ValueError,'invalid_finger_sources'):
            check(a,a,ref)
        with self.assertRaisesRegex(ValueError,'finger_source_changed'):
            check(a,(b[0],a[1]),ref)
        with self.assertRaisesRegex(ValueError,'finger_scale_changed'):
            check(a,(dict(b[0],scales=[1.,1.02]),b[1]),ref)
        for x in (32,205):
            shifted = second.copy()
            shifted[:120,x:x+75] ^= 8
            with self.assertRaisesRegex(ValueError,'registered_finger_moved'):
                check(a,source(shifted),ref)
            with self.assertRaises(ValueError):
                check(a,b,shifted)

    def test_finger_scale_is_independent_of_object(self):
        import numpy as np
        from learning.table_calibration import finger_scales
        frame = np.random.default_rng(37).integers(0,256,(240,320),dtype=np.uint8)
        shifted = frame.copy()
        shifted[:,115:200] = 0
        self.assertEqual(finger_scales(frame,shifted),[1.,1.])
        shifted[:120,:110] = 0
        with self.assertRaisesRegex(ValueError,'finger_match_unverified'):
            finger_scales(frame,shifted)

    def test_recovery_withdraws_then_descends_without_another_elbow(self):
        ref = self.side_recovery()
        ref['pinkBottom'] = 168
        a = dict(ref,nx=-4.45)
        self.assertEqual(self.menu.menu(None,212.95), [UP])
        b = dict(a,sx=23,sy=24,ny=15,nx=-3.1,distalDepth=[48]*3)
        c = dict(b,sx=24,sy=36,ny=19,nx=-3.4,distalDepth=[60]*3)
        goal = dict(opened(),sx=25,nx=-3.8,gap=142)
        self.angles = [212.95,212.95,212.12,211.35,211.35]
        self.assertEqual(self.run_path([a,b,c,goal,held()]),'grasp_candidate')
        self.assertEqual([r['actionLabel'] for r in self.rows],[UP,'shoulder/down','shoulder/down',CLOSE])

    def test_first_withdrawal_uses_both_settled_edges_without_relaxing_close(self):
        ref = self.side_recovery()
        ref.update(pinkBottom=168, contourDistances=[35,43])
        first = dict(ref, nx=-4.22)
        last = dict(ref, nx=-4.45)
        votes = [self.policy.decide(f, eligible=[UP]) for f in (first,last)]
        self.assertEqual([v['action'] for v in votes], [UP,UP])
        self.assertIsNone(self.menu.transition(None, votes))
        self.assertEqual(votes[-1]['features']['nx'], -4.45)
        for change in (dict(nx=-5.5), dict(pinkBottom=171), dict(leftMargin=11),
                       dict(bothVisible=False), dict(contourDistances=[33,44]),
                       dict(distalDepth=[64]*3), dict(nearBox=[127,99,48,70])):
            with self.subTest(change=change):
                self.assertEqual(self.policy.decide(dict(last,**change),eligible=[UP])['action'],'hold')
        settled = self.menu.depth['sideRecovery'][-1]['after']
        settled[0] = dict(ref, nx=-2.4)
        self.assertEqual(self.policy.decide(last,eligible=[UP])['action'],'hold')
        settled[0] = ref
        with patch.object(self.policy, 'center_band', 4.4):
            self.assertEqual(self.policy.decide(last,eligible=[UP])['action'],'hold')
        history = self.menu.history+[(UP,last)]
        for f in (dict(last,sx=20,sy=24,ny=15,distalDepth=[48]*3),
                  dict(opened(),sx=25,nx=-4.45,gap=142,pinkBottom=168)):
            vote = self.policy.decide(f,eligible=['shoulder/down',CLOSE],alignment_history=history)
            self.assertEqual(vote['action'],'hold')
        del ref['pinkBottom']
        self.assertEqual(self.policy.decide(dict(ref,nx=-4.45),eligible=[UP])['action'],'hold')

    def test_recovery_rechecks_progress_after_off_center_withdrawal(self):
        ref = self.side_recovery()
        ref['pinkBottom'] = 168
        a = dict(ref,nx=-4.45)
        self.angles = [212.95]*2
        self.assertEqual(self.run_path([a,a]),'adjustment_progress_unverified')
        self.assertEqual([r['actionLabel'] for r in self.rows],[UP])

    def test_observation_matches_first_regrip_menu_and_alignment_samples(self):
        from tools.run_dual_view_policy import publish_observation_pose
        from learning.regrip_path import motion_samples
        publish = Mock()
        publish_observation_pose(self.menu, 214.5, 1., publish)
        publish.assert_called_once_with([OPEN], 1.)
        a = self.side_recovery()
        self.assertIn('shoulder/down', self.menu.eligible_at(212.95))
        publish_observation_pose(self.menu, 212.95, 2., publish)
        publish.assert_called_with([UP], 2., alignment_history=motion_samples(self.menu.history))
        args, kwargs = publish.call_args
        self.assertEqual(self.policy.decide(a, eligible=args[0], **kwargs)['action'], UP)
        publish_observation_pose(self.menu, 214.5, 3., publish)
        self.assertEqual(publish.call_args.args, ([], 3.))

    def test_recovery_checks_full_digest_before_tracing_actual_outputs(self):
        import hashlib
        from learning.action_execution import BoundedActionExecutor
        from tests.test_m3_sequence_maintenance import proposal
        self.side_recovery()
        boot = self.menu.boot
        request = proposal(7, bootId=boot, motor=2, pwm=178)
        cid = request['action']['commandId']
        result = BoundedActionExecutor._result(cid, 'not_sent', 'ValueError')
        fingerprint = hashlib.sha256(json.dumps(request['action'], sort_keys=True).encode()).hexdigest()
        rows = [dict(phase='known_terminal') for _ in range(20)]
        journal = Mock(lock=threading.RLock())
        journal.records.return_value = rows
        self.menu.contract['historySha256'] = digest(rows)
        rows.append(dict(phase='not_sent', commandId=cid, request=request,
                         result=result, fingerprint=fingerprint))
        manual = self.enterContext(patch('learning.table_regrip._manual_history', return_value=[]))
        trace = self.enterContext(patch('learning.table_regrip.check_outputs', side_effect=StopIteration))
        with self.assertRaisesRegex(ValueError, 'unverified_regrip_history'):
            self.menu.check_parent(journal, boot, 27)
        self.menu.contract['historySha256'] = digest(rows)
        with self.assertRaises(StopIteration):
            self.menu.check_parent(journal, boot, 27)
        self.assertEqual(trace.call_args.args[1], rows[:-1])
        self.assertEqual(len(rows), 21)
        manual.return_value = [dict(commandCount=20)]
        with self.assertRaisesRegex(ValueError, 'manual_output_after_close'):
            self.menu.check_parent(journal, boot, 27)
        result['dispatchAttempted'] = True
        self.menu.contract['historySha256'] = digest(rows)
        with self.assertRaisesRegex(ValueError, 'v2_unsent_unverified'):
            self.menu.check_parent(journal, boot, 27)
        trace.assert_called_once()

    def test_wrist_comparison_tracks_color_edge_without_changing_closing_geometry(self):
        from PIL import Image
        from learning.table_grip import pink_bottom
        a = self.side_recovery()
        def measure(height, bottom):
            image = Image.new('RGB', (320,240), (150,150,150))
            image.paste((225,130,155), (127,104,176,bottom))
            box = [127,104,49,height]
            return dict(a, nearBox=box, objectHeight=height, pinkBottom=pink_bottom(image,box))
        first, last = measure(60,168), measure(56,168)
        self.assertEqual(first['pinkBottom'],168)
        self.assertEqual(last['pinkBottom'],168)
        self.assertTrue(stable(first,last,'realign_with_wrist'))
        self.assertFalse(stable(first,last,'table_close_trial'))
        self.assertEqual(last['nearBox'],[127,104,49,56])
        self.menu.reference = self.policy.recovery_reference = first
        votes = [self.policy.decide(f,eligible=[UP]) for f in (first,last)]
        self.assertEqual([p['action'] for p in votes],[UP,UP])
        self.assertIsNone(self.menu.transition(None,votes))
        for changed in (measure(60,165), dict(last,nearBox=[130,104,49,56]),
                        dict(last,sideBox=[763,640,60,180]),dict(last,nx=last['nx']+3),
                        {k:v for k,v in last.items() if k!='pinkBottom'}):
            self.assertFalse(stable(first,changed,'realign_with_wrist'))
        moved = self.policy.decide(measure(60,165),eligible=[UP])
        self.assertEqual(moved['action'],'hold')
        self.assertIsNotNone(self.menu.transition(None,[votes[0],moved]))

    def test_recovery_restart_binds_unsent_to_previous_boot_and_full_new_proof(self):
        import hashlib
        from learning.action_execution import BoundedActionExecutor
        from learning.m3_sequence_maintenance import POWERED_IDLE
        from tests.test_m3_sequence_maintenance import evidence, proposal
        self.side_recovery()
        old, boot = '3'*32, self.menu.boot
        rows = [dict(phase='known_terminal') for _ in range(20)]
        for i in (7,8):
            request = proposal(i,bootId=old,motor=2,pwm=178)
            cid = request['action']['commandId']
            rows.append(dict(phase='not_sent',commandId=cid,request=request,
                             result=BoundedActionExecutor._result(cid,'not_sent','ValueError'),
                             fingerprint=hashlib.sha256(json.dumps(request['action'],sort_keys=True).encode()).hexdigest()))
        initial, after = evidence(boot), evidence(boot)
        for group in (initial,after):
            for key in ('initialStatus','outputStatus'):
                group[key]['shoulderAngle']['angleDeg'] = 212.87
                if group is after:
                    group[key]['uptimeMs'] += 200
        owners = dict(leases=dict(schemaVersion='motionbrain.manual_control_leases.v1',bootId=boot,
                                  motors=[dict(motor=i,active=False) for i in range(1,6)]),
                      sequence=dict(messageType='sequence_status',state='IDLE',faultLatched=False,
                                    sensorBlocked=False,baseAngleActive=False,
                                    sequence=dict(state='IDLE',totalCount=0,remainingMs=0)))
        proof = dict(schemaVersion=POWERED_IDLE,commandCount=len(rows),snapshotSha256=digest(rows),
                     executionAuthorized=False,motorDisconnected=False,devicesConnected=True,
                     originalOutcomeChanged=False,trainingEligible=False,expectedBoot=boot,attended=True,
                     initialIdle=initial,after=after,owners=owners,inspectionSeconds=.8)
        step = dict(priorBoot=old,priorCursor=69,maintenanceSha256=digest(proof))
        self.menu.depth['recoveryRestart'] = step
        self.menu.contract['historySha256'] = digest(rows)
        controller(self.p)
        journal = Mock(lock=threading.RLock())
        journal.records.return_value = rows
        db = journal.connection.execute.return_value
        db.fetchone.return_value = None
        records = [(boot,digest(proof),json.dumps(proof)),(old,self.menu.depth['maintenanceSha256'],'{}')]
        db.fetchall.return_value = records
        self.enterContext(patch('learning.table_regrip._manual_history',return_value=[]))
        trace = self.enterContext(patch('learning.table_regrip.check_outputs',side_effect=StopIteration))
        with self.assertRaises(StopIteration):
            self.menu.check_parent(journal,boot,5)
        self.assertEqual(trace.call_args.args[1],rows[:-2])
        self.assertEqual(trace.call_args.args[3:],(old,69))
        with self.assertRaisesRegex(ValueError,'depth_restart_changed'):
            self.menu.check_parent(journal,boot,69)
        with patch.dict(step,priorBoot=boot), self.assertRaisesRegex(ValueError,'invalid_recovery_restart'):
            controller(self.p)
        with patch.dict(self.menu.contract,shoulderDeg=213.5), self.assertRaisesRegex(ValueError,'recovery_restart_changed'):
            self.menu.check_parent(journal,boot,5)
        db.fetchone.return_value = (1,)
        with self.assertRaisesRegex(ValueError,'recovery_setup_withdrawn'):
            self.menu.check_parent(journal,boot,5)
        db.fetchone.return_value = None
        db.fetchall.return_value = records[:1]
        with self.assertRaisesRegex(ValueError,'recovery_restart_changed'):
            self.menu.check_parent(journal,boot,5)
        rows.pop()
        self.menu.contract['historySha256'] = digest(rows)
        with self.assertRaisesRegex(ValueError,'depth_restart_history_changed'):
            self.menu.check_parent(journal,boot,5)
        trace.assert_called_once()

    def test_pink_bottom_needs_a_shared_visible_edge(self):
        from PIL import Image
        from learning.table_grip import pink_bottom
        image = Image.new('RGB', (320,240), (180,150,150))
        box = [127,104,49,60]
        self.assertIsNone(pink_bottom(image,box))
        image.paste((225,130,155), (127,104,152,163))
        image.paste((225,130,155), (152,104,176,168))
        self.assertIsNone(pink_bottom(image,box))
        self.assertIsNone(pink_bottom(image,[127,180,49,58]))

    def test_recovery_stops_with_no_room_or_unverified_pose(self):
        a = self.side_recovery()
        changed = self.policy.decide(dict(a,sx=25),eligible=[UP])
        self.assertEqual(changed['action'],'hold')
        self.assertEqual(self.menu.transition(None,[changed,changed]),'depth_start_changed')
        path = self.menu.depth['sideRecovery']
        for step,change in [(path[0],dict(label=DOWN)),(path[1],dict(before=[a,a])),
                            (path[1],dict(after=[a,dict(a,sx=27)])),
                            (path[1],dict(after=[dict(a,sx=28)]*2))]:
            with patch.dict(step,change), self.assertRaises(ValueError):
                controller(self.p)
        b = dict(a,sx=26,sy=25,ny=16,nx=-3.8,distalDepth=[49]*3)
        c = dict(b,sx=20,sy=14,ny=11,distalDepth=[38]*3)
        self.angles = [212.95]*3
        self.assertEqual(self.run_path([a,b,c]),'hold_or_uncommissioned')
        self.assertEqual(self.frames[-1]['reason'],'depth_clearance_exhausted')
        self.assertEqual([r['actionLabel'] for r in self.rows],[UP,UP])
        self.assertFalse({UP,DOWN}.intersection(self.labels))
        from learning.regrip_path import check_outputs
        rows = [dict(phase='known_terminal',request=dict(action=a['action']['request']),result=a)
                for a in self.rows]
        steps = [dict(commandId=r['commandId'],label=UP) for r in self.rows]
        def verify():
            return check_outputs(steps,[{},*rows],self.p['profiles'],self.boot,self.cursor,first_ordinal=1)
        self.assertEqual(verify(),([{}],5))
        for obj,change in ((steps[0],dict(label=DOWN)),(rows[0]['result'],dict(automaticRetry=True)),
                           (rows[1]['result']['action']['record'],dict(ordinal=3))):
            with patch.dict(obj,change), self.assertRaises(ValueError):
                verify()

    def test_depth_elbow_brakes_on_fresh_feedback_before_large_displacement(self):
        from learning.dual_view_policy import _VisualStep
        a = self.resume_descent()
        label = DOWN
        before = dict(pair(label,99.92,1),reason='realign_with_elbow',features=a)
        active = dict(pair(label,100.21,2),modelAction=label,reason='visual_continue',
                      motionDecision='continue',activeCommandId='id',activeAcknowledgedAt=100.,
                      features=a,lastUnsafeHold=0.)
        request = dict(kind='pulse',commandId='id')
        for current, expected in ((active,'planned_stop'),(before,'cancel'),
                                  (dict(active,lastUnsafeHold=100.1),'cancel')):
            self.clock.now = 99.95
            control = VisualControl(lambda:current,.69,.69,clock=self.clock.monotonic)
            step = _VisualStep(control,self.menu,lambda:None,None,on_off_pose=None,on_active=None,
                               gripper_gate=None,side_stop=None,sync_dispatch=False,overlap_pose_with_capture=False,
                               refresh_expired_dispatch=False,terminal_pick=False,close_id=None)
            step.label, step.boundary, step.previous = label,99.,None
            with patch.object(step,'_check_admission',return_value=(before,before)):
                step.guard(None,request)
            if expected == 'planned_stop':
                self.clock.now = 100.46
                self.assertEqual(step.during(request,100.),'continue')
            self.clock.now = 100.471
            self.assertEqual(step.during(request,100.),expected)

    def test_settled_descent_rejects_scene_changes_and_keeps_overshoot_limit(self):
        a = self.resume_descent()
        vote = self.policy.decide(dict(a,sx=16),eligible=self.menu.menu(None,212.95))
        self.assertEqual(self.menu.transition(None,[vote,vote]),'depth_start_changed')
        prior = dict(label='shoulder/down',lastTarget=212.125)
        self.assertEqual(self.menu.menu(prior,211.70),[])
        step = self.p['tableGrip']['depthRoute']['settledDescent']
        for change in (dict(source='missing'),dict(after=[a]),dict(before=[a,a]),
                       dict(after=[a,dict(a,nearBox=[105,99,48,70])])):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.p['tableGrip']['depthRoute']['settledDescent'] = dict(step,**change)
                controller(self.p)

    def test_resumed_descent_requires_exact_last_output_and_continuous_boot_history(self):
        from learning.table_depth import resume_descent
        self.resume_descent()
        old = '6'*32
        cid = self.menu.depth['settledDescent']['source']
        req = self.menu.request('shoulder/down',214.45,old,cid)
        row = dict(phase='known_terminal',request=dict(action=req))
        record = dict(req,ordinal=1,startedAtMs=1000,endedAtMs=1610,elapsedMs=610,overrunMs=0,
                      state='completed',targetReached=False,outputOff=True,reason='planned_stop')
        record['requestedPwm'] = record.pop('pwm')
        writes = [dict(atMs=1050,motor=4,pwm=-10,sequence=6,reason='driver_write')]
        writes += [dict(atMs=1600,motor=m,pwm=0,sequence=6+m,reason='forced_off') for m in range(1,6)]
        action = dict(request=req,record=record,outputLog=dict(entries=writes),
                      startHostBounds=dict(clockId='clock',latest=1.),
                      outputOffHostBounds=dict(clockId='clock',latest=1.7),
                      outputSequenceBounds=dict(first=6,last=11))
        evidence = dict(verified=True,schemaVersion='motionbrain.m4_preflight.v1',request=req,
                        fullStatusReceipt=dict(status=200,json=dict(shoulderAngle=dict(motorDefaultSpeed=255))))
        row['result'] = dict(action=action,commandId=cid,plannedStopConfirmed=True,
                             plannedStopAttempted=True,automaticRetry=False,m4PreflightEvidence=evidence)
        def saved(boot,angle,rows):
            proof = dict(commandCount=len(rows),snapshotSha256=digest(rows),
                         after=dict(capability=dict(bootId=boot),
                                    outputStatus=dict(shoulderAngle=dict(angleDeg=angle))))
            return boot,digest(proof),json.dumps(proof)
        cur = saved(self.boot,212.95,[row])
        middle = saved('5'*32,212.95,[row])
        past = saved(old,214.45,[])
        self.assertEqual(resume_descent(self.menu,[row],[cur,middle,past]),([],[]))
        for bad in ([cur,middle],[cur,saved('5'*32,212.95,[]),past],
                    [cur,saved('5'*32,214.45,[row]),past],[cur,saved(old,215.,[])]):
            with self.assertRaises(ValueError):
                resume_descent(self.menu,[row],bad)
        writes[-1]['pwm'] = 10
        with self.assertRaises(ValueError):
            resume_descent(self.menu,[row],[saved(self.boot,212.95,[row]),past])

    def test_reentry_stops_at_first_review_even_when_quiet(self):
        from learning.dual_view_policy import _VisualStep
        self.resume_descent()
        label = 'shoulder/down'
        before = dict(pair(label,99.92,1),reason='shoulder_reentry',features=self.menu.reference)
        active = dict(pair(label,100.08,2),modelAction=label,reason='visual_continue',
                      motionDecision='continue',activeCommandId='id',activeAcknowledgedAt=100.,
                      features=self.menu.reference,lastUnsafeHold=0.)
        sample = dict(active,**pair(label,100.21,3),previousPair=active,decidedAt=100.3)
        request = dict(kind='shoulder',commandId='id')
        for current, expected in ((sample,'planned_stop'),(before,'cancel'),
                                  (dict(sample,lastUnsafeHold=100.1),'cancel'),
                                  (dict(sample,activeCommandId='other'),'cancel')):
            self.clock.now = 99.95
            control = VisualControl(lambda:current,.69,.69,clock=self.clock.monotonic)
            step = _VisualStep(control,self.menu,lambda:None,None,on_off_pose=None,on_active=None,
                               gripper_gate=None,side_stop=None,sync_dispatch=False,overlap_pose_with_capture=False,
                               refresh_expired_dispatch=False,terminal_pick=False,close_id=None)
            step.label, step.boundary, step.previous = label,99.,None
            with patch.object(step,'_check_admission',return_value=(before,before)):
                step.guard(None,request)
            if expected == 'planned_stop':
                self.clock.now = 100.34
                self.assertEqual(step.during(request,100.),'continue')
                self.assertAlmostEqual(step.feedback_wakeup(),100.35)
            self.clock.now = 100.351
            self.assertEqual(step.during(request,100.),expected)

    def test_depth_shoulder_updates_target_and_reaches_close(self):
        f = self.depth_start()
        self.angles = [214.45,213.6,212.64,211.8,211.8]
        a = dict(f,sx=21,sy=28,ny=22,nx=-3.6,distalDepth=[49]*3)
        b = dict(a,sx=22,sy=40,ny=21,nx=-3.8,distalDepth=[61]*3)
        goal = dict(opened(),sx=23,gap=142)
        self.assertEqual(self.run_path([f,a,b,goal,held()]),'grasp_candidate')
        self.assertEqual([r['actionLabel'] for r in self.rows],['shoulder/down']*3+[CLOSE])
        self.assertEqual([r['action']['request']['targetDegrees'] for r in self.rows],
                         [213.625,212.75,211.875,0])
        self.assertTrue(self.rows[-1]['commandId'].startswith(V2_RAMP_PREFIX))

    def test_depth_compensates_then_returns_to_shoulder(self):
        f = self.depth_start()
        a = dict(f,sx=22,sy=28,ny=22,nx=-4.1,distalDepth=[49]*3)
        b = dict(a,sx=12,sy=15,ny=17,nx=-3.6,distalDepth=[36]*3)
        c = dict(b,sx=4,sy=3,ny=12,nx=-3.1,distalDepth=[24]*3)
        d = dict(c,sx=18,sy=28,ny=21,nx=-1,distalDepth=[49]*3)
        goal = dict(opened(),gap=142,nx=-2,ny=20)
        self.angles = [214.45]+[213.6]*4+[212.65]*2
        self.assertEqual(self.run_path([f,a,b,c,d,goal,held()]),'grasp_candidate')
        self.assertEqual([r['actionLabel'] for r in self.rows],
                         ['shoulder/down',UP,UP,DOWN,'shoulder/down',CLOSE])

    def test_depth_preserves_observed_margin_loss_across_other_joints(self):
        f = self.depth_start()
        a = dict(f,sx=22,sy=28,ny=22,nx=-4.1,distalDepth=[49]*3,leftMargin=15)
        b = dict(a,sx=12,sy=15,ny=17,nx=-3.6,distalDepth=[36]*3)
        c = dict(b,sx=4,sy=3,ny=12,nx=-3.1,distalDepth=[24]*3)
        d = dict(c,sx=18,sy=28,ny=21,nx=-1,distalDepth=[49]*3)
        self.angles = [214.45]+[213.6]*4
        self.assertEqual(self.run_path([f,a,b,c,d]),'depth_clearance_exhausted')
        self.assertEqual([r['actionLabel'] for r in self.rows],['shoulder/down',UP,UP,DOWN])

    def test_depth_never_starts_a_second_withdrawal(self):
        f = self.depth_start()
        a = dict(f,sx=22,sy=28,ny=22,nx=-4.1,distalDepth=[49]*3)
        b = dict(a,sx=12,sy=15,ny=17,nx=-1.5,distalDepth=[36]*3)
        c = dict(b,sx=14,sy=28,ny=17,nx=-4.2,distalDepth=[49]*3)
        self.angles = [214.45,213.6,213.6,212.65]
        self.run_path([f,a,b,c])
        self.assertEqual([r['actionLabel'] for r in self.rows],['shoulder/down',UP,'shoulder/down'])
        self.assertFalse({UP,DOWN}.intersection(self.labels))

    def test_depth_restart_requires_intact_maintenance_and_empty_new_boot(self):
        from learning.table_depth import restart
        from learning.m3_sequence_maintenance import SCHEMA
        from tests.test_m3_sequence_maintenance import evidence, BOOT
        rows = [dict(commandId='old')]
        proof = dict(commandCount=1,snapshotSha256=digest(rows),executionAuthorized=False,
                     motorDisconnected=True,devicesConnected=True,schemaVersion=SCHEMA,
                     originalOutcomeChanged=False,trainingEligible=False,after=evidence())
        route = dict(maintenanceSha256=digest(proof),releaseBoot='old',releaseCursor=35)
        records = [(BOOT,digest(proof),json.dumps(proof))]
        self.assertEqual(restart(route,rows,records,BOOT,5),('old',35))
        for args in (([],records,BOOT,5),(rows,records,BOOT,6),(rows,records,'other',5),
                     (rows,[],BOOT,5),(rows,[(BOOT,digest(proof),'{}')],BOOT,5)):
            with self.assertRaises(ValueError):
                restart(route,*args)

    def test_depth_stalled_angle_blocks_another_step(self):
        f = self.depth_start()
        self.angles = [214.45,214.36]
        after = dict(f,sy=28,ny=22,nx=-3.6,distalDepth=[49]*3)
        self.assertEqual(self.run_path([f,after]),'shoulder_progress_unverified')
        self.assertEqual(len(self.rows),1)

    def test_depth_checks_scene_boot_budget_and_angle(self):
        f = self.depth_start()
        self.assertEqual(self.menu.menu(None,213),[])
        self.assertNotIn(CLOSE,self.menu.menu(None,214.45))
        vote = self.policy.decide(f, eligible=self.menu.menu(None,214.45))
        self.assertEqual(vote['action'],'shoulder/down')
        self.assertIsNone(self.menu.transition(None,[vote,vote]))
        for change in (dict(nearBox=[102,90,44,70]),dict(sx=14),dict(nx=-.2)):
            changed = dict(vote,features=dict(f,**change))
            self.assertEqual(self.menu.transition(None,[changed,changed]),'depth_start_changed')
        self.assertEqual(self.policy.decide(f,eligible=[CLOSE])['action'],'hold')
        for change in (dict(maxActions=10),dict(controllerBootId='8'*32)):
            with self.assertRaises(ValueError):
                controller(dict(self.p,**change))
        self.p['profiles']['shoulder/down']['command']['percent']=80
        with self.assertRaises(ValueError):
            controller(self.p)

    def test_depth_during_requires_active_limits_and_same_direction(self):
        f = self.depth_start()
        active = dict(label='shoulder/down',startFeatures=f)
        self.assertNotIn('motionDecision',self.policy.decide(f,active_action=active))
        active.update(descentLimits=self.menu.descent_limits)
        self.assertEqual(self.policy.decide(f,active_action=active)['motionDecision'],'continue')
        for change in (dict(sy=11),dict(bothVisible=False),dict(leftMargin=4),dict(distalDepth=None)):
            self.assertNotIn('motionDecision',self.policy.decide(dict(f,**change),active_action=active))
        for change in (dict(sy=20),dict(nx=-4.4)):
            self.assertEqual(self.policy.decide(dict(f,**change),active_action=active)['motionDecision'],'planned_stop')

    def test_released_start_only_withdraws_then_reenters_and_closes_once(self):
        f = self.released_start()
        self.assertEqual(self.menu.menu(None,214.5),[UP])
        self.assertNotIn(OPEN,self.menu.profiles)
        for change in (dict(profiles=regrip_profiles()),dict(maxActions=BUDGET)):
            with self.assertRaises(ValueError):
                menu(dict(self.p,**change))
        for label in (OPEN,DOWN,CLOSE):
            self.assertEqual(self.policy.decide(f,eligible=[label])['action'],'hold')
        first = dict(f,sx=22,sy=23,nx=-6,ny=24,distalDepth=[45]*3)
        second = dict(f,sx=9,sy=9,nx=-5,ny=17,distalDepth=[31]*3)
        target = dict(opened(),gap=142,ny=29)
        self.assertEqual(self.run_path([f,first,second,target,held()]),'grasp_candidate')
        self.assertEqual([a['actionLabel'] for a in self.rows],[UP,UP,DOWN,CLOSE])
        self.assertEqual(self.rows[0]['clearanceReviewMs'],500)

    def test_released_start_blocks_changed_scene_and_outward_motion(self):
        f = self.released_start()
        vote = self.policy.decide(f,eligible=[UP])
        self.assertIsNone(self.menu.transition(None,[vote,vote]))
        for change in (dict(nearBox=[127,99,48,70]),dict(nx=-3),dict(sx=30),dict(gap=137)):
            shifted = dict(vote,features=dict(f,**change))
            self.assertEqual(self.menu.transition(None,[vote,shifted]),'released_pose_unverified')
        for change in (dict(sx=39),dict(ny=37),dict(leftMargin=10),dict(gap=136)):
            moving = self.policy.decide(dict(f,**change),active_action=dict(label=UP,startFeatures=f))
            self.assertNotIn('motionDecision',moving)

    def test_released_parent_binds_timer_to_current_boot_and_last_output(self):
        self.enterContext(patch('learning.table_regrip._manual_history',return_value=[]))
        self.run_path([partial(),opened(),held()])
        release, close = self.rows
        old = '7'*32
        close['action']['request']['bootId'] = old
        close['action']['record']['bootId'] = old
        close['action']['outputLog']['bootId'] = old
        rows = [dict(phase='known_terminal',result=x) for x in (close,release)]
        self.released_start()
        c = self.p['tableGrip']
        c['completedRelease']['commandId'] = release['commandId']
        proof = dict(commandCount=1,snapshotSha256=digest(rows[:-1]),executionAuthorized=False)
        c.update(closeId=close['commandId'],maintenanceSha256=digest(proof),historySha256=digest(rows))
        journal = Mock(lock=threading.RLock())
        journal.records.return_value = rows
        journal.connection.execute.return_value.fetchall.return_value = [
            (self.boot,digest(proof),json.dumps(proof)),(old,'','')]
        self.menu.check_parent(journal,self.boot,27)
        for cursor in (5,26,28):
            with self.assertRaises(ValueError):
                self.menu.check_parent(journal,self.boot,cursor)
        c['completedRelease']['commandId'] = 'seq-v2-'+'5'*32
        with self.assertRaises(ValueError):
            self.menu.check_parent(journal,self.boot,27)

    def test_release_checks_new_pair_against_opening_start_without_stacking_tolerance(self):
        f = self.released_start()
        self.assertFalse(stable(dict(f,nearBox=[122,99,48,70]),
                                dict(f,nearBox=[126,99,48,70]),'realign_with_wrist'))
        event = self.menu.released
        event['settled'] = dict(f,nearBox=[126,99,48,70])
        vote = self.policy.decide(dict(f,nearBox=[128,99,48,70]),eligible=[UP])
        self.assertEqual(vote['action'],UP)
        self.assertEqual(self.menu.transition(None,[vote,vote]),'released_pose_unverified')
        event['start'] = dict(event['start'],gap=f['gap']-20)
        vote = self.policy.decide(dict(f,gap=f['gap']-2),eligible=[UP])
        self.assertEqual(self.menu.transition(None,[vote,vote]),'released_pose_unverified')

    def test_open_adjust_reenter_close_then_only_observe(self):
        first = dict(unbalanced(),sx=16,sy=40,ny=14,nx=-6.2,distalDepth=[62]*3)
        second = dict(first,sx=6,sy=28,ny=8,nx=-5.2,distalDepth=[48]*3)
        self.assertEqual(self.run_path([partial(),unbalanced(),first,second,opened(),held()]),'grasp_candidate')
        self.assertEqual([a['actionLabel'] for a in self.rows],[OPEN,UP,UP,DOWN,CLOSE])
        self.assertEqual(self.rows[1]['clearanceReviewMs'],500)

    def test_wrist_review_outside_edge_and_no_progress_stops(self):
        start = dict(unbalanced(),nx=-7.9)
        self.assertEqual(self.run_path([partial(),start,start]),'adjustment_progress_unverified')
        self.assertEqual(self.rows[1]['clearanceReviewMs'],680)
        self.assertEqual(len(self.rows),2)

    def test_open_stop_does_not_permit_reclose(self):
        self.assertEqual(self.run_path([partial(),opened()],early=True),'table_released_close_locked')
        self.assertEqual(len(self.rows),1)

    def test_unchanged_after_open_never_retries(self):
        self.assertEqual(self.run_path([partial(),partial()]),'release_unverified')
        self.assertEqual(len(self.rows),1)

    def test_partial_closure_is_not_a_grasp(self):
        self.assertEqual(self.run_path([partial(),opened(),partial()]),'grasp_unverified')
        self.assertEqual(len(self.rows),2)
