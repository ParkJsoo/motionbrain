"""두 영상과 V2 출력 증거를 분리해서 탁상 지지 파지 한 번을 검증한다."""
import unittest
from unittest.mock import Mock, patch

from PIL import Image

from learning.action_execution import V2_CLOSE_PREFIX
from learning.dual_view_capture import effective_vote, verified_close_receipt
from learning.dual_view_policy import VisualControl, run_actions
from learning.table_grip import CLOSE, OPEN, TableGripPolicy, grip_profile, stable
from tests import test_v2_execution as v2
from tests.test_action_execution import FakeClock, LookupWorkerFixture
from tests.test_dual_view_policy import pair
from tests.test_closed_gripper_perception import near_image, side_image
from tests.test_relative_response_policy import artifact
from tests.test_sequence_approach import scene
from tools.run_dual_view_policy import live_catalog


def opened():
    return dict(scene(sx=20, sy=53, nx=-4, ny=20, gap=134), objectHeight=70, objectWidth=48,
                distalDepth=[77]*3, bothVisible=True, contourDistances=[31., 41.],
                nearBox=[124,99,48,70], edgeOverlapDepth=[61,61,62], sideOverlapDepth=None)


def simulated_bracket(vote):
    """원본을 사용하지 않는 실행기 단위 테스트에만 합성 단면을 주입한다."""
    if vote['reason'] == 'table_close_trial':
        f = vote['features']
        f['sideOverlapDepth'] = f['edgeOverlapDepth']
        profile = dict(widthPx=[10]*3, oneColumnDepthPx=f['edgeOverlapDepth'],
                       twoColumnDepthPx=f['edgeOverlapDepth'], threeColumnDepthPx=f['sideOverlapDepth'],
                       supportedDepthPx=f['sideOverlapDepth'])
        side = dict(twoColumn='in_range', threeColumn='in_range', tipConsistent=True,
                    threeColumnPx=f['sideOverlapDepth'], faceSupported=True, profile=profile)
        near = dict(bracketRows=14, bracketFromObjectTopPx=[0, 13], centered=True, bracketed=True)
        vote['closeEvidence'] = dict(features=dict(f, sideProjectionProfile=profile),
                                     projection=dict(state='two_view_projection', side=side, near=near))


def held():
    return dict(opened(), sx=0, sy=80, nx=0, ny=0, gap=60, distalDepth=[101]*3,
                leftMargin=0, rightMargin=0, contourDistances=[1., 2.],
                edgeOverlapDepth=[95]*3, sideOverlapDepth=[92]*3)


def plan(label=CLOSE, parent=None):
    contract = dict(action=label, openReference=opened(), shoulderDeg=214.5, tableSupported=True,
                    release=grip_profile(OPEN))
    if parent:
        contract.update(closeId=parent)
    return dict(v2.PLAN, tableGrip=contract, profiles={label: grip_profile(label)},
                controllerBootId=v2.BOOT, maxActions=1)


def policy(p):
    model = artifact()
    model['closeGoals'] = [dict(point=[.4,.3,-.05,.14], source='open', profile='observed_deep')]
    model['heldGoals'] = [dict(point=[0,.44,0,0], source='held', gap=60)]
    for label, delta in [(CLOSE, -74), (OPEN, 74)]:
        model['responses'][label].update(delta=[0,0,0,0,delta], progressChannels=[4])
    result = TableGripPolicy(model, approach_evaluation='close_coordinates')
    result.configure(p)
    return result


def menu(p):
    return live_catalog(p, p['profiles'])


class TableGripTest(unittest.TestCase):
    def test_close_must_be_a_separate_bounded_plan(self):
        p = plan()
        for change in [dict(maxActions=2), dict(tableGrip=dict(p['tableGrip'], tableSupported=False)),
                       dict(profiles={OPEN: grip_profile(OPEN), **p['profiles']}),
                       dict(tableGrip=dict(p['tableGrip'], release=None)), dict(jointTiming='other')]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                menu(dict(p, **change))
        with self.assertRaises(ValueError):
            live_catalog(v2.PLAN, p['profiles'])
        self.assertEqual(menu(p).eligible_at(215), [])
        self.assertEqual(menu(p).eligible_at(214.5), [CLOSE])

    def test_close_uses_journal_and_open_needs_exact_parent(self):
        case = v2.SequenceTest()
        self.addCleanup(case.doCleanups)
        case.setUp()
        core = case.core
        core.limits = menu(plan())
        cid = core.limits.command_id(CLOSE, '1'*32)
        req = core.limits.request(CLOSE, 214.5, v2.BOOT, cid)
        core.propose(req)
        result = core.confirm(cid, confirmed_request=req, dispatch_guard=lambda _: None,
                              lookup_worker=LookupWorkerFixture(None),
                              motion_feedback=lambda *_: 'planned_stop', feedback_deadline=lambda: 101.)
        self.assertTrue(result.get('plannedStopConfirmed'), result)
        self.assertEqual(verified_close_receipt(v2.BOOT, result)['commandId'], cid)
        release = menu(plan(OPEN, cid))
        release.check_parent(core.journal, v2.BOOT, 11)
        journal = Mock()
        for phase, sent, boot in [('not_sent', False, v2.BOOT), ('not_sent', True, v2.BOOT),
                                  ('not_sent', False, '8'*32), ('outcome_unknown', False, v2.BOOT)]:
            extra = dict(phase=phase, result=dict(dispatchAttempted=sent), request=dict(action=dict(bootId=boot)))
            journal.records.return_value = core.journal.records()+[extra]
            if phase == 'not_sent' and not sent and boot == v2.BOOT:
                release.check_parent(journal, boot, 11)
            else:
                with self.assertRaises(ValueError):
                    release.check_parent(journal, v2.BOOT, 11)
        for parent, boot, cursor in [(cid, v2.BOOT, 12), (cid, '8'*32, 11),
                                     (V2_CLOSE_PREFIX+'2'*24, v2.BOOT, 11)]:
            with self.assertRaises(ValueError):
                menu(plan(OPEN, parent)).check_parent(core.journal, boot, cursor)

    def test_observation_and_motion(self):
        p = policy(plan())
        self.assertFalse(stable(opened(), dict(opened(), edgeOverlapDepth=[40]*3)))
        self.assertFalse(stable(held(), dict(held(), sideOverlapDepth=[40]*3), 'grasp_candidate'))
        self.assertTrue(stable(held(), dict(held(), sideOverlapDepth=[94]*3), 'grasp_candidate'))
        for change in [dict(nx=9), dict(sx=29), dict(bothVisible=False), dict(sideBox=[766,640,60,180]),
                       dict(distalDepth=None), dict(contourDistances=[11,40]), dict(gap=130),
                       dict(edgeOverlapDepth=None), dict(edgeOverlapDepth=[60,60,68])]:
            self.assertEqual(p.decide(dict(opened(), **change), eligible=[CLOSE])['action'], 'hold')
        active = dict(label=CLOSE, startFeatures=opened())

        def vote(**change):
            return p.decide(dict(opened(), **change), active_action=active)

        self.assertEqual(vote(gap=105)['motionDecision'], 'continue')
        for change in [dict(gap=108), dict(gap=50), dict(nx=-10), dict(bothVisible=False)]:
            self.assertNotIn('motionDecision', vote(**change))
        self.assertEqual(vote(gap=82, contourDistances=[4,16])['motionDecision'], 'planned_stop')
        self.assertEqual(vote(gap=81)['motionDecision'], 'planned_stop')
        self.assertEqual(p.decide(held(), close_receipt={})['reason'], 'grip_context_changed')

    def cycle(self, label, end, *, unsafe=False, missing=False, final=None):
        self.clock = FakeClock()
        self.frames, self.stops, self.rows, self.dissent = [], {}, [], {}
        self.label, self.end = label, end
        self.unsafe, self.missing = unsafe, missing
        p = plan(label, V2_CLOSE_PREFIX+'1'*24 if label == OPEN else None)
        self.policy = policy(p)
        self.latest_delay = 0.

        def latest():
            self.clock.sleep(self.latest_delay)
            return self.frames[-1]
        control = VisualControl(latest, .69, .69, clock=self.clock.monotonic)
        self.checks = []

        def pose():
            if final and self.rows and self.frames[-1].get('closeCommandId'):
                return final()
            return 214.5, self.clock.now

        outcome = run_actions(control, menu(p), self, v2.BOOT, pose, 1, self.rows.append, sleep=self.clock.sleep,
                              on_off_pose=self.after, on_active=lambda *a: None, record_pre_lift=self.checks.append)
        self.assertEqual(len(self.rows), 1)
        return outcome

    def publish(self, f, active=None, cid=None, ack=None):
        self.clock.sleep(.1)
        receipt = None
        if self.rows and self.label == CLOSE:
            receipt = verified_close_receipt(v2.BOOT, self.rows[0])
        vote = self.policy.decide(f, eligible=[self.label], active_action=active, close_receipt=receipt)
        simulated_bracket(vote)
        frame = dict(pair(vote['action'], self.clock.now, len(self.frames)), **vote,
                     activeCommandId=cid, activeAcknowledgedAt=ack, decidedAt=self.clock.now,
                     closeCommandId=receipt and receipt['commandId'], candidateVerifiedOffAt=self.boundary)
        effective_vote(frame, self.dissent, .69, .69, stops=self.stops, sequence_v2=True)
        if self.frames:
            frame['previousPair'] = self.frames[-1]
        self.frames.append(frame)

    def after(self, labels, boundary):
        self.boundary = boundary
        if self.rows:
            self.assertGreaterEqual(boundary, self.rows[0]['action']['outputOffHostBounds']['latest']+.6)
        for i in range(1 if self.rows and self.missing else 2):
            end = self.end[i] if isinstance(self.end, list) else self.end
            self.publish(end if self.rows else opened() if self.label == CLOSE else held())

    def propose(self, request):
        self.assertEqual(request['motor'], 1)
        self.assertEqual(request['pwm'], -153 if self.label == CLOSE else 153)

    def confirm(self, cid, *, confirmed_request, dispatch_guard, motion_feedback, **kwargs):
        req = confirmed_request
        dispatch_guard(req)
        self.clock.sleep(.03)
        ack = self.clock.now
        active = dict(label=self.label, startFeatures=self.frames[-1]['features'])
        self.assertEqual(motion_feedback(req, ack), 'continue')
        self.publish(held() if self.label == CLOSE else opened(), active, cid, ack)
        self.assertEqual(motion_feedback(req, ack), 'planned_stop')
        if self.unsafe:
            self.publish(dict(held(), nx=11), active, cid, ack)
        rec = {k:v for k,v in req.items() if k != 'pwm'}
        rec.update(ordinal=1, requestedPwm=req['pwm'], startedAtMs=1000, endedAtMs=1100, elapsedMs=100,
                   overrunMs=0, state='completed', reason='planned_stop', targetReached=False, outputOff=True)
        writes = [dict(sequence=6, atMs=1050, motor=1, pwm=10 if self.label == OPEN else -10,
                       reason='driver_write', actionOrdinal=1)]
        writes += [dict(sequence=6+i, atMs=1100, motor=i, pwm=0, reason='forced_off', actionOrdinal=1)
                   for i in range(1,6)]
        action = dict(request=req, record=rec, outputLog=dict(entries=writes, dropped=0, bootId=v2.BOOT,
                      evidence='driver_write'), startHostBounds=dict(clockId='clock', latest=ack),
                      outputOffHostBounds=dict(clockId='clock', latest=self.clock.now),
                      outputSequenceBounds=dict(first=6, last=11))
        return dict(commandId=cid, executionState='known_terminal', action=action,
                    plannedStopAttempted=True, plannedStopConfirmed=True)

    def test_close_checks_two_stationary_views_and_same_off_epoch(self):
        self.assertEqual(self.cycle(CLOSE, held()), 'grasp_candidate')
        verdict, = self.checks
        self.assertEqual(verdict['state'], 'lift_candidate')
        self.assertEqual(verdict['commandId'], self.rows[0]['commandId'])
        self.assertEqual(verdict['cursor'], 11)
        self.assertEqual(len(verdict['frames']), 2)
        self.assertFalse(verdict['controlEligible'])
        self.assertEqual(self.cycle(CLOSE, [held(), dict(held(), nearBox=[127,99,48,70])]), 'grip_not_continuous')
        self.assertEqual(self.cycle(CLOSE, held(), final=lambda: (214.69, self.clock.now)), 'post_stop_drift')

        def late():
            self.clock.sleep(.6)
            return 214.5, self.clock.now
        self.assertEqual(self.cycle(CLOSE, held(), final=late), 'expired_or_changed_grasp_epoch')

        def lock_wait():
            self.clock.sleep(.58)
            self.latest_delay = .019
            return 214.5, self.clock.now
        self.assertEqual(self.cycle(CLOSE, held(), final=lock_wait), 'expired_or_changed_grasp_epoch')

        def lost():
            self.publish(opened())
            self.publish(held())
            return 214.5, self.clock.now
        self.assertEqual(self.cycle(CLOSE, held(), final=lost), 'grip_not_continuous')
        self.assertEqual(self.checks[0]['state'], 'hold')

        def moved():
            self.publish(dict(held(), sideBox=[763, 640, 60, 180]))
            self.assertEqual(self.frames[-1]['reason'], 'grasp_candidate')
            self.publish(held())
            return 214.5, self.clock.now
        self.assertEqual(self.cycle(CLOSE, held(), final=moved), 'grip_not_continuous')
        self.cycle(OPEN, opened())
        self.assertFalse(self.checks)

    def test_dissent_stays_with_close_and_off_boundary(self):
        stops = {}

        def vote(reason, boundary=2., cid='a'):
            v = dict(pair('hold', 3., 1), closeCommandId=cid, candidateVerifiedOffAt=boundary,
                     decidedAt=3.01, reason=reason, features=held())
            effective_vote(v, {}, .69, .69, stops=stops, sequence_v2=True)
            return v['preLiftDissent']
        self.assertTrue(vote('grasp_unverified'))
        self.assertTrue(vote('grasp_candidate'))
        self.assertFalse(vote('grasp_candidate', 2.1))
        self.assertFalse(vote('grasp_candidate', cid='b'))

    def test_distant_component_or_missing_profile_vetoes_a_close_contour(self):
        p = policy(plan())
        f = dict(held(), closedObserver='test')
        self.assertTrue(p._held(dict(f, profileDistances=[3., 4.])))
        self.assertFalse(p._held(f))
        for distances in (None, [], [2], [3., 7.], [7., 3.], [float('nan'), 1.], [-2, 0]):
            self.assertFalse(p._held(dict(f, profileDistances=distances)))

    def test_extended_tips_only_after_verified_close_never_start_motion(self):
        self.cycle(CLOSE, held())
        receipt = verified_close_receipt(v2.BOOT, self.rows[0])
        policy = self.policy
        policy.anchor = dict(policy.anchor, sideBox=[900, 650, 54, 180])
        side = Image.fromarray(side_image(offset=10))
        img = near_image()
        img[8:33, 130:190] = (10, 165, 210)
        img[47:60, 150:163] = 30
        near = Image.fromarray(img[:, :, ::-1])
        observed = dict(box=policy.anchor['sideBox'], sideOffsetPx=[0, 65],
                        toolPoint=[890, 718], trackingMode='paired_markers')
        with patch('learning.table_grip.observe_table_side', return_value=observed):
            def read(**kw):
                result = policy.predict(side, near, eligible=[CLOSE], **kw)
                self.assertEqual(result['action'], 'hold')
                return result
            self.assertEqual(read()['detail'], 'near_tip_missing_or_ambiguous')
            features = read(close_receipt=receipt)['features']
            self.assertEqual(features['sideOverlapDepth'], [86]*3)
            self.assertEqual(features['contourDistances'], [2., 2.])
            self.assertEqual(features['gap'], 58.)
            self.assertIn('closedObserver', features)
            self.assertEqual(features['profileDistances'], [2., 2.])
            shifted = dict(features, sideBox=[905, 650, 54, 180])
            self.assertEqual(policy._post_close(shifted, receipt, V2_CLOSE_PREFIX)['reason'],
                             'table_or_alignment_lost')
            self.assertFalse(stable(features, dict(features, closedObserver='other'), 'grasp_candidate'))
            for kw in ({}, dict(close_receipt={}), dict(close_receipt=receipt, active_action={'label': CLOSE})):
                self.assertEqual(read(**kw)['detail'], 'near_tip_missing_or_ambiguous')
            with patch('learning.table_grip.pink_prism_box', return_value=None):
                self.assertEqual(read(close_receipt=receipt)['detail'], 'closed_prism_unverified')
            side = Image.fromarray(side_image(offset=10, mark=False))
            self.assertEqual(read(close_receipt=receipt)['detail'], 'postclose_side_overlap_unverified')

    def test_no_lift_no_retry_and_no_contact_claim(self):
        self.assertEqual(self.cycle(CLOSE, held()), 'grasp_candidate')
        self.assertFalse(self.frames[-1]['retentionVerified'])
        self.assertFalse(self.frames[-1]['forceVerified'])
        for end in (opened(), dict(held(), contourDistances=[2,8]), dict(held(), gap=72),
                    dict(held(), sideOverlapDepth=None)):
            self.assertEqual(self.cycle(CLOSE, end), 'grasp_unverified')
        self.assertEqual(self.cycle(CLOSE, held(), unsafe=True), 'unsafe_motion_before_off')
        self.assertNotEqual(self.cycle(CLOSE, held(), missing=True), 'grasp_candidate')
        self.assertNotEqual(self.cycle(CLOSE, [held(), dict(held(), sideOverlapDepth=[40]*3)]), 'grasp_candidate')
        self.assertEqual(self.cycle(OPEN, opened()), 'table_released_close_locked')
        self.assertEqual(self.cycle(OPEN, held()), 'release_unverified')
