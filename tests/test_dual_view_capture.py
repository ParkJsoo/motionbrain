import hashlib
import json
import multiprocessing
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from PIL import Image
from learning.dual_view_capture import _aligned_side, _side_for_gripper, capture, effective_vote, load_policy, side_sample_fps


class DemonstrationBindingTest(unittest.TestCase):
    def test_release_timing_cannot_enable_control_or_unbounded_capture(self):
        from learning.dual_view_capture import RELEASE_OBSERVATION_FPS
        plan = dict(controllerProfile='dual_view_sequence_v2', seconds=5,
                    sideSampleFps=RELEASE_OBSERVATION_FPS, poseAwareCandidates=True,
                    ackAlignedGripperCapture=True,
                    tableGrip=dict(action='gripper/open', cancelledClose={}))
        self.assertEqual(side_sample_fps(plan, disk_observation=True), RELEASE_OBSERVATION_FPS)
        with self.assertRaisesRegex(ValueError, 'requires_disk_observation'):
            side_sample_fps(plan)
        for change in (dict(controllerProfile='dual_view_sequence_v1'), dict(gripperSerial={}),
                       dict(tableGrip=dict(action='gripper/open')), dict(seconds=41),
                       dict(tableGrip=dict(action='gripper/close', cancelledClose={})),
                       dict(ackAlignedGripperCapture=False), dict(poseAwareCandidates=False)):
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, 'requires_disk_observation'):
                side_sample_fps(dict(plan, **change), disk_observation=True)

    def test_release_wait_never_falls_back_to_old_or_late_side(self):
        import threading
        from learning.dual_view_capture import _release_observation_frame
        # The last delivered side frame predates this request, even though it
        # satisfies the ordinary freshness test. The next one arrives later.
        item = dict(sourceEarliest=10.509, sourceLatest=10.599)
        old = dict(frameIndex=4, sourceEarliest=10.452, sourceLatest=10.453)
        fresh = dict(frameIndex=5, sourceEarliest=10.585, sourceLatest=10.586)
        camera = Mock(lock=threading.RLock(), frames=[old])
        stop = Mock()
        stop.is_set.return_value = False
        now = 10.633

        def wait(delay):
            nonlocal now
            now += delay
            if now >= 10.680:
                camera.frames.append(fresh)
            return False

        def choose(previous=4, after=10., until=12., age=.69):
            return _release_observation_frame(camera, stop, item, previous, after, until, age,
                                              clock=lambda: now)

        stop.wait.side_effect = wait
        blocked = Mock()
        blocked.acquire.return_value = False
        with patch.object(camera, 'lock', blocked):
            self.assertEqual(choose(until=10.65), (None, 'deadline'))
            blocked.acquire.assert_called_once_with(timeout=10.65-now)
            blocked.release.assert_not_called()
            camera.check.assert_not_called()
        self.assertEqual(choose(after=10.509), (None, 'before_off'))
        self.assertEqual(choose(until=10.65), (None, 'deadline'))
        self.assertEqual(choose(age=.14), (None, 'deadline'))
        self.assertEqual(choose(), (fresh, 'matched'))
        self.assertEqual(choose(previous=5), (None, 'deadline'))
        camera.frames.append(dict(frameIndex=6, sourceEarliest=10.598, sourceLatest=10.600))
        self.assertEqual(choose(), (fresh, 'matched'))
        self.assertEqual(choose(previous=5), (None, 'outside_request'))
        camera.check.side_effect = ValueError('recording_source_stall')
        with self.assertRaisesRegex(ValueError, 'source_stall'):
            choose()
        stop.is_set.return_value = True
        self.assertEqual(choose(), (None, 'stopped'))

    def test_v2_first_get_follows_off_readback_and_uses_new_side(self):
        import threading
        import time
        from contextlib import ExitStack, nullcontext
        from learning.dual_view_capture import publish_candidates
        from tests.test_v2_execution import PLAN

        for mode in ('ready', 'stop', 'wrong_boot', 'timeout', 'advice', 'timing',
                     'vlm_pass', 'vlm_hold', 'vlm_stop', 'vlm_marker'):
            run = self.root/mode
            run.mkdir()
            helper = run/'helper'
            helper.write_bytes(b'camera')
            boot = 'a'*32
            plan = dict(PLAN, seconds=3, controllerBootId=boot, gripperBootId='b'*32,
                        helper=str(helper), helperSha256=hashlib.sha256(b'camera').hexdigest(),
                        external=dict(deviceUniqueId='id', viewConfigurationId='side'),
                        gripperUrl='http://unused', scene={}, sideSampleFps=8)
            ctx = multiprocessing.get_context('spawn')
            mailbox, menu = [ctx.Array('c',8192) for _ in range(2)]
            ready = threading.Event()
            stop = threading.Event()
            cam = Mock(lock=threading.RLock(), frames=[dict(sourceEarliest=time.monotonic()-1)])
            cam.close.return_value = dict(status='partial', clockBridge=True)
            near = Mock(count=0, max_captures=100, _bindings={'g':{'folder':'1'}})
            near.store.root = run
            after = None
            sample_times = []
            buffer = None
            if mode == 'timing':
                plan.update(sideSampleFps=16, poseAwareCandidates=True, ackAlignedGripperCapture=True,
                            tableGrip=dict(action='gripper/open', cancelledClose={}))
            if mode == 'advice':
                from tests.test_sequence_approach import policy as make_policy, scene
                from learning.yolo_advice import AdviceBuffer
                buffer = AdviceBuffer(ctx)
                snapshot = buffer.snapshot

                def sample(frame):
                    sample_times.append(time.monotonic())
                    return snapshot(frame)
                buffer.snapshot = sample

            def wait(_):
                nonlocal after
                self.assertTrue(ready.is_set())
                if not menu.value:
                    near.capture.assert_not_called()
                    if mode == 'stop':
                        stop.set()
                        return True
                    after = time.monotonic()
                    publish_candidates(menu, 's', 'c'*32 if mode == 'wrong_boot' else boot,
                                       ['wrist/up'], after)
                else:
                    now = time.monotonic()
                    cam.frames.append(dict(frameId='new', frameIndex=1, sourceEarliest=now,
                                           sourceLatest=now, stdoutReadAt=now, pixelSha256='pixels'))
                    if buffer:
                        buffer.publish(cam.frames[-1], dict(frameId='new', index=1, mode='follow',
                            status='processed', controlEligible=False, sourceEarliest=now, stdoutReadAt=now,
                            readToDetectionMs=0., boxes=[dict(label='pink_pillar', x=228, y=368, w=40, h=120),
                                                         dict(label='gripper', x=240, y=255, w=125, h=105)]),
                            time.time()-time.monotonic())
                return False

            def take(*, deadline):
                self.assertIsNotNone(after)
                now = time.monotonic()
                self.assertLessEqual(deadline-now, 2.)
                if mode == 'timeout':
                    raise TimeoutError('request_deadline')
                if mode == 'timing':
                    cam.frames.append(dict(frameId='new', frameIndex=1, sourceEarliest=now,
                                           sourceLatest=now, stdoutReadAt=now))
                return dict(frame={'frameId':'g'}, sourceEarliest=now, sourceLatest=now, persistedAt=now)

            def predict(*_, **kw):
                self.assertEqual(kw['eligible'], ['wrist/up'])
                stop.set()
                return dict(action='wrist/up', reason='clear_before_descent', features=scene() if buffer else {})

            near.capture.side_effect = take
            policy = make_policy() if buffer else Mock()
            policy.predict = Mock(side_effect=predict)
            if buffer:
                policy.decide = Mock(return_value=dict(action='hold', reason='no_visual_direction_gain'))
            stop.wait = wait
            with self.subTest(mode=mode), ExitStack() as stack:
                for name, obj in [('ActionRecorder', cam), ('GripperObservationSource', near), ('load_policy', policy)]:
                    stack.enter_context(patch('learning.dual_view_capture.'+name, return_value=obj))
                if mode.startswith('vlm_'):
                    from tests.test_vlm_start import screened_plan
                    plan.update(screened_plan())
                    def screen(*_, **kwargs):
                        self.assertFalse(ready.is_set())
                        near.capture.assert_not_called()
                        return mode == 'vlm_pass'
                    load = stack.enter_context(patch('learning.vlm_start.load_screen'))
                    if mode == 'vlm_stop':
                        load.side_effect = lambda _: stop.set()
                    if mode == 'vlm_marker':
                        load.side_effect = lambda _: (run/'stop-observation').touch()
                    gate = stack.enter_context(patch('learning.vlm_start.screen_start', side_effect=screen))
                error = {'wrong_boot':'control_epoch_changed', 'timeout':'request_deadline'}.get(mode)
                digest = ctx.RawArray('c', 65) if mode == 'ready' else None
                with self.assertRaisesRegex((ValueError, TimeoutError), error) if error else nullcontext():
                    capture(plan, run, 's', stop, mailbox, side_ready=ready, candidate_mailbox=menu,
                            advice_buffer=buffer, allow_observation_stop=mode == 'vlm_marker',
                            observe_only=mode in ('ready', 'timing'), decision_digest=digest)
                if digest is not None:
                    self.assertEqual(digest.value.decode(), hashlib.sha256((run/'decisions.jsonl').read_bytes()).hexdigest())
                if mode in ('vlm_stop', 'vlm_marker'):
                    cam.start.assert_not_called()
                    gate.assert_not_called()
                    self.assertFalse(ready.is_set())
                elif mode.startswith('vlm_'):
                    gate.assert_called_once()
                    self.assertEqual(ready.is_set(), mode == 'vlm_pass')
                self.assertEqual(near.capture.call_count, int(mode in ('ready', 'timeout', 'advice', 'vlm_pass', 'timing')))
                self.assertTrue(json.loads(mailbox.value)['fault'])
                if mode in ('ready', 'advice', 'vlm_pass', 'timing'):
                    vote = json.loads((run/'decisions.jsonl').read_text())
                    if mode == 'timing':
                        self.assertEqual(vote['action'], 'hold')
                        self.assertEqual(vote['timingProposal'], 'wrist/up')
                        self.assertFalse(vote['controlEligible'] or vote['trainingEligible'])
                        audit = json.loads((run/'release-pairing.jsonl').read_text())
                        self.assertEqual((audit['reason'], audit['frameId']), ('matched', 'new'))
                    if buffer:
                        self.assertEqual(vote['action'], 'wrist/up')
                        self.assertEqual(vote['yoloAdvice']['status'], 'disagree')
                        self.assertEqual(len(sample_times), 1)
                        self.assertLessEqual(vote['decidedAt'], sample_times[0])
                    else:
                        self.assertNotIn('yoloAdvice', vote)
                    self.assertEqual(vote['candidateVerifiedOffAt'], after)
                    self.assertEqual(vote['frameId'], 'new')
                    self.assertGreater(min(vote[k]['sourceEarliest'] for k in ('extClock','nearClock')), after)
                else:
                    policy.predict.assert_not_called()

    def test_v2_second_get_overlaps_first_side_wait_without_reordering_or_losing_owner(self):
        import threading
        import time
        from contextlib import ExitStack, nullcontext
        from learning.dual_view_capture import _send_context
        from learning.dual_view_policy import GripperDispatchGate
        from learning.action_execution import SEQUENCE_V2

        for mode in ('clear', 'changed', 'side_failure', 'near_failure', 'unsafe'):
            run = self.root/mode
            run.mkdir()
            helper = run/'helper'
            helper.write_bytes(b'camera')
            boot = 'a'*32
            plan = dict(seconds=8, controllerProfile=SEQUENCE_V2, controllerBootId=boot,
                        external={'deviceUniqueId':'id','viewConfigurationId':'side'},
                        helper=str(helper), helperSha256=hashlib.sha256(b'camera').hexdigest(),
                        gripperUrl='http://unused', gripperBootId='b'*32, scene={}, maxAge=.69,
                        maxSkew=.69, responsePolicy={}, sideSampleFps=8)
            ctx = multiprocessing.get_context('spawn')
            mailbox, active, menu = [ctx.Array('c',8192) for _ in range(3)]
            ack = time.monotonic()
            owner = dict(session='s', boot=boot, commandId='one', after=ack, firstPairDeadline=ack+.69,
                         action=dict(label='elbow/up', startFeatures={}))
            _send_context(active, owner)
            _send_context(menu, dict(session='s', boot=boot, labels=['elbow/up'], after=ack-.1))
            stop, getting = threading.Event(), threading.Event()
            gate = GripperDispatchGate(threading.Event(), threading.Event())
            cam = Mock(lock=threading.RLock())
            cam.close.return_value = dict(status='partial', clockBridge=True)
            near = Mock(count=0, max_captures=100, _bindings={})
            near.store.root = run

            def take(**_):
                self.assertIs(threading.current_thread(), threading.main_thread())
                near.count += 1
                i = near.count
                self.assertLessEqual(i, 2)
                now = time.monotonic()
                if i == 2:
                    getting.set()
                    until = now+1
                    while not mailbox.value and time.monotonic() < until:
                        time.sleep(.001)
                    first = json.loads(mailbox.value)
                    stop.set()
                    if mode == 'side_failure':
                        self.assertTrue(first['fault'])
                    else:
                        self.assertEqual(first['nearFrameId'], 'g1')
                    if mode == 'near_failure':
                        raise TimeoutError('second_get')
                    _send_context(active, dict(owner, commandId='two') if mode == 'changed' else None)
                    _send_context(menu, None)
                key = f'g{i}'
                near._bindings[key] = {'folder':str(i)}
                end = time.monotonic()
                return dict(frame={'frameId':key}, sourceEarliest=now, sourceLatest=end, persistedAt=end)

            def side(*args, previous_pair=None, **kwargs):
                if previous_pair is None:
                    self.assertTrue(getting.wait(1))
                    if mode == 'side_failure':
                        raise ValueError('side_failed')
                i = 2 if previous_pair else 1
                now = time.monotonic()
                return dict(frameId=f's{i}', frameIndex=i, sourceEarliest=now, sourceLatest=now, stdoutReadAt=now)

            near.capture.side_effect = take
            good = dict(action='elbow/up', reason='visual_continue', motionDecision='continue')
            policy = Mock(timings={})
            policy.predict.side_effect = [dict(action='hold', reason='lost') if mode == 'unsafe' else good.copy(),
                                          good.copy()]
            with self.subTest(mode=mode), ExitStack() as stack:
                for name, obj in [('ActionRecorder',cam), ('GripperObservationSource',near), ('load_policy',policy)]:
                    stack.enter_context(patch('learning.dual_view_capture.'+name, return_value=obj))
                stack.enter_context(patch('learning.dual_view_capture._aligned_side', side_effect=side))
                error = {'changed':'command_changed', 'side_failure':'side_failed', 'near_failure':'second_get'}.get(mode)
                with self.assertRaisesRegex((ValueError, TimeoutError), error) if error else nullcontext():
                    capture(plan, run, 's', stop, mailbox, active_mailbox=active, candidate_mailbox=menu,
                            gripper_gate=gate)
                self.assertTrue(json.loads(mailbox.value)['fault'])
                self.assertEqual(near.count, 2)
                rows = [json.loads(line) for line in (run/'decisions.jsonl').read_text().splitlines()]
                if not error:
                    self.assertEqual([(r['frameId'], r['nearFrameId'], r['activeCommandId']) for r in rows],
                                     [('s1','g1','one'), ('s2','g2','one')])
                    self.assertEqual(rows[1]['candidateVerifiedOffAt'], ack-.1)
                    self.assertEqual(rows[1]['unsafeMotionCommandId'], 'one' if mode == 'unsafe' else None)
                else:
                    self.assertLessEqual(len(rows), 1)

    def test_post_ack_gripper_pair_can_wait_for_one_new_side_frame(self):
        from contextlib import nullcontext
        for delivered in (True, False):
            with self.subTest(delivered=delivered):
                before = {'sourceEarliest':9.9,'frameId':'side-old'}
                after = {'sourceEarliest':10.01,'frameId':'side-fresh'}
                camera = Mock(lock=nullcontext(), frames=[before])
                now = [10.02]
                stop = Mock()
                def wait(seconds):
                    now[0] += seconds
                    if delivered:
                        camera.frames.append(after)
                    return False
                stop.wait.side_effect = wait
                chosen = _side_for_gripper(camera,stop,10.,10.04,clock=lambda:now[0])
                self.assertEqual(chosen, after if delivered else before)
                self.assertLessEqual(now[0],10.04)

    def test_sequence_waits_for_transported_side_within_original_deadline(self):
        from contextlib import nullcontext
        active = dict(after=10., firstPairDeadline=10.407, action=dict(label='elbow/down'))
        for sequence, arrival, until, expected in (
                (True, 10.375, 11., 'fresh'), (False, 10.375, 11., 'old'),
                (True, 10.410, 11., 'old'), (True, 10.375, 10.30, 'old')):
            with self.subTest(sequence=sequence, arrival=arrival, until=until):
                now = [10.091]
                camera = Mock(lock=nullcontext(), frames=[dict(sourceEarliest=9.983, frameId='old')])
                def wait(seconds):
                    now[0] += seconds
                    if now[0] >= arrival:
                        camera.frames.append(dict(sourceEarliest=10.25, frameId='fresh'))
                    return False
                chosen = _aligned_side(camera, Mock(wait=wait), active, 10.006, until, 4, .69,
                                       sequence=sequence, clock=lambda: now[0])
                self.assertEqual(chosen['frameId'], expected)
                self.assertLessEqual(now[0], min(until, 10.407))

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.side = self.root/'external-stream/host-ingress/0000.json'
        self.near = self.root/'gripper/capture-0001'
        self.side.parent.mkdir(parents=True)
        self.near.mkdir(parents=True)
        self.near_id = 'a'*32+':10'
        side_name = 'external-stream/frame-0000.bgra.lzbitmap'
        j = {'frameId': 'demo:0', 'imageSha256': 'side', 'imageFile': Path(side_name).name,
             'metadataFile': 'frame-0000.json', 'sourceEarliest': 1, 'sourceLatest': 1.02,
             'stdoutReadAt': 1.09}
        self.side.write_text(json.dumps(j))
        self.metadata = {'headers': {'X-MotionBrain-Frame-Id': self.near_id}, 'sha256': 'near',
                         'sessionId': 'demo', 'hostClockId': 'demo', 'requestStartedAt': 1.,
                         'receivedAt': 1.3, 'persistedAt': 1.35}
        self.scene = {'physicalView': 'side'}
        self.binding = {'imageSha256': 'near', 'record': {'frame': {'frameId': self.near_id},
                        'hostClockId': 'demo', 'context': self.scene, 'persistedAt': 1.35}}
        self.episode = dict(schemaVersion='motionbrain.manual_il_episode.v1', episode='demo', source='human_teleoperation',
            frames={'external': [dict(id='demo:0', file=side_name, sha256='side', sourceHostBounds=[1,1.02], availableHostTime=1.09)],
                    'gripper': [dict(id=self.near_id, file='gripper/capture-0001/esp32-frame.jpg', sha256='near',
                                     sourceHostBounds=[1.02,1.2], availableHostTime=1.35)]},
            actions=[dict(index=1,motor=2,command={'joint':'wrist','direction':'up'},press={
                'hostBounds':[1.6,1.7], 'availablePriorObservation':{'external':'demo:0','gripper':self.near_id}})])
        self.ref = {'episode':str(self.root/'episode.json'), 'actionIndex':1}
        self.plan = dict(examples=[self.ref],maxViewRmse=[.2,.2],scene=self.scene,external={})
        for name in ('side_image','gripper_image'):
            mock = patch('learning.dual_view_capture.'+name,return_value=Image.new('RGB',(32,24)))
            mock.start()
            self.addCleanup(mock.stop)

    def save(self):
        def put(path, payload):
            raw=json.dumps(payload).encode()
            path.write_bytes(raw)
            return hashlib.sha256(raw).hexdigest()
        self.binding['metadataSha256']=put(self.near/'esp32-frame.json',self.metadata)
        put(self.near/'source-binding.json',self.binding)
        self.ref['episodeSha256']=put(Path(self.ref['episode']),self.episode)

    def test_action_derived_from_press_and_bound_to_both_receipts(self):
        self.save()
        self.assertEqual(load_policy(self.plan).labels,['wrist/up'])
        self.plan['examples'].append(self.ref.copy())
        with self.assertRaisesRegex(ValueError,'duplicate_demonstration'):
            load_policy(self.plan)

    def test_reject_future_or_mismatched_frame_before_decoding(self):
        self.episode['actions'][0]['press']['hostBounds']=[1.32,1.34]
        self.save()
        with self.assertRaisesRegex(ValueError,'not_precommand'):
            load_policy(self.plan)
        self.episode['actions'][0]['press']['hostBounds']=[2.,2.01]
        self.metadata['sessionId']='other'
        self.save()
        with self.assertRaisesRegex(ValueError,'receipt_mismatch'):
            load_policy(self.plan)

    def test_dissent_survives_overwrite_and_stale_inputs_vote_hold(self):
        latch={}
        def vote(label, t, near):
            row=dict(action=label, decidedAt=t+.1,
                     extClock=dict(sourceEarliest=t,sourceLatest=t+.01,availableAt=t+.02),
                     nearClock=dict(sourceEarliest=near,sourceLatest=near+.01,availableAt=near+.02))
            effective_vote(row,latch,.5,.3)
            return row
        first=vote('wrist/up',1.,1.)
        hidden=vote('base/left',1.1,1.1)
        restored=vote('wrist/up',1.2,1.2)
        stale=vote('wrist/up',2.,1.3)
        self.assertNotIn('wrist/up',first['lastDissent'])
        self.assertEqual(hidden['lastDissent']['wrist/up'],1.1)
        self.assertEqual(restored['lastDissent']['wrist/up'],1.1)
        self.assertEqual(stale['action'],'hold')
        self.assertEqual(stale['modelAction'],'wrist/up')
        self.assertEqual(stale['lastDissent']['wrist/up'],1.3)

    def test_missed_unsafe_hold_survives_a_later_held_vote(self):
        stops, dissent = {}, {}
        for t, reason in ((1., 'two_view_landmarks_unavailable'), (1.2, 'close_stop_held_geometry_observed')):
            clock = dict(sourceEarliest=t, sourceLatest=t, availableAt=t)
            row = dict(action='hold', reason=reason, decidedAt=t+.02, activeCommandId='close',
                       extClock=clock, nearClock=clock)
            effective_vote(row, dissent, .5, .3, stops=stops)
            self.assertEqual(1., row['lastUnsafeHold'])

    def test_four_and_eight_fps_use_the_corresponding_recording_budget(self):
        self.assertEqual(side_sample_fps({}), 4)
        for invalid in (0, 5, True, '8', 8.0):
            with self.assertRaisesRegex(ValueError, 'invalid_side_sample_fps'):
                side_sample_fps({'sideSampleFps': invalid})
        for fps in (4, 8):
            run = self.root / str(fps)
            run.mkdir()
            helper = run / 'helper'
            helper.write_bytes(b'helper')
            plan = dict(seconds=2, sideSampleFps=fps, helper=str(helper),
                        helperSha256=hashlib.sha256(b'helper').hexdigest(),
                        external={'deviceUniqueId':'id', 'viewConfigurationId':'side'})
            ctx = multiprocessing.get_context('spawn')
            with patch('learning.dual_view_capture.ActionRecorder') as recorder, \
                    patch('learning.dual_view_capture.load_policy'), \
                    patch('learning.dual_view_capture.time.monotonic', side_effect=[1., 4.]):
                recorder.return_value.close.return_value = {'status':'partial', 'clockBridge':True}
                with self.assertRaisesRegex(ValueError, 'no_paired_observations'):
                    capture(plan, run, 'session', ctx.Event(), ctx.Array('c', 8192))
            config = recorder.call_args.args[2]
            self.assertEqual(config['sampleFps'], fps)
            self.assertEqual(config['maxFrames'], fps * 2 + 20)
            self.assertEqual(config['maxBytes'], config['maxFrames'] * (1920 * 1080 * 4 + 65536))

    def test_expired_warmup_and_failed_clock_close_are_not_successful_observations(self):
        helper = self.root/'helper'
        helper.write_bytes(b'helper')
        plan = dict(seconds=2, external={'deviceUniqueId':'id','viewConfigurationId':'view'},
                    helper=str(helper), helperSha256=hashlib.sha256(b'helper').hexdigest())
        for i, (closure, message) in enumerate([
                ({'status':'partial','clockBridge':{'verified':True}}, 'no_paired_observations'),
                ({'status':'failed','clockBridge':None}, 'closure_unverified')]):
            with self.subTest(closure=closure):
                run = self.root/str(i)
                run.mkdir()
                camera = Mock()
                camera.close.return_value = closure
                ctx = multiprocessing.get_context('spawn')
                mailbox = ctx.Array('c', 8192)
                with patch('learning.dual_view_capture.ActionRecorder',return_value=camera), \
                        patch('learning.dual_view_capture.load_policy'), \
                        patch('learning.dual_view_capture.time.monotonic',side_effect=[1.,4.]):
                    with self.assertRaisesRegex(ValueError,message):
                        capture(plan,run,'session',ctx.Event(),mailbox)
                self.assertTrue(json.loads(mailbox.value)['fault'])

    def test_observe_only_stop_finishes_current_pair_without_masking_timeout(self):
        from contextlib import ExitStack, nullcontext
        import time
        from tools.run_dual_view_policy import main
        with self.assertRaises(SystemExit):
            main(['--plan',str(self.root/'absent'),'--execute','--allow-observation-stop'])
        for failure in (None,'body deadline','recording_source_stall','recording_ended','side observer failure'):
            run=self.root/(failure or 'ok')
            run.mkdir()
            helper=run/'helper'
            helper.write_bytes(b'camera')
            plan=dict(seconds=8,external={'deviceUniqueId':'id','viewConfigurationId':'wide'},
                      helper=str(helper),helperSha256=hashlib.sha256(b'camera').hexdigest(),
                      gripperUrl='http://unused',gripperBootId='b'*32,scene={},maxAge=.5,maxSkew=.5)
            camera=Mock()
            camera.lock=nullcontext()
            camera.close.return_value={'status':'partial','clockBridge':True}
            near=Mock()
            near.count=0
            near.max_captures=100
            near.store.root=run
            near._bindings={}
            def take(**_):
                near.count+=1
                i=near.count
                if i==4:
                    (run/'stop-observation').touch()
                    if failure=='body deadline':
                        raise TimeoutError('body deadline')
                if i>4:
                    self.fail('started another GET after stop marker')
                t=time.monotonic()
                key='near:'+str(i)
                camera.frames=[dict(frameIndex=i,frameId='side:'+str(i),
                                    imageSha256=f'image:{i}',sourceEarliest=t,sourceLatest=t,stdoutReadAt=t)]
                near._bindings[key]={'folder':str(i)}
                return dict(frame={'frameId':key},sourceEarliest=t,sourceLatest=t,persistedAt=t)
            def check_camera():
                if near.count==4 and failure in ('recording_source_stall','recording_ended'):
                    raise ValueError(failure)
            camera.check.side_effect=check_camera
            near.capture.side_effect=take
            ctx=multiprocessing.get_context('spawn')
            with ExitStack() as mocks:
                for name,obj in [('ActionRecorder',camera),('GripperObservationSource',near)]:
                    mocks.enter_context(patch('learning.dual_view_capture.'+name,return_value=obj))
                decode_side=mocks.enter_context(patch('learning.dual_view_capture.side_image'))
                mocks.enter_context(patch('learning.dual_view_capture.gripper_image'))
                policy=mocks.enter_context(patch('learning.dual_view_capture.load_policy'))
                policy.return_value.predict.side_effect=lambda *_: {'action':'hold'}
                mailbox=ctx.Array('c',8192)
                observed=[]

                def observe_side(image, pair):
                    self.assertIs(image, decode_side.return_value)
                    self.assertEqual(json.loads(mailbox.value)['frameId'], pair['frameId'])
                    observed.append((pair['frameId'],pair['imageSha256']))
                    pair['extClock'].clear()
                    if failure=='side observer failure' and pair['frameId']=='side:4':
                        raise ValueError(failure)

                expectation=nullcontext()
                if failure is not None:
                    error=TimeoutError if failure=='body deadline' else ValueError
                    expectation=self.assertRaisesRegex(error,failure)
                with expectation:
                    capture(plan,run,'test',ctx.Event(),mailbox,allow_observation_stop=True,on_decoded_side=observe_side)
                self.assertTrue(json.loads(mailbox.value)['fault'])
            rows=(run/'decisions.jsonl').read_text().splitlines()
            self.assertEqual(len(rows),3 if failure=='body deadline' else 4)
            self.assertEqual(decode_side.call_count,len(rows))
            self.assertEqual(observed,[(f'side:{i}',f'image:{i}') for i in range(1,len(rows)+1)])
            self.assertTrue(all(json.loads(row)['extClock'] for row in rows))
            camera.close.assert_called_once()
            near.close.assert_called_once()

    def test_decoded_side_callback_requires_read_only_capture(self):
        callback = Mock()
        for options in ({}, {'allow_observation_stop': True, 'active_mailbox': object()},
                        {'allow_observation_stop': True, 'gripper_gate': object()}):
            with self.subTest(options=options), self.assertRaisesRegex(ValueError, 'requires_observation_only'):
                capture({},self.root,'test',None,None,on_decoded_side=callback,**options)
        callback.assert_not_called()
