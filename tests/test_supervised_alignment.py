"""The observer can disagree with the measured axis without losing ACK timing."""
from contextlib import ExitStack, nullcontext
import hashlib
import json
import multiprocessing
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from learning.dual_view_capture import (CaptureActivity, _aligned_side, _read_context, capture,
                                        effective_vote, response_vote)
from learning.dual_view_policy import VisualControl, usable
from tests.test_dual_view_policy import command, pair


class SupervisedAlignmentTest(unittest.TestCase):
    def setUp(self):
        ctx = multiprocessing.get_context('spawn')
        self.slot = ctx.Array('c', 8192)
        self.boot = 'a'*32
        self.request = dict(command(4, 1), commandId='measure', bootId=self.boot)
        self.gate = Mock()
        self.gate.paused.is_set.return_value = True
        self.now = 10.
        self.control = VisualControl(lambda: self.latest, .69, .69, clock=lambda: self.now,
                                     dispatch_reserve=.4)
        self.activity = CaptureActivity(self.slot, None, 's', self.boot, self.gate, self.control)
        self.admission = dict(pair('elbow/down', 9.66, 1), modelAction='elbow/down',
                              features={'gap': 125}, decidedAt=9.82)
        self.latest = self.admission

    def read(self):
        return _read_context(self.slot, 's', self.boot)

    def select(self, start, arrival=None, until=12.):
        camera = SimpleNamespace(lock=nullcontext(), check=Mock(),
                                 frames=[dict(frameId='before', sourceEarliest=9.93)])
        def wait(seconds):
            self.now += seconds
            if arrival is not None and self.now >= arrival:
                camera.frames.append(dict(frameId='after', sourceEarliest=10.06))
            return False
        return _aligned_side(camera, SimpleNamespace(wait=wait), self.read(), start,
                             until, 8, .69, clock=lambda: self.now)

    def test_supervised_sequence_first_exposure_needs_transport_time(self):
        active = dict(commandId='m4', supervisedMotor=4, after=0., firstPairDeadline=.356)
        for arrival, sequence, expected in [(.228, True, 'new'), (.228, False, 'old'),
                                             (.38, True, 'old')]:
            now = [.088]
            camera = SimpleNamespace(lock=nullcontext(), check=Mock(),
                                     frames=[dict(frameId='old', sourceEarliest=-.011)])
            def wait(seconds):
                now[0] += seconds
                if now[0] >= arrival:
                    camera.frames.append(dict(frameId='new', sourceEarliest=.122))
                return False
            selected = _aligned_side(camera, SimpleNamespace(wait=wait), active, .001,
                                     2., 8, .69, sequence=sequence, clock=lambda: now[0])
            self.assertEqual(selected['frameId'], expected)
            self.assertLessEqual(now[0], .356)

    def test_followup_waits_only_inside_previous_observation_window(self):
        # Seconds relative to running ACK. The first response is already
        # published when the second near image finishes at +0.472.
        previous = dict(activeCommandId='m4', action='elbow/down',
                        nearClock=dict(sourceEarliest=.006, sourceLatest=.169),
                        extClock=dict(sourceEarliest=.220, sourceLatest=.221))
        active = dict(commandId='m4', supervisedMotor=4, after=0., firstPairDeadline=.376)
        for arrival, command, expected, limit in [
                (.605, 'm4', 'new', .611), (.71, 'm4', 'old', .696),
                (.605, 'other', 'old', .472)]:
            now = [.472]
            camera = SimpleNamespace(lock=nullcontext(), check=Mock(),
                                     frames=[dict(frameId='old', sourceEarliest=.220)])
            def wait(seconds):
                now[0] += seconds
                if now[0] >= arrival:
                    camera.frames.append(dict(frameId='new', sourceEarliest=.486))
                return False
            selected = _aligned_side(camera, SimpleNamespace(wait=wait), active, .359,
                                     2., 4, .69, sequence=True, clock=lambda: now[0],
                                     previous_pair=dict(previous, activeCommandId=command))
            self.assertEqual(selected['frameId'], expected)
            self.assertLessEqual(now[0], limit)

    def test_publish_before_release_and_keep_observer_candidates(self):
        releases = []
        self.gate.resume.side_effect = lambda: releases.append(self.read())
        with self.activity.supervised_shoulder(self.request) as align:
            self.assertIsNone(self.read())
            align(self.request, self.admission, 10.)
            align(self.request, self.admission, 10.)
            active = self.read()
            self.assertEqual(releases, [active])
            self.assertNotIn('action', active)
            self.assertAlmostEqual(active['firstPairDeadline'], 10.35)
            self.now = 10.14
            self.assertEqual(self.select(10.004, 10.165)['frameId'], 'after')
            model = Mock()
            model.predict.side_effect = lambda *args, **kw: dict(action='elbow/down')
            candidates = dict(labels=['elbow/down'], after=9.)
            for start in (9.93, 10., 10.004):
                vote = response_vote(model, None, None, start, active, None, candidates=candidates,
                                     require_candidates=True)
                self.assertIsNone(model.predict.call_args.kwargs['active_action'])
                self.assertEqual(model.predict.call_args.kwargs['eligible'], ['elbow/down'])
                self.assertEqual(vote['action'], 'elbow/down')
                self.assertEqual(vote.get('supervisedMotor'), 4 if start > 10 else None)
                self.assertEqual(vote['activeCommandId'], 'measure' if start > 10 else None)
                self.assertEqual(vote['activeAcknowledgedAt'], 10. if start > 10 else None)
        self.assertIsNone(self.read())
        self.assertEqual(releases[-1], None)
        self.assertEqual(self.admission['action'], 'elbow/down')

    def test_missing_side_cannot_extend_deadline(self):
        with self.activity.supervised_shoulder(self.request) as align:
            align(self.request, self.admission, 10.)
            for start, now, until, end in [(10.,10.1,12.,10.1), (10.01,10.1,12.,10.225),
                                            (10.01,10.1,10.12,10.12), (10.01,10.32,12.,10.35)]:
                self.now = now
                self.assertEqual(self.select(start, until=until)['frameId'], 'before')
                self.assertAlmostEqual(self.now, end)
            feedback = self.control.feedback('elbow/down', 9., admitted_pair=self.admission)
            self.now = 10.36
            self.latest = pair('elbow/down', 10.08, 2)
            self.assertTrue(usable(self.latest, 10., self.now, .69, .69))
            self.assertEqual(feedback(self.request, 10.), 'cancel')

    def test_inflight_pair_keeps_supervised_identity_across_terminal_cleanup(self):
        with tempfile.TemporaryDirectory() as tmp, ExitStack() as stack:
            root = Path(tmp)
            helper = root/'helper'
            helper.write_bytes(b'test')
            plan = dict(seconds=2, external=dict(deviceUniqueId='id', viewConfigurationId='side'),
                        responsePolicy={}, helper=str(helper), helperSha256=hashlib.sha256(b'test').hexdigest(),
                        controllerBootId=self.boot, gripperBootId='b'*32, gripperUrl='unused',
                        scene={}, maxAge=.69, maxSkew=.69)
            window = stack.enter_context(ExitStack())
            align = window.enter_context(self.activity.supervised_shoulder(self.request))
            align(self.request, self.admission, 10.)
            ctx = multiprocessing.get_context('spawn')
            stop = ctx.Event()
            camera, near = Mock(), Mock()
            camera.lock = nullcontext()
            camera.close.return_value = dict(status='partial', clockBridge=True)
            camera.frames = [dict(frameId='side', frameIndex=1, sourceEarliest=10.06,
                                  sourceLatest=10.07, stdoutReadAt=10.17)]
            near.count, near.max_captures = 0, 100
            near._bindings = {'near': {'folder': 'images'}}
            near.store.root = root
            near.capture.return_value = dict(frame=dict(frameId='near'), sourceEarliest=10.004,
                                             sourceLatest=10.14, persistedAt=10.15)
            def decode(*args):
                window.close()
                stop.set()
            policy = Mock()
            policy.predict.return_value = dict(action='elbow/down')
            for name, value in [('ActionRecorder', camera), ('GripperObservationSource', near),
                                ('load_policy', policy), ('gripper_image', None)]:
                stack.enter_context(patch('learning.dual_view_capture.'+name, return_value=value))
            stack.enter_context(patch('learning.dual_view_capture.side_image', side_effect=decode))
            stack.enter_context(patch('learning.dual_view_capture.time.monotonic', return_value=10.20))
            capture(plan, root, 's', stop, ctx.Array('c', 8192), active_mailbox=self.slot,
                    gripper_gate=self.gate)
            self.assertIsNone(self.read())
            vote = json.loads((root/'decisions.jsonl').read_bytes())
            self.assertEqual(vote['activeCommandId'], 'measure')
            self.assertEqual(vote['supervisedMotor'], 4)
            self.assertEqual(vote['modelAction'], 'elbow/down')

    def test_dissent_still_latches_after_alignment(self):
        with self.activity.supervised_shoulder(self.request) as align:
            align(self.request, self.admission, 10.)
            feedback = self.control.feedback('elbow/down', 9., admitted_pair=self.admission)
            dissent = {}
            for label, stamp in [('hold', 10.01), ('elbow/down', 10.11)]:
                self.now = stamp+.05
                self.latest = dict(pair(label, stamp, stamp), decidedAt=self.now)
                effective_vote(self.latest, dissent, .69, .69)
            self.assertEqual(feedback(self.request, 10.), 'cancel')

    def test_unsubmitted_or_interrupted_never_leaks_context(self):
        with self.activity.supervised_shoulder(self.request):
            self.assertIsNone(self.read())
        with self.assertRaises(KeyboardInterrupt):
            with self.activity.supervised_shoulder(self.request) as align:
                align(self.request, self.admission, 10.)
                raise KeyboardInterrupt()
        self.assertIsNone(self.read())
        self.gate.resume.assert_called()

    def test_identity_and_admission_fail_closed(self):
        for request in (dict(self.request, bootId='b'*32),
                        dict(command(3, 1), bootId=self.boot, commandId='other')):
            with self.assertRaises(ValueError), self.activity.supervised_shoulder(request):
                self.fail()
        for change in (dict(modelAction='hold'), dict(decidedAt=10.001), dict(activeCommandId='old'),
                       dict(fault=True), dict(nearClock={})):
            with self.assertRaises(ValueError), self.activity.supervised_shoulder(self.request) as align:
                align(self.request, dict(self.admission, **change), 10.)
            self.assertIsNone(self.read())
        with self.assertRaises(ValueError), self.activity.supervised_shoulder(self.request) as align:
            align(dict(self.request, commandId='other'), self.admission, 10.)
        with self.assertRaises(ValueError), self.activity.supervised_shoulder(self.request) as align:
            align(self.request, self.admission, 10.)
            align(self.request, self.admission, 9.99)
        self.assertIsNone(self.read())

    def test_normal_mode_cannot_relabel_another_motor(self):
        with self.assertRaisesRegex(ValueError, 'active_context_mismatch'):
            self.activity(self.request, self.admission, 10.)
        req = dict(command(3, 1), commandId='normal', bootId=self.boot)
        self.activity(req, self.admission, 10.)
        self.assertEqual(self.read()['action']['label'], 'elbow/down')
        with self.assertRaises(ValueError), self.activity.supervised_shoulder(self.request):
            self.fail()
        self.assertEqual(self.read()['commandId'], 'normal')
        self.activity(None, None, None)
        self.assertIsNone(self.read())
