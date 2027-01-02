"""임시 합성 원장과 촬영 로그를 함께 검증한다. 영상 디코더만 합성 특징으로 대체한다."""
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from learning import approach_feedback, approach_references as refs
from learning.action_journal import M4CommandJournal
from learning.approach_prediction import ApproachPredictor
from learning.open_side_approach import LEGACY_SIDE_VIEW
from learning.sequence_approach import SequenceApproachPolicy
from tests.test_approach_contracts import TIMINGS, demonstration, edge
from tests.test_close_transition_evidence import episode
from tests.test_sequence_approach import scene


def checksum(data):
    return sha256(data).hexdigest()


class MotionReferenceTest(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory())).resolve()
        self.enterContext(patch.object(refs, '_PRIVATE', self.root))
        self.folder = self.root/'s'
        self.folder.mkdir()

    def build(self, label='elbow/down'):
        plan, rows, actions, journal, before, after = episode(closing=False, preemptive=label)
        lateral = label == 'base/left'
        if label != 'elbow/down':
            # episode의 기본 샘플은 M3다. 실제 모터가 찍히는 세 출력 기록을 함께 만든다.
            recorded = next(iter(journal.values()))['result']['action']
            for log in (after['ring'], actions[0]['action']['outputLog'], recorded['outputLog']):
                log['entries'][-6]['motor'] = plan['profiles'][label]['command']['motor']
        path = self.root/'model.json'
        path.write_text(json.dumps(demonstration()))
        plan.update(jointTiming=TIMINGS[4], scene=dict(object='sample'), gripperBootId='n', captureStorage='local',
                    external=dict(viewConfigurationId=LEGACY_SIDE_VIEW, configurationSha256='e'*64),
                    responsePolicy=dict(artifact=str(path), sha256=checksum(path.read_bytes()),
                                        approachEvaluation='close_coordinates'))
        self.source, self.actions = plan, actions
        self.hashes = dict(images={})
        self.ref = dict(folder=str(self.folder), hashes=self.hashes)
        self.plan = dict(deepcopy(plan), motionReferences=[self.ref])
        for key, sample in (('before', before), ('after', after)):
            self.ref[key] = str(self.root/key)
            self.write(key, sample)
        db = self.root/'journal.sqlite'
        self.ref['journal'] = str(db)
        store = M4CommandJournal(str(db), 4)
        try:
            for cid, record in journal.items():
                store.insert(cid, record['fingerprint'], record['request'], 3., {})
                store.save(cid, record['phase'], record['result'])
        finally:
            store.close()
        self.hashes['journal'] = checksum(db.read_bytes())
        action = actions[0]
        action['startPoseChecks'].insert(0, dict(shoulderDeg=214., offConfirmedAt=1.95))
        action.update(settledCaptureUntil=3., candidateShoulderDeg=214.1)
        reason = 'visual_alignment' if lateral else 'visual_waypoint'
        action['motionFeedback'][0].update(reason=reason, modelReason=reason,
                effectiveAction='hold', modelAction='hold', activeAcknowledgedAt=2.01)
        self.receipt = dict(commandId=action['commandId'], outputSequence=after['cursor'], offLatest=2.12,
                            verifiedOffAt=2.73, selectedAt=2.96, settledShoulderDeg=214.,
                            pairs=[['s:3', 'n:3'], ['s:4', 'n:4']])
        self.rows = rows
        for i, t in ((3, 2.8), (4, 2.9)):
            clock = dict(sourceEarliest=t, sourceLatest=t, availableAt=t+.01)
            rows.append(dict(rows[0], frameId=f's:{i}', nearFrameId=f'n:{i}', extClock=clock,
                             nearClock=clock.copy(), decidedAt=t+.02, candidateVerifiedOffAt=2.73))
        self.raw = {}
        for i, row in enumerate(rows):
            f = dict(scene(sy=-130 if lateral or i < 2 else -50, ny=25, nx=-14 if lateral and i < 2 else 0),
                     sideTracking='paired_markers')
            row.update(features=f, eligibleActions=list(plan['profiles']), reason='visual_direction_gain')
            if i == 2:
                row.update(reason=reason, action='hold', modelAction='hold', motionDecision='planned_stop')
            elif lateral and i > 2:
                row.update(action='elbow/down', modelAction='elbow/down')
            row['previousPair'] = {k: rows[i-1][k] for k in (
                'frameId', 'nearFrameId', 'action', 'extClock', 'nearClock')} if i else None
            hashes = dict(side=checksum(row['frameId'].encode()), near=checksum(row['nearFrameId'].encode()))
            self.hashes['images'][row['frameId']] = hashes
            self.raw[row['frameId']] = deepcopy((f, None, hashes))
        self.write('plan.json', plan)
        self.write('actions.jsonl', actions)
        self.write('decisions.jsonl', rows)
        self.write('settled-pairs.jsonl', [self.receipt])
        for module in (refs, approach_feedback):
            self.enterContext(patch.object(module, 'images', side_effect=lambda *a: self.raw[a[-1]['frameId']]))
        self.enterContext(patch.object(SequenceApproachPolicy, 'observe', lambda _p, side, near: side))

    def write(self, name, value):
        path = Path(self.ref[name]) if name in self.ref else self.folder/name
        if name.endswith('.jsonl'):
            path.write_text(''.join(json.dumps(row)+'\n' for row in value))
        else:
            path.write_text(json.dumps(value))
        self.hashes[name] = checksum(path.read_bytes())
        if name == 'settled-pairs.jsonl':
            (self.folder/'settled-pairs.sha256').write_text(self.hashes[name])

    def test_original_capture_yields_only_two_verified_stationary_windows(self):
        self.build()
        self.assertEqual(refs.load_rows(dict(self.plan, motionReferences=[])), [])
        row, = refs.load_rows(self.plan)
        self.assertEqual(row, dict(trajectory='s', context=refs.context_key(self.source, 'elbow/down', 214.1),
                                   before=self.rows[:2], after=self.rows[-2:], dispatchAt=2., offAt=2.12,
                                   command=self.source['profiles']['elbow/down']['command']))
        self.assertEqual(ApproachPredictor([row]).evaluate()['groups'][0]['rows'], 1)
        del self.actions[0]['candidateShoulderDeg'], self.receipt['settledShoulderDeg']
        self.write('actions.jsonl', self.actions)
        self.write('settled-pairs.jsonl', [self.receipt])
        self.assertEqual(refs.load_rows(self.plan)[0]['context'], refs.context_key(self.source, 'elbow/down', 214.))

    def add_prediction(self):
        label = self.actions[0]['actionLabel']
        source = dict(self.source, motionReferences=[dict(folder='must-not-open')],
                      useDevicePoseLimits=True, poseAwareCandidates=True,
                      approachSelection=dict(excluded=[], stopAtSideWindow=True))
        self.plan['approachSelection'] = source['approachSelection']
        self.write('plan.json', source)
        self.actions[0]['approachPlanSha256'] = self.hashes['plan.json']
        self.write('actions.jsonl', self.actions)
        delta = dict(sx=0., sy=10., nx=0., ny=0.)
        if label == 'base/left':
            delta.update(sy=0., nx=10.)
        for row in self.rows[:2]:
            estimate = dict(status='predicted', gainPx=10., lowerPx=delta, upperPx=delta,
                            command=source['profiles'][label]['command'],
                            context=refs.context_key(source, label, 214.1), pose=dict(session='s', angle=214.1))
            scores = {label: 10.}
            if label != 'base/left':
                scores['wrist/down' if label == 'elbow/down' else 'elbow/down'] = 8.
            row.update(candidateShoulderDeg=214.1, motionEstimate=estimate, predictedGainsPx=scores, predictionHolds={})
        for row in self.rows[3:]:
            row['candidateShoulderDeg'] = 214.
        self.write('decisions.jsonl', self.rows)

    def collect(self, **extra):
        source = dict(self.source, referenceCollection=True, useDevicePoseLimits=True,
                      asyncActionLookup=True, overlapPoseWithCapture=True, ackAlignedGripperCapture=True,
                      poseAwareCandidates=True, approachSelection=dict(excluded=[], stopAtSideWindow=True), **extra)
        self.plan = dict(source, motionReferences=[self.ref])
        del self.plan['referenceCollection']
        self.write('plan.json', source)
        self.actions[0]['approachPlanSha256'] = self.hashes['plan.json']
        self.write('actions.jsonl', self.actions)
        for row in self.rows[:2]:
            row['candidateShoulderDeg'] = 214.1
        for row in self.rows[3:]:
            row['candidateShoulderDeg'] = 214.
        self.write('decisions.jsonl', self.rows)
        return source

    def test_first_lateral_collection_needs_plan_and_both_off_angles(self):
        self.build('base/left')
        self.collect()
        self.assertEqual(refs.load_rows(self.plan)[0]['command']['motor'], 5)
        for log, obj, field, value in (
                ('actions.jsonl', self.actions[0], 'approachPlanSha256', 'f'*64),
                ('actions.jsonl', self.actions[0], 'candidateShoulderDeg', None),
                ('decisions.jsonl', self.rows[0], 'candidateShoulderDeg', 214.),
                ('settled-pairs.jsonl', self.receipt, 'settledShoulderDeg', None)):
            data = {'decisions.jsonl': self.rows, 'actions.jsonl': self.actions,
                    'settled-pairs.jsonl': [self.receipt]}[log]
            with self.subTest(log=log, field=field), patch.dict(obj, {field: value}):
                self.write(log, data)
                with self.assertRaisesRegex(ValueError, 'motion_(start_pose|settled_pose|plan)_changed'):
                    refs.load_rows(self.plan)
            self.write(log, data)

    def test_collection_may_not_include_prediction_votes(self):
        self.build('base/left')
        self.collect()
        for field in ('motionEstimate', 'predictedGainsPx', 'predictionHolds'):
            with self.subTest(field=field), patch.dict(self.rows[0], {field: {}}):
                self.write('decisions.jsonl', self.rows)
                with self.assertRaisesRegex(ValueError, 'unexpected_motion_prediction'):
                    refs.load_rows(self.plan)

    def test_collection_cannot_be_relabelled_as_a_legacy_trial(self):
        self.build()
        source = self.collect()
        del source['referenceCollection']
        self.write('plan.json', source)
        with self.assertRaisesRegex(ValueError, 'motion_plan_changed'):
            refs.load_rows(self.plan)
        del self.actions[0]['approachPlanSha256']
        self.write('actions.jsonl', self.actions)
        self.rows[0]['motionEstimate'] = {}
        self.write('decisions.jsonl', self.rows)
        with self.assertRaisesRegex(ValueError, 'unexpected_motion_prediction'):
            refs.load_rows(self.plan)

    def v10_collection(self):
        from learning.dual_view_policy import VisualControl
        self.build('elbow/up')
        policy = refs.load_policy(dict(self.source, jointTiming=TIMINGS[10]))
        policy.stop_at_side_window = True
        policy.clearance_angles = [214., 214.1]
        policy.clearance_trials = [([edge(31)]*2, [edge(13, 17, 24)]*2, [edge(17)]*2)]
        source = self.collect(jointTiming=TIMINGS[10], preemptiveReferences=[dict(folder='must-not-open')])
        policy.clearance_digest = refs.digest(source['preemptiveReferences'])
        policy.clearance_commands = policy.clearance_frames = policy.clearance_images = frozenset()
        action = self.actions[0]
        action.update(clearanceReviewMs=440, earlyReviewMs=440, motionFeedback=[])
        for i, row in enumerate(self.rows):
            f = edge(30) if i < 2 else edge(30, 26) if i == 2 else edge(13, 17, 24)
            self.raw[row['frameId']] = (deepcopy(f), None, self.raw[row['frameId']][2])
            if i == 2:
                vote = approach_feedback.feedback_vote(policy, (f, None), row, label='elbow/up',
                        start=edge(30), cid=action['commandId'], ack=2.01)
            else:
                vote = policy.predict(f, None, eligible=row['eligibleActions'])
            row.update(vote)
            row.update(modelAction=row['action'], lastUnsafeHold=0., lastDissent={})
            if i:
                row['previousPair']['action'] = self.rows[i-1]['action']
        control = VisualControl(lambda: self.rows[2], .69, .69, clock=lambda: 2.07)
        check = control.feedback('elbow/up', 1.7, action['motionFeedback'], admitted_pair=self.rows[1],
                                 sequence_v2=True, edge_review=True, near_review_ms=440)
        self.assertEqual(check(action['action']['request'], 2.01), 'planned_stop')
        self.write('actions.jsonl', self.actions)
        self.write('decisions.jsonl', self.rows)
        return policy, source

    def test_v10_replays_same_calibration_without_loading_recursive_references(self):
        policy, source = self.v10_collection()
        with patch.object(refs, 'load_policy', side_effect=AssertionError('recursive load')):
            row, = refs.load_rows(self.plan, calibration=policy)
        self.assertEqual(row['context'], refs.context_key(source, 'elbow/up', 214.1))
        self.assertEqual(row['command'], source['profiles']['elbow/up']['command'])
        self.assertEqual(ApproachPredictor([row]).evaluate()['groups'][0]['rows'], 1)
        with self.assertRaisesRegex(ValueError, 'motion_calibration_required'):
            refs.load_rows(self.plan)
        self.actions[0]['earlyReviewMs'] = 441
        self.write('actions.jsonl', self.actions)
        with self.assertRaisesRegex(ValueError, 'v10_brake_changed'):
            refs.load_rows(self.plan, calibration=policy)

    def test_v10_rejects_v4_or_prediction_or_another_calibration(self):
        policy, source = self.v10_collection()
        for change in (dict(jointTiming=TIMINGS[4]), dict(motionReferences=[]),
                       dict(referenceCollection=False), dict(preemptiveReferences=[dict(folder='other')]),
                       dict(approachSelection=dict(excluded=['base/left'], stopAtSideWindow=True))):
            updated = dict(source, **change)
            self.write('plan.json', updated)
            self.actions[0]['approachPlanSha256'] = self.hashes['plan.json']
            self.write('actions.jsonl', self.actions)
            with self.subTest(change=change), self.assertRaises(ValueError):
                refs.load_rows(self.plan, calibration=policy)
            if 'preemptiveReferences' in change or 'approachSelection' in change:
                self.assertNotEqual(refs.context_key(source, 'elbow/up', 214.1),
                                    refs.context_key(updated, 'elbow/up', 214.1))

    def test_v10_rejects_shared_evidence_with_the_v4_calibration(self):
        policy, _ = self.v10_collection()
        for field, value in (('clearance_commands', self.actions[0]['commandId']),
                             ('clearance_frames', self.rows[0]['nearFrameId']),
                             ('clearance_images', self.hashes['images']['s:2']['side'])):
            with self.subTest(field=field), patch.object(policy, field, frozenset([value])):
                with self.assertRaisesRegex(ValueError, 'duplicate_motion_'):
                    refs.load_rows(self.plan, calibration=policy)
        policy.clearance_digest = '0'*64
        with self.assertRaisesRegex(ValueError, 'motion_calibration_required'):
            refs.load_rows(self.plan, calibration=policy)

    def test_v10_idle_snapshots_match_the_full_calibration_angle_range(self):
        policy, _ = self.v10_collection()
        policy.clearance_angles = [214., 214.3]
        sample = json.loads(Path(self.ref['before']).read_text())
        sample['state']['shoulderAngle']['angleDeg'] = 213.8
        self.write('before', sample)
        with self.assertRaisesRegex(ValueError, 'motion_calibration_pose_changed'):
            refs.load_rows(self.plan, calibration=policy)

    def test_prediction_chooses_second_candidate_and_settles_on_hold(self):
        self.build('wrist/down')
        self.add_prediction()
        for row in self.rows[3:]:
            row.update(action='hold', modelAction='hold', reason='motion_prediction_unverified')
        self.rows[4]['previousPair']['action'] = 'hold'
        self.write('decisions.jsonl', self.rows)
        result, = refs.load_rows(self.plan)
        self.assertEqual(result['command']['motor'], 2)
        self.assertEqual(result['after'][0]['action'], 'hold')
        self.rows[0]['predictedGainsPx']['elbow/down'] = 11.
        self.write('decisions.jsonl', self.rows)
        with self.assertRaisesRegex(ValueError, 'motion_candidate_changed'):
            refs.load_rows(self.plan)

    def test_prediction_command_types_are_bound_in_both_admission_pairs(self):
        self.build()
        self.add_prediction()
        for i in (0, 1):
            estimate = self.rows[i]['motionEstimate']
            estimate['command'] = dict(estimate['command'], percent=False)
            self.write('decisions.jsonl', self.rows)
            with self.subTest(changed=i+1), self.assertRaisesRegex(ValueError, 'motion_prediction_changed'):
                refs.load_rows(self.plan)

    def test_lateral_requires_recorded_settlement_and_bound_pose(self):
        self.build('base/left')
        with self.assertRaisesRegex(ValueError, 'settled_command_mismatch'):
            refs.load_rows(self.plan)
        self.add_prediction()
        row, = refs.load_rows(self.plan)
        self.assertEqual((row['command']['motor'], row['command']['pwm']), (5, 178))
        self.rows[4]['candidateShoulderDeg'] += .01
        self.write('decisions.jsonl', self.rows)
        with self.assertRaisesRegex(ValueError, 'motion_settled_pose_changed'):
            refs.load_rows(self.plan)

    def test_no_recursive_read_and_no_cross_camera_or_profile(self):
        self.build()
        self.add_prediction()
        self.assertEqual(len(refs.load_rows(self.plan)), 1)
        self.rows[1]['motionEstimate']['pose']['angle'] = 214.
        self.write('decisions.jsonl', self.rows)
        with self.assertRaisesRegex(ValueError, 'motion_prediction_changed'):
            refs.load_rows(self.plan)
        for change in (dict(preemptiveReferences=[]), dict(jointTiming=TIMINGS[10]),
                       dict(gripperBootId='other'), dict(scene={}), dict(gripperSerial={}),
                       dict(captureStorage='external')):
            self.write('plan.json', dict(self.source, **change))
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, 'motion_reference|motion_context'):
                refs.load_rows(self.plan)

    def test_each_log_snapshot_image_and_journal_is_bound(self):
        self.build()
        for name in set(self.hashes) - {'images'}:
            old = self.hashes[name]
            self.hashes[name] = '0'*64
            with self.subTest(name=name), self.assertRaises(ValueError):
                refs.load_rows(self.plan)
            self.hashes[name] = old
        for image in self.hashes['images'].values():
            for camera in ('near', 'side'):
                old = image[camera]
                image[camera] = '0'*64
                with self.assertRaisesRegex(ValueError, 'motion_image_changed'):
                    refs.load_rows(self.plan)
                image[camera] = old

    def test_duplicate_frame_session_changed_feature_and_symlink_rejected(self):
        self.build()
        with self.assertRaisesRegex(ValueError, 'duplicate_motion_session'):
            refs.load_rows(dict(self.plan, motionReferences=[self.ref]*2))
        self.raw['s:4'][0]['sx'] += 1
        with self.assertRaisesRegex(ValueError, 'motion_endpoint_changed'):
            refs.load_rows(self.plan)
        self.raw['s:4'][0]['sx'] -= 1
        same = self.raw['s:0'][2]['side']
        self.raw['s:4'][2]['side'] = self.hashes['images']['s:4']['side'] = same
        with self.assertRaisesRegex(ValueError, 'duplicate_motion_image'):
            refs.load_rows(self.plan)
        (self.folder/'external-stream').symlink_to(self.root/'missing')
        with self.assertRaisesRegex(ValueError, 'private_motion_reference_required'):
            refs.load_rows(self.plan)

    def test_rehashed_receipts_cannot_move_a_boundary_or_change_journal(self):
        self.build()
        for change in (dict(verifiedOffAt=2.70), dict(selectedAt=3.01), dict(settledShoulderDeg=215.)):
            self.write('settled-pairs.jsonl', [dict(self.receipt, **change)])
            with self.subTest(change=change), self.assertRaises(ValueError):
                refs.load_rows(self.plan)
        self.write('settled-pairs.jsonl', [self.receipt])
        self.actions[0]['action']['record']['state'] = 'cancelled'
        self.write('actions.jsonl', self.actions)
        with self.assertRaises(ValueError):
            refs.load_rows(self.plan)

    def test_m4_splits_the_pose_segment_but_only_with_new_settlement(self):
        self.build()
        down = dict(self.actions[0], actionLabel='shoulder/down')
        lateral = dict(self.actions[0], actionLabel='base/left', candidateShoulderDeg=213.3,
                       startPoseChecks=[dict(shoulderDeg=213.4), dict(shoulderDeg=213.3)])
        settled = dict(settledShoulderDeg=213.35)
        self.assertEqual(refs._angles([down, lateral], [settled, settled], 214., 213.4), [214.1, 213.3])
        for invalid in ({}, dict(settledShoulderDeg=214.), dict(settledShoulderDeg=212.)):
            with self.assertRaises(ValueError):
                refs._angles([down, lateral], [invalid, settled], 214., 213.4)

    def test_context_binds_start_angle_camera_model_and_braking(self):
        self.build()
        first = refs.context_key(self.plan, 'elbow/down', 214.)
        for change in (dict(external={}), dict(gripperBootId='other'), dict(responsePolicy=dict(sha256='1'*64)),
                       dict(approachSelection=dict(stopAtSideWindow=True)), dict(v2ReadStream=True)):
            other = refs.context_key(dict(self.plan, **change), 'elbow/down', 214.)
            self.assertNotEqual(first, other)
        self.assertNotEqual(first, refs.context_key(self.plan, 'elbow/down', 214.01))
        with self.assertRaisesRegex(ValueError, 'motion_calibration_required'):
            refs.load_rows(dict(self.plan, jointTiming=TIMINGS[10]))
