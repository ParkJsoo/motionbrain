"""모의 조회와 임시 원장·합성 파일로만 취소 증거 고정과 재검증을 시험한다."""
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
from hashlib import sha256
from io import StringIO
import json
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

from learning import v2_stream_evidence as proof
from learning.action_journal import BoundedActionJournal, ResolutionReader, journal_snapshot
from learning.m3_sequence_maintenance import append_maintenance, check_entry
from learning.artifacts import ArtifactStore, StorageError
from learning.joint_timing import ONSET_MS, PREEMPTIVE_PROFILE, SIDE_PROFILE, pulse_timing
from tests import test_v2_execution as v2
from tests import test_m3_sequence_maintenance as m3
from tests import test_v2_stream_maintenance as maintenance


def _pair(store, vote, index):
    session = store.root.name
    side, near = vote['extClock'], vote['nearClock']
    base = f'frame-{index:04d}'
    image = base+'.bgra.lzbitmap'
    side_sha = store._write('external-stream/'+image, f'raw-{index}'.encode())['sha256']
    meta = dict(sessionId=session, sourceFrameId=vote['frameId'], imageSha256=side_sha, pixelSha256='e'*64)
    meta_sha = store.write_json('external-stream/'+base+'.json', meta)['sha256']
    store.write_json(f'external-stream/host-ingress/{index:04d}.json', dict(
        frameId=vote['frameId'], frameIndex=index, metadataFile=base+'.json', metadataSha256=meta_sha,
        imageFile=image, imageSha256=side_sha, pixelSha256='e'*64, stdoutReadAt=side['availableAt'],
        sourceEarliest=side['sourceEarliest'], sourceLatest=side['sourceLatest']))
    # 서로 다른 촬영 번호와 회전된 집게 폴더를 쓴다.
    folder = f'capture-{index+8:04d}'
    base = ('gripper/' if index == 0 else 'gripper-02/')+folder+'/'
    image_sha = store._write(base+'esp32-frame.jpg', f'jpeg-{index}'.encode())['sha256']
    boot, seq = vote['nearFrameId'].split(':')
    headers = {'x-motionbrain-'+k: v for k, v in {
        'camera-boot-id':boot, 'captured-us':seq, 'capture-requested-us':str(int(seq)-1),
        'frame-id':vote['nearFrameId'], 'capture-mode':'after_request', 'clock-domain':'camera_boot_us',
        'timestamp-semantics':'first_dma_buffer'}.items()}
    receipt = dict(hostClockId=session, sessionId=session, sha256=image_sha, headers=headers,
                   requestStartedAt=near['sourceEarliest'], receivedAt=near['sourceLatest'],
                   persistedAt=near['availableAt'])
    receipt_sha = store.write_json(base+'esp32-frame.json', receipt)['sha256']
    record = dict(frame=dict(frameId=vote['nearFrameId']), hostClockId=session, persistedAt=near['availableAt'],
                  sourceEarliest=near['sourceEarliest'], sourceLatest=near['sourceLatest'])
    store.write_json(base+'source-binding.json', dict(record=record, folder=folder,
                                                     metadataSha256=receipt_sha, imageSha256=image_sha))


class EvidenceFixture(unittest.TestCase):
    http = False

    def setUp(self):
        fixture = maintenance.StreamMaintenanceTest()
        self.addCleanup(fixture.doCleanups)
        fixture.setUp()
        before = fixture.trial(second=True, http=self.http)
        self.path = Path(fixture.db.connection.execute('PRAGMA database_list').fetchone()[2]).resolve()
        self.prior = fixture.helper.prior
        self.request = fixture.db.records()[-1]['request']['action']
        fixture.db.close()
        self.root = self.path.parent
        self.enterContext(patch.object(proof, '_PRIVATE', self.root))
        self.clock = self.enterContext(patch.object(proof, 'time'))
        t = before['afterDisarm']['at']
        self.clock.monotonic.side_effect = [t, t+.2, t+.21, t+1, t+1.2]
        self.out = self.root/'verification'
        self.store = ArtifactStore(self.root/('a'*32))
        self.capture = self.store.root
        raw = json.dumps(before)
        for i in range(2):
            raw = raw.replace(f'"ext{i}"', f'"{self.capture.name}:{i}"')
            raw = raw.replace(f'"near{i}"', '"'+'b'*32+f':{100+i*2}"')
        before = json.loads(raw)
        self.host = before['hostAction']
        self.votes = before['captureDecisions']
        profiles = {k: v2.profile(k, 204 if k == 'base/right' else 178, pulse_timing(k)['durationMs'])
                    for k in ONSET_MS}
        self.plan = dict(v2.PLAN, controllerBootId=self.request['bootId'], gripperBootId='b'*32,
                         captureStorage='local', jointTiming=SIDE_PROFILE, overlapPoseWithCapture=True,
                         profiles=profiles, v2ReadStream=not self.http)
        self.store.write_json('plan.json', self.plan)
        self.store.write_json('actions.jsonl', self.host)
        self.write_votes(self.votes)
        for i, vote in enumerate(self.votes):
            _pair(self.store, vote, i)
        reader = self.reader = Mock(spec=ResolutionReader)
        reader.capability.return_value = before['capability']
        reader.outputs.return_value = before['outputs']
        reader.lookup.return_value = before['terminalRecord']
        post = before['afterDisarm']['state']
        reader.output_status.side_effect = [dict(post, uptimeMs=post['uptimeMs']-50), post,
                                            before['initialStatus'], before['outputStatus']]
        reader.idle_owners.return_value = before['owners']

    def write_votes(self, votes):
        (self.capture/'decisions.jsonl').write_bytes(b''.join((json.dumps(v)+'\n').encode() for v in votes))

    def bind_plan(self, plan):
        raw = json.dumps(plan).encode()
        self.host['approachPlanSha256'] = sha256(raw).hexdigest()
        (self.capture/'plan.json').write_bytes(raw)
        (self.capture/'actions.jsonl').write_text(json.dumps(self.host)+'\n')

    def approach(self, *, collect=False, v10=False):
        from learning.approach_references import context_key
        from learning.dual_view_capture import _previous_vote
        self.plan.update(external=dict(viewConfigurationId='mock'), scene=dict(object='sample'),
                         responsePolicy=dict(sha256='1'*64), maxActions=1,
                         approachSelection=dict(excluded=['elbow/down'], stopAtSideWindow=True))
        if collect:
            self.plan['referenceCollection'] = True
        else:
            self.plan['motionReferences'] = [dict(folder='do-not-open')]
        if v10:
            from tests.test_approach_contracts import edge
            self.plan.update(jointTiming=PREEMPTIVE_PROFILE, preemptiveReferences=[dict(folder='round-trip')])
            self.host['lookupProfile' if self.http else 'streamProfile'] = PREEMPTIVE_PROFILE
        self.host['candidateShoulderDeg'] = angle = 210.1
        label = self.host['actionLabel']
        for i, vote in enumerate(self.votes):
            vote.update(candidateShoulderDeg=angle, eligibleActions=sorted(set(self.plan['profiles'])-{'elbow/down'}))
            if v10:
                vote.update(features=edge(30), clearanceEstimate=dict(
                    netGainPx=13., side=.2, near=.3, drift=1., trials=[0], angles=[210., 210.1]))
            if not collect:
                vote['motionEstimate'] = dict(status='predicted', gainPx=12.+i,
                    pose=dict(session=self.capture.name, angle=angle), context=context_key(self.plan, label, angle),
                    command=deepcopy(self.plan['profiles'][label]['command']))
        self.votes[1]['previousPair'] = _previous_vote(self.votes[0], measure_m3=False, session=None,
            response=True, sequence_v2=True, candidates=True, agreement=False)
        self.bind_plan(self.plan)
        self.write_votes(self.votes)

    def save(self):
        return proof.save_after_disarm(self.reader, self.request, self.out)

    def preserve(self, sha):
        return proof.preserve_cancelled(self.reader, self.path, self.capture, self.out, sha)

    def recheck(self, sha):
        return proof.recheck_cancelled(self.path, self.capture, self.out, sha)

    def register(self, db, binding, boot='7'*32, armed=False):
        reader = m3.MaintenanceSequenceTests().powered_reader(boot)
        reader.idle_owners.return_value['leases'].update(opsArmed=armed, opsManual=1)
        with patch('learning.m3_maintenance.time.monotonic',
                   side_effect=[10., 10.01, 10.21, 10.5, 10.7, 10.8]):
            return append_maintenance(db, self.prior, reader, motor_disconnected=True, devices_connected=True,
                                      stream_evidence=(self.capture,self.out,binding))


class HttpEvidenceTests(EvidenceFixture):
    http = True

    def test_collection_and_prediction_require_exact_original_plan_bytes(self):
        self.approach(collect=True)
        sha = self.save()
        with self.assertRaisesRegex(ValueError, 'motion_plan_hash_changed'):
            (self.capture/'plan.json').write_bytes(json.dumps(self.plan).encode()+b' ')
            self.preserve(sha)
        stripped = dict(self.plan)
        del stripped['referenceCollection']
        (self.capture/'plan.json').write_text(json.dumps(stripped))
        with self.assertRaisesRegex(ValueError, 'motion_plan_missing'):
            self.preserve(sha)
        self.bind_plan(self.plan)
        without = dict(self.host)
        del without['approachPlanSha256']
        (self.capture/'actions.jsonl').write_text(json.dumps(dict(without, commandId='prior'))+'\n'
                                                  + json.dumps(self.host)+'\n')
        with self.assertRaisesRegex(ValueError, 'motion_plan_hash_changed'):
            self.preserve(sha)
        (self.capture/'actions.jsonl').write_text(json.dumps(without)+'\n')
        with self.assertRaisesRegex(ValueError, 'motion_plan_hash_changed'):
            self.preserve(sha)
        self.bind_plan(self.plan)
        changed = deepcopy(self.votes)
        changed[1]['candidateShoulderDeg'] = 210.2
        self.write_votes(changed)
        with self.assertRaisesRegex(ValueError, 'motion_prediction_changed'):
            self.preserve(sha)
        self.reader.lookup.assert_called_once_with(self.request)
        self.write_votes(self.votes)
        binding = self.preserve(sha)
        self.assertEqual(self.recheck(binding)['hostAction'], self.host)

    def test_predictive_http_requires_both_stationary_estimates_bound_to_request(self):
        self.approach()
        sha = self.save()
        for change in (lambda v: v.pop('motionEstimate'),
                       lambda v: v['motionEstimate'].update(gainPx=0.),
                       lambda v: v['motionEstimate']['pose'].update(session='other'),
                       lambda v: v['motionEstimate']['pose'].update(angle=210.2),
                       lambda v: v['motionEstimate']['command'].update(pwm=178),
                       lambda v: v['motionEstimate']['command'].update(percent=False),
                       lambda v: v['motionEstimate'].update(context='2'*64),
                       lambda v: v.update(candidateShoulderDeg=210.2),
                       lambda v: v.update(supervisedMotor=3),
                       lambda v: v.update(motionDecision='cancel'),
                       lambda v: v.update(modelAction='hold'),
                       lambda v: v['eligibleActions'].append('elbow/down')):
            for indices in ((0,), (1,), (0, 1)):
                votes = deepcopy(self.votes)
                for i in indices:
                    change(votes[i])
                self.write_votes(votes)
                with self.subTest(change=change, indices=indices), self.assertRaisesRegex(ValueError, 'motion_'):
                    self.preserve(sha)
        self.reader.lookup.assert_called_once_with(self.request)
        self.write_votes(self.votes)
        binding = self.preserve(sha)
        self.assertEqual(self.recheck(binding)['captureDecisions'], self.votes)

    def test_http_visual_cancel_with_outstanding_get_keeps_existing_procedure(self):
        legacy = m3.MaintenanceSequenceTests()
        self.addCleanup(legacy.doCleanups)
        legacy.setUp()
        before = legacy.cancelled_pulse()
        rows = legacy.db.records()
        self.assertTrue(rows[-1]['result']['lookupOutstandingAtCancel'])
        with self.assertRaisesRegex(ValueError, 'http_visual_cancel_requires_cancelled_before'):
            proof._originals(self.capture, rows[-1])
        self.assertFalse(legacy.maintain(m3.evidence('8'*32), cancelled_before=before)['executionAuthorized'])
        check_entry(legacy.db, '8'*32, 5)
        self.assertEqual(legacy.db.records(), rows)

    def test_http_proof_pins_transport_originals_and_replays_registered_history(self):
        sha = self.save()
        plan = self.capture/'plan.json'
        raw = plan.read_bytes()
        for change in (dict(v2ReadStream=True), dict(phase1M3Pilot=True), dict(asyncActionLookup=False)):
            plan.write_text(json.dumps(dict(self.plan, **change)))
            with self.assertRaises(ValueError):
                self.preserve(sha)
        plan.write_bytes(raw)
        binding = self.preserve(sha)
        self.assertEqual(self.recheck(binding)['hostAction'], self.host)
        db = BoundedActionJournal(self.path, 1000)
        self.addCleanup(db.close)
        rows = db.records()
        with self.assertRaises(ValueError):
            self.register(db, binding, armed=True)
        self.assertFalse(self.register(db, binding)['executionAuthorized'])
        check_entry(db, '7'*32, 5)
        self.assertEqual(db.records(), rows)
        self.assertEqual(db.reserve(rows[-1]['commandId'])[1], 'proposal_already_consumed')
        db.connection.execute('INSERT INTO action_history(command_id,before_json,after_json) '
                              'SELECT command_id,before_json,after_json FROM action_history '
                              'WHERE command_id=? ORDER BY id DESC LIMIT 1', (rows[-1]['commandId'],))
        with self.assertRaisesRegex(ValueError, 'v2_lookup_dispatch_changed'):
            check_entry(db, '7'*32, 5)


class StreamEvidenceTests(EvidenceFixture):
    def test_predictive_mbr1_rejects_removed_plan_or_changed_pose_before_io(self):
        self.approach()
        sha = self.save()
        plan = self.capture/'plan.json'
        for change in (lambda p: p.pop('motionReferences'), lambda p: p.update(motionReferences=[]),
                       lambda p: p.update(preemptiveReferences=[]), lambda p: p.update(scene={}),
                       lambda p: p['approachSelection'].update(excluded=['elbow/up'])):
            changed = deepcopy(self.plan)
            change(changed)
            plan.write_text(json.dumps(changed))
            with self.assertRaisesRegex(ValueError, 'motion_'):
                self.preserve(sha)
        plan.write_text(json.dumps(self.plan))
        actions = self.capture/'actions.jsonl'
        for change in (lambda h: h.pop('candidateShoulderDeg'),
                       lambda h: h.update(candidateShoulderDeg=210.2),
                       lambda h: h['startPoseChecks'][0].update(shoulderDeg=209.6)):
            changed = deepcopy(self.host)
            change(changed)
            actions.write_text(json.dumps(changed)+'\n')
            with self.assertRaisesRegex(ValueError, 'motion_'):
                self.preserve(sha)
        self.reader.lookup.assert_called_once_with(self.request)
        actions.write_text(json.dumps(self.host)+'\n')
        binding = self.preserve(sha)
        self.assertEqual(self.recheck(binding)['hostAction'], self.host)

    def test_v10_prediction_requires_separate_round_trip_and_transition_sessions(self):
        self.approach(v10=True)
        sha = self.save()
        for change in (dict(preemptiveReferences=[]), dict(motionReferences=[]),
                       dict(preemptiveReferences=self.plan['motionReferences']),
                       dict(preemptiveReferences=[dict(folder='other/do-not-open')]),
                       dict(motionReferences=[dict(folder=self.capture.name)]),
                       dict(motionReferences=self.plan['motionReferences']*2),
                       dict(preemptiveReferences=self.plan['preemptiveReferences']*2)):
            self.bind_plan(dict(self.plan, **change))
            with self.assertRaisesRegex(ValueError, 'motion_references_changed'):
                self.preserve(sha)
        # 계획과 호스트 해시를 함께 다시 써도 두 예측에 기록된 V4 왕복 근거가 다르다.
        self.bind_plan(dict(self.plan, preemptiveReferences=[dict(folder='another-round-trip')]))
        with self.assertRaisesRegex(ValueError, 'motion_prediction_changed'):
            self.preserve(sha)
        self.reader.lookup.assert_called_once_with(self.request)
        self.bind_plan(self.plan)
        binding = self.preserve(sha)
        self.assertEqual(self.recheck(binding)['hostAction'], self.host)

    def test_v10_collection_requires_round_trip_without_transition_or_prediction(self):
        self.approach(v10=True, collect=True)
        sha = self.save()
        for change in (lambda p: p.pop('preemptiveReferences'), lambda p: p.pop('approachSelection'),
                       lambda p: p.update(motionReferences=[dict(folder='other')]),
                       lambda p: p.update(referenceCollection=1)):
            changed = deepcopy(self.plan)
            change(changed)
            self.bind_plan(changed)
            with self.assertRaisesRegex(ValueError, 'motion_|invalid_reference_collection'):
                self.preserve(sha)
        self.bind_plan(self.plan)
        for key in ('motionEstimate', 'predictedGainsPx', 'predictionHolds'):
            self.write_votes([dict(self.votes[0], **{key: {}}), self.votes[1]])
            with self.assertRaisesRegex(ValueError, 'motion_prediction_changed'):
                self.preserve(sha)
        self.write_votes(self.votes)
        self.reader.lookup.assert_called_once_with(self.request)
        binding = self.preserve(sha)
        self.assertEqual(self.recheck(binding)['captureDecisions'], self.votes)

    def test_full_chain_with_real_journal_and_no_post_ack_frames(self):
        with journal_snapshot(self.path) as original:
            binding = self.preserve(self.save())
            before = self.recheck(binding)
            self.assertEqual(before['hostAction'], self.host)
            self.assertEqual(before['captureDecisions'], self.votes)
            self.assertEqual(before['hostAction']['observedRunningPairs'], 0)
            self.assertEqual(before['terminalRecord'], before['afterDisarm']['terminalRecord'])
            self.assertEqual(before['afterDisarm']['cursor'], len(before['outputs']['entries']))
            self.assertEqual([c[0] for c in self.reader.mock_calls],
                             ['capability','output_status','idle_owners','lookup','outputs',
                              'output_status','capability']*2)
            with journal_snapshot(self.path) as later:
                self.assertEqual(later, original)
                self.assertEqual(later[0][-1]['phase'], 'outcome_unknown')
        with self.assertRaises(StorageError):
            self.save()
        self.assertEqual(self.reader.lookup.call_count, 2)

    def test_cli_rejects_partial_or_powered_registration_before_io(self):
        from tools import maintain_m3_v2 as cli
        base = ['--journal', str(self.path), '--prior', str(self.root), '--post-sha256', '0'*64,
                '--append', '--controller-url', 'http://localhost', '--devices-connected']
        stream = ['--stream-capture', str(self.capture), '--stream-evidence', str(self.out),
                  '--stream-bindings-sha256', '1'*64]
        with patch.object(cli, 'private_existing') as opened, patch.object(cli, 'ResolutionReader') as reader:
            for args in (['--motor-disconnected', *stream[:-2]],
                         ['--powered-idle-boot', '7'*32, '--attended', *stream]):
                with redirect_stderr(StringIO()), self.assertRaises(SystemExit) as err:
                    cli.main(base+args)
                self.assertEqual(err.exception.code, 2)
            opened.assert_not_called()
            reader.assert_not_called()

    def test_cli_registers_separate_stream_proof_without_replacing_cancelled_row(self):
        from tools import maintain_m3_v2 as cli
        binding = self.preserve(self.save())
        reader = m3.MaintenanceSequenceTests().powered_reader('7'*32)
        reader.idle_owners.return_value['leases'].update(opsArmed=False, opsManual=1)
        with patch.object(cli, 'private_existing', side_effect=lambda p: p), \
                patch.object(cli, 'load_prior', return_value=self.prior), \
                patch.object(cli, 'ResolutionReader', return_value=reader), \
                patch('learning.m3_maintenance.time.monotonic',
                      side_effect=[10., 10.01, 10.21, 10.5, 10.7, 10.8]), redirect_stdout(StringIO()) as out:
            cli.main(['--journal', str(self.path), '--prior', str(self.root), '--post-sha256', '0'*64,
                      '--append', '--controller-url', 'http://localhost', '--devices-connected',
                      '--motor-disconnected', '--stream-capture', str(self.capture),
                      '--stream-evidence', str(self.out), '--stream-bindings-sha256', binding])
        self.assertFalse(json.loads(out.getvalue())['executionAuthorized'])
        with journal_snapshot(self.path) as (rows, _, _):
            self.assertEqual(rows[-1]['phase'], 'outcome_unknown')

    def test_registration_requires_unchanged_originals_and_new_off_boot(self):
        binding = self.preserve(self.save())
        db = BoundedActionJournal(self.path, 1000)
        self.addCleanup(db.close)
        rows = db.records()
        with self.assertRaises(ValueError):
            self.register(db, binding, boot=self.request['bootId'])
        with self.assertRaises(ValueError):
            self.register(db, binding, armed=True)
        with self.assertRaises(ValueError):
            self.register(db, '0'*64)
        raw = self.capture/'external-stream/frame-0001.bgra.lzbitmap'
        original = raw.read_bytes()
        raw.write_bytes(original+b'!')
        with self.assertRaises(ValueError):
            self.register(db, binding)
        raw.write_bytes(original)
        self.assertFalse(self.register(db, binding)['executionAuthorized'])
        check_entry(db, '7'*32, 5)
        self.assertEqual(db.reserve(rows[-1]['commandId'])[1], 'proposal_already_consumed')
        self.assertEqual(db.records(), rows)
        self.assertEqual(rows[-1]['phase'], 'outcome_unknown')
        db.connection.execute('INSERT INTO action_history(command_id,before_json,after_json) '
                              'SELECT command_id,before_json,after_json FROM action_history '
                              'WHERE command_id=? ORDER BY id DESC LIMIT 1', (rows[-1]['commandId'],))
        with self.assertRaisesRegex(ValueError,'v2_lookup_dispatch_changed'):
            check_entry(db, '7'*32, 5)

    def test_selects_all_late_decisions_in_order_and_ignores_idle_tail(self):
        late = dict(self.votes[-1], activeCommandId=self.host['commandId'],
                    frameId=self.capture.name+':2', nearFrameId='b'*32+':104',
                    decidedAt=self.votes[-1]['decidedAt']+.2)
        _pair(self.store, late, 2)
        self.write_votes(self.votes+[late, dict(late, activeCommandId=None, frameId='unused', nearFrameId='later')])
        with journal_snapshot(self.path) as (rows, _, _):
            self.assertEqual(proof._originals(self.capture, rows[-1])[1], self.votes+[late])

    def test_tamper_after_binding_is_detected_without_get(self):
        binding = self.preserve(self.save())
        calls = len(self.reader.mock_calls)
        for file in (self.capture/'plan.json', self.capture/'actions.jsonl', self.capture/'decisions.jsonl',
                     self.capture/'external-stream/frame-0001.bgra.lzbitmap',
                     self.capture/'gripper-02/capture-0009/esp32-frame.jpg',
                     self.out/'after-disarm.json', self.out/'pre-reboot/cancelled-before.json',
                     self.out/'pre-reboot/bindings.json'):
            old = file.read_bytes()
            file.write_bytes(old+b' ')
            with self.subTest(file=file), self.assertRaises(ValueError):
                self.recheck(binding)
            file.write_bytes(old)
        self.assertEqual(len(self.reader.mock_calls), calls)

    def test_mismatched_plan_or_camera_boot_blocks_reboot_evidence(self):
        sha = self.save()
        for change in (dict(controllerBootId='f'*32), dict(gripperBootId='f'*32),
                       dict(v2ReadStream=False), dict(jointTiming=PREEMPTIVE_PROFILE)):
            (self.capture/'plan.json').write_text(json.dumps(dict(self.plan, **change)))
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.preserve(sha)
        self.reader.lookup.assert_called_once_with(self.request)

    def test_disconnect_or_owner_never_retries(self):
        self.reader.idle_owners.return_value['leases']['motors'][0]['active'] = True
        with self.assertRaises(ValueError):
            self.save()
        self.reader.lookup.assert_not_called()
        self.reader.idle_owners.return_value['leases']['motors'][0]['active'] = False
        self.reader.lookup.side_effect = TimeoutError
        self.clock.monotonic.side_effect = [33.]
        with self.assertRaises(TimeoutError):
            proof.save_after_disarm(self.reader, self.request, self.root/'other')
        self.reader.lookup.assert_called_once_with(self.request)
        self.reader.outputs.assert_not_called()

    def test_reboot_cannot_be_bound(self):
        sha = self.save()
        self.reader.capability.return_value = dict(self.reader.capability.return_value, bootId='1'*32)
        with self.assertRaisesRegex(ValueError, 'idle_boot_required'):
            self.preserve(sha)
        self.assertFalse((self.out/'pre-reboot/bindings.json').exists())

    def test_disarm_ring_changes_without_cursor_change(self):
        sha = self.save()
        self.reader.outputs.return_value['entries'][0]['atMs'] += 1
        with self.assertRaisesRegex(ValueError, 'post_disarm_evidence_changed'):
            self.preserve(sha)
        self.assertFalse((self.out/'pre-reboot/bindings.json').exists())

    def test_pre_reboot_rejects_log_or_frame_substitution_before_get(self):
        sha = self.save()
        for votes in (self.votes[1:], self.votes[:2]+self.votes, self.votes[::-1]):
            self.write_votes(votes)
            with self.assertRaises(ValueError):
                self.preserve(sha)
        path = self.capture/'external-stream/frame-0001.bgra.lzbitmap'
        self.write_votes(self.votes)
        path.rename(self.root/'other')
        path.symlink_to(self.root/'other')
        with self.assertRaises(OSError):
            self.preserve(sha)
        self.reader.lookup.assert_called_once_with(self.request)
