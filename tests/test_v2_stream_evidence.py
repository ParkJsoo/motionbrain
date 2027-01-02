"""모의 조회와 임시 원장·합성 파일로만 취소 증거 고정과 재검증을 시험한다."""
from contextlib import redirect_stderr, redirect_stdout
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
