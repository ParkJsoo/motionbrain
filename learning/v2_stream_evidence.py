"""DISARM 후의 GET 증거와 취소 정비용 원본을 보존한다. 동작과 정비 등록은 하지 않는다.

대상은 MBR1 취소와 HTTP v2 조회 실패 취소다. HTTP known_terminal은 기존 cancelled_before를 사용한다.
새 출력 디렉터리와 종료된 실행기의 세션 디렉터리만 사용한다. 반환한 SHA-256은
별도로 보존하고 재부팅 전과 등록 전에 recheck_cancelled로 다시 대조한다.
"""
from contextlib import closing, contextmanager
from hashlib import sha256
import os
from pathlib import Path
import re
import sqlite3
import stat
import time
from types import SimpleNamespace

from learning.action_execution import SEQUENCE_V2, canonical_request, checked_record, finite, output_snapshot_cursor
from learning.action_journal import ResolutionReader, digest, journal_snapshot, validate_row
from learning.artifacts import ArtifactStore, _decode_json, _parent_fd
from learning.m3_maintenance import AFTER_SCHEMA, _idle, _require, _uptime
from learning.m3_sequence_maintenance import _idle_capability, verify_cancelled_before
from learning.v2_read_stream import check_owners
from learning.v2_lookup_maintenance import timed_lookup
from learning.v2_stream_maintenance import check_stream_plan, http_receipts_enabled

_PRIVATE = Path(__file__).resolve().parents[1] / '.local'


def _private(path):
    path = Path(path).absolute()
    _require(path.is_relative_to(_PRIVATE) and path == path.resolve(), 'private_local_evidence_required')
    return path


def _raw(root, name):
    # 외장 보관용 별칭도 열지 않는다. 디렉터리와 파일을 각각 링크 없이 연다.
    parent, leaf = _parent_fd(root, name)
    try:
        fd = os.open(leaf, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=parent)
        with os.fdopen(fd, 'rb') as f:
            _require(stat.S_ISREG(os.fstat(fd).st_mode), 'regular_evidence_required')
            return f.read()
    finally:
        os.close(parent)


def _pinned(root, name, expected):
    data = _raw(root, name)
    _require(sha256(data).hexdigest() == expected, 'evidence_digest_changed')
    return _decode_json(data)


def _sample(reader, request):
    _require(isinstance(reader, ResolutionReader), 'resolution_reader_required')
    req = canonical_request(request)
    boot = req['bootId']
    start = time.monotonic()
    cap = reader.capability()
    _require(cap['bootId'] == boot and cap['active'] is False, 'idle_boot_required')
    first = reader.output_status()
    owners = reader.idle_owners()
    check_owners(owners, boot)
    raw = reader.lookup(req)
    record = checked_record(raw, req)
    _require(record['outputOff'] and record['state'] in ('completed', 'cancelled')
             and 'cancelApplied' not in raw, 'stopped_record_required')
    _idle_capability(cap, boot, record['ordinal'], cancelled=record['state'] == 'cancelled')
    ring = reader.outputs()
    cursor = output_snapshot_cursor(ring)
    last = reader.output_status()
    final = reader.capability()
    duration = time.monotonic() - start
    _require(0 < duration <= 4 and ring['bootId'] == boot and digest(cap) == digest(final),
             'stationary_sample_changed')
    _uptime(_idle(first, boot, cursor), _idle(last, boot, cursor), duration)
    return dict(schemaVersion=AFTER_SCHEMA, initialCapability=cap, initialStatus=first, owners=owners,
                terminalRecord=raw, outputs=ring, outputStatus=last, capability=final,
                readDurationSeconds=duration)


def save_after_disarm(reader, request, output_dir):
    """별도로 DISARM을 확인한 직후 한 번 호출한다. 새 폴더에 쓴 파일의 해시를 반환한다."""
    store = ArtifactStore(_private(output_dir))
    data = _sample(reader, request)
    post = dict(at=time.monotonic(), boot=request['bootId'], cap=data['capability'],
                ring=data['outputs'], cursor=output_snapshot_cursor(data['outputs']),
                state=data['outputStatus'], owners=data['owners'], terminalRecord=data['terminalRecord'])
    return store.write_json('after-disarm.json', post)['sha256']


def _verify_clock(clock, source, available, at):
    times = [clock[k] for k in ('sourceEarliest', 'sourceLatest', 'availableAt')]
    _require(all(map(finite, times)) and 0 <= times[0] <= times[1] <= times[2] <= at
             and times == [source['sourceEarliest'], source['sourceLatest'], source[available]],
             'frame_clock_changed')


def _reference_sessions(plan, session, predicted):
    """V10 전이와 V4 왕복은 서로 다른 촬영에서 얻어야 한다. 경로는 열지 않는다."""
    from learning.joint_timing import PREEMPTIVE_PROFILE

    names = ['motionReferences'] if predicted else []
    if plan['jointTiming'] == PREEMPTIVE_PROFILE:
        names.append('preemptiveReferences')
    else:
        _require('preemptiveReferences' not in plan, 'motion_references_changed')
    seen = {session}
    for name in names:
        refs = plan.get(name)
        _require(isinstance(refs, list) and refs, 'motion_references_changed')
        for ref in refs:
            _require(isinstance(ref, dict) and isinstance(ref.get('folder'), str), 'motion_references_changed')
            key = Path(ref['folder']).name
            _require(key and key not in seen, 'motion_references_changed')
            seen.add(key)


def _approach(plan, session, request, host, pair):
    """예측과 수집의 공통 진입 근거를 대조한다. 참조 파일을 다시 열거나 결과를 학습하지 않는다."""
    from learning.approach_outcome import same_prediction
    from learning.approach_references import context_key
    from learning.approach_selection import approach_mode, exclusions
    from learning.close_gate import stationary
    from learning.dual_view_policy import VisualControl, stable_sequence_pair, usable
    from learning.joint_timing import check_joint_timing

    predicted = approach_mode(plan) == 'prediction'
    _reference_sessions(plan, session, predicted)
    label, angle = host['actionLabel'], host.get('candidateShoulderDeg')
    allowed = set(plan['profiles']) - exclusions(plan)
    checks = host.get('startPoseChecks')
    _require(isinstance(checks, list) and len(checks) >= 2 and all(isinstance(c, dict) for c in checks),
             'motion_pose_changed')
    angles = [angle, *(c.get('shoulderDeg') for c in checks)]
    _require(label in allowed and all(finite(a) and 0 < a < 360 for a in angles)
             and max(angles)-min(angles) <= .4,
             'motion_pose_changed')
    command = {k: v for k, v in request.items() if k not in ('bootId', 'commandId')}
    menu = pair[0].get('eligibleActions')
    catalog = SimpleNamespace(timings=check_joint_timing(plan, plan['profiles']))
    _require(isinstance(menu, list) and len(menu) == len(allowed)
             and all(isinstance(k, str) for k in menu) and set(menu) == allowed
             and digest(command) == digest(plan['profiles'][label]['command'])
             and all(v.get('action') == v.get('modelAction') == label and stationary(v) for v in pair)
             and VisualControl._independent(*pair) and stable_sequence_pair(catalog, *pair),
             'motion_prediction_changed')
    for vote in pair:
        _require(vote.get('eligibleActions') == menu
                 and vote['candidateVerifiedOffAt'] == host['offConfirmedAt']
                 and usable(vote, host['offConfirmedAt'], checks[-1]['offConfirmedAt'], plan['maxAge'], plan['maxSkew'])
                 and digest(vote.get('candidateShoulderDeg')) == digest(angle), 'motion_prediction_changed')
    if not predicted:
        return
    _require(same_prediction(*pair), 'motion_prediction_changed')
    context = context_key(plan, label, angle)
    pose = dict(session=session, angle=angle)
    for vote in pair:
        estimate = vote['motionEstimate']
        _require(digest(estimate['pose']) == digest(pose)
                 and digest(estimate['command']) == digest(command)
                 and estimate['context'] == context, 'motion_prediction_changed')


def _originals(folder, row):
    """호스트 로그 전체와 해당 명령의 두 진입 쌍부터 마지막 구동 판독까지 고정한다."""
    files = {}

    def read(name, expected=None):
        raw = _raw(folder, name)
        actual = sha256(raw).hexdigest()
        _require(raw and (expected is None or actual == expected), 'source_hash_changed')
        files[name] = actual
        return raw

    def lines(name):
        raw = read(name)
        _require(raw.endswith(b'\n'), 'incomplete_host_log')
        return [_decode_json(line) for line in raw.splitlines()]

    plan = _decode_json(read('plan.json'))
    if row['phase'] == 'known_terminal' and plan.get('v2ReadStream', False) is False:
        raise ValueError('http_visual_cancel_requires_cancelled_before')
    check_stream_plan(plan, plan['profiles'])
    actions = lines('actions.jsonl')
    host = actions[-1]
    cid = row['commandId']
    http = row['result'].get('lookupFailure', {}).get('stage') == 'http-v2'
    route = (http_receipts_enabled(plan, plan['profiles']) and host.get('lookupProfile') == plan['jointTiming']
             if http else plan.get('v2ReadStream') is True and host.get('streamProfile') == plan['jointTiming'])
    _require(route and not ('streamProfile' in host and 'lookupProfile' in host)
             and plan['controllerProfile'] == SEQUENCE_V2
             and plan['controllerBootId'] == row['request']['action']['bootId'], 'stream_plan_changed')
    _require(host['commandId'] == cid and sum(a['commandId'] == cid for a in actions) == 1
             and digest({k: host[k] for k in row['result']}) == digest(row['result']),
             'last_host_action_changed')
    votes = lines('decisions.jsonl')
    ids = [[v['frameId'], v['nearFrameId']] for v in votes]
    pairs = host['admissionPairs']
    _require(len(pairs) == 2 and all(ids.count(p) == 1 for p in pairs), 'admission_pairs_missing')
    start = ids.index(pairs[0])
    active = [i for i, v in enumerate(votes) if v.get('activeCommandId') == cid]
    stop = active[-1] + 1 if active else start + 2
    _require(ids[start:start+2] == pairs and active == list(range(start+2, stop))
             and not any(v.get('activeCommandId') for v in votes[start:start+2]),
             'decision_order_changed')
    selected = votes[start:stop]
    _require(all(finite(v['decidedAt']) for v in selected)
             and all(a['decidedAt'] < b['decidedAt'] for a, b in zip(selected, selected[1:]))
             and len({f for p in ids[start:stop] for f in p}) == 2*len(selected),
             'duplicate_or_reordered_frame')
    if 'motionReferences' not in plan:
        _require(not any(k in v for v in votes for k in ('motionEstimate', 'predictedGainsPx', 'predictionHolds')),
                 'motion_prediction_changed')
    if 'motionReferences' in plan or 'referenceCollection' in plan:
        _require(all(a.get('approachPlanSha256') == files['plan.json'] for a in actions), 'motion_plan_hash_changed')
        _approach(plan, folder.name, row['request']['action'], host, selected[:2])
    else:
        _require(not any('approachPlanSha256' in a for a in actions), 'motion_plan_missing')

    near = {}
    for block in folder.iterdir():
        if not re.fullmatch(r'gripper(?:-[0-9]{2,})?', block.name):
            continue
        _private(block)
        for item in block.iterdir():
            if not re.fullmatch(r'capture-[0-9]{4}', item.name):
                continue
            prefix = f'{block.name}/{item.name}/'
            try:
                binding = _decode_json(read(prefix+'source-binding.json'))
            except FileNotFoundError:
                continue  # 마지막 미완성 촬영을 판독에 사용하지 않는다.
            key = binding['record']['frame']['frameId']
            _require(key not in near and binding['folder'] == item.name, 'duplicate_gripper_binding')
            near[key] = prefix, binding

    for v in selected:
        session, number = v['frameId'].rsplit(':', 1)
        _require(session == folder.name and re.fullmatch(r'[1-9][0-9]*|0', number), 'wrong_capture_session')
        index = f'{int(number):04d}'
        side = 'external-stream/'
        ingress = _decode_json(read(side+f'host-ingress/{index}.json'))
        _require(ingress['frameId'] == v['frameId'] and ingress['frameIndex'] == int(number)
                 and ingress['imageFile'] == f'frame-{index}.bgra.lzbitmap'
                 and ingress['metadataFile'] == f'frame-{index}.json', 'wrong_side_frame')
        meta = _decode_json(read(side+ingress['metadataFile'], ingress['metadataSha256']))
        _require(meta['sessionId'] == session and meta['sourceFrameId'] == v['frameId']
                 and meta['imageSha256'] == ingress['imageSha256']
                 and meta['pixelSha256'] == ingress['pixelSha256'], 'side_metadata_changed')
        read(side+ingress['imageFile'], ingress['imageSha256'])
        _verify_clock(v['extClock'], ingress, 'stdoutReadAt', v['decidedAt'])

        key = v['nearFrameId']
        _require(key in near, 'gripper_binding_missing')
        prefix, binding = near[key]
        record = binding['record']
        read(prefix+'esp32-frame.jpg', binding['imageSha256'])
        receipt = _decode_json(read(prefix+'esp32-frame.json', binding['metadataSha256']))
        _require(receipt['sessionId'] == receipt['hostClockId'] == record['hostClockId'] == session
                 and receipt['sha256'] == binding['imageSha256']
                 and receipt['requestStartedAt'] == record['sourceEarliest']
                 and receipt['receivedAt'] == record['sourceLatest']
                 and receipt['persistedAt'] == record['persistedAt'], 'gripper_receipt_changed')
        _verify_clock(v['nearClock'], record, 'persistedAt', v['decidedAt'])
        from learning.gripper_camera_dataset import _http_source
        boot, _, captured = _http_source(receipt)
        _require(boot == plan['gripperBootId'] and key == f'{boot}:{captured}', 'wrong_http_frame')
    return host, selected, files


@contextmanager
def _journal(path):
    path = _private(path)
    _private(str(path)+'.lock')
    with journal_snapshot(path) as (rows, res, exists), closing(
            sqlite3.connect(path.as_uri()+'?mode=ro', uri=True)) as db:
        _require(exists and rows and rows[-1]['result']['cancelConfirmed'] is True, 'confirmed_cancel_required')
        yield db, rows, res


def _check(db, rows, res, before, post):
    boot = validate_row(rows[-1])['bootId']
    check_owners(post['owners'], boot)
    check_owners(before['owners'], boot)
    _require(post['boot'] == boot and post['cursor'] == output_snapshot_cursor(post['ring'])
             and digest(post) == digest(before['afterDisarm'])
             and digest(post['terminalRecord']) == digest(before['terminalRecord'])
             and digest(post['cap']) == digest(before['capability'])
             and digest(post['ring']) == digest(before['outputs'])
             and _idle(post['state'], boot, post['cursor']) < before['initialStatus']['uptimeMs'],
             'post_disarm_evidence_changed')
    verify_cancelled_before(db, rows, res, before)


def preserve_cancelled(reader, journal_path, capture_dir, output_dir, after_sha256):
    """재부팅 전 MBR1 취소·HTTP v2 조회 실패 취소 원본을 확인하고 bindings.json 해시를 반환한다."""
    out = _private(output_dir)
    post = _pinned(out, 'after-disarm.json', after_sha256)
    with _journal(journal_path) as (db, rows, res):
        request = validate_row(rows[-1])
        _require(post['terminalRecord']['commandId'] == request['commandId'], 'last_command_changed')
        host, selected, files = _originals(_private(capture_dir), rows[-1])
        store = ArtifactStore(out/'pre-reboot')
        before = _sample(reader, request)
        before.update(afterDisarm=post, hostAction=host, captureDecisions=selected)
        saved = store.write_json('cancelled-before.json', before)
        _check(db, rows, res, before, post)
        return store.write_json('bindings.json', dict(
            afterSha256=after_sha256, beforeSha256=saved['sha256'], files=files,
            rowsSha256=digest(rows), resolutionsSha256=digest(res)))['sha256']


def recheck_cancelled(journal_path, capture_dir, output_dir, bindings_sha256):
    """원본·원장·두 정지 관측을 오프라인 재검증한다. 원장 등록·변경은 하지 않는다."""
    with _journal(journal_path) as (db, rows, res):
        return verify_sources(db, rows, res, capture_dir, output_dir, bindings_sha256)


def verify_sources(db, rows, res, capture_dir, output_dir, bindings_sha256):
    """등록 트랜잭션의 원장 잠금을 그대로 사용한다."""
    _require(rows and rows[-1]['result'].get('cancelConfirmed') is True and (
             rows[-1]['phase'] == 'known_terminal' or timed_lookup(rows[-1])),
             'stream_cancel_required')
    out = _private(output_dir)
    bindings = _pinned(out/'pre-reboot', 'bindings.json', bindings_sha256)
    before = _pinned(out/'pre-reboot', 'cancelled-before.json', bindings['beforeSha256'])
    post = _pinned(out, 'after-disarm.json', bindings['afterSha256'])
    host, selected, files = _originals(_private(capture_dir), rows[-1])
    _require(bindings['rowsSha256'] == digest(rows) and bindings['resolutionsSha256'] == digest(res)
             and bindings['files'] == files and digest(host) == digest(before['hostAction'])
             and digest(selected) == digest(before['captureDecisions']), 'cancel_sources_changed')
    _check(db, rows, res, before, post)
    return before
