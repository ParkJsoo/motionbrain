"""대상 원장과 M3 정비 전후의 읽기 전용 증거를 결합한다. 구동 권한을 만들지 않는다."""
import hashlib

from learning.action_journal import digest, journal_snapshot, readiness
from learning.artifacts import _decode_json
from learning.m3_maintenance import collect_after, validate_after, validate_before


def read_before(path, expected_sha256):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != expected_sha256:
        raise ValueError('maintenance_file_changed')
    return _decode_json(raw)


def verify_before(rows, resolutions, before):
    """마지막 한 건 외의 차단점이나 증거 채취 후 추가된 명령은 허용하지 않는다."""
    state = readiness(rows, resolutions)
    if (not rows or before.get('snapshotSha256') != state['snapshotSha256']
            or before.get('resolutionSnapshotSha256') != state['resolutionSnapshotSha256']
            or rows[-1]['commandId'] in resolutions
            or state['blockers'] != [dict(commandId=rows[-1]['commandId'],
                                          reason='unresolved_outcome_unknown')]):
        raise ValueError('maintenance_journal_changed_or_not_isolated')
    return validate_before(rows[-1], before)


def verify_after(rows, resolutions, before, after):
    prior = verify_before(rows, resolutions, before)
    boot = validate_after(after, prior['bootId'])
    if any(row['request']['action']['bootId'] == boot for row in rows):
        raise ValueError('maintenance_boot_already_seen')
    return boot


def inspect_maintenance(journal, before, reader=None):
    """기존 원장을 공유 잠금으로 읽는다. 새 부팅 조회를 요청해도 원장은 그대로 둔다."""
    with journal_snapshot(journal) as (rows, resolutions, exists):
        if not exists:
            raise ValueError('journal_missing')
        verify_before(rows, resolutions, before)
        report = dict(beforeCanonicalSha256=digest(before), originalOutcome='outcome_unknown',
                      journalChanged=False, executionAuthorized=False, trainingEligible=False,
                      after=None)
        if reader is not None:
            after = collect_after(reader)
            verify_after(rows, resolutions, before, after)
            report['after'] = after
        return report
