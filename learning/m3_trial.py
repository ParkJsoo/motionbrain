"""한 부팅의 한 계측만 심사한다. 기존 명령의 결과와 일반 구동 잠금은 유지한다."""
from copy import deepcopy

from learning.action_journal import digest, validate_row
from learning.m3_maintenance_review import verify_after

RETURN_PURPOSE = 'supervised_m3_return_v1'
SAMPLE_PURPOSE = 'supervised_m3_sample_v1'
RECOVERY_PURPOSE = 'supervised_m3_recovery_v1'
RESAMPLE_PURPOSE = 'supervised_m3_resample_v1'

# 같은 프로필을 쓰더라도 선행 이력과 영상 경로가 다르다. 임의 반복은 허용하지 않는다.
_STEPS = (None, RETURN_PURPOSE, SAMPLE_PURPOSE, RECOVERY_PURPOSE, RESAMPLE_PURPOSE)
_RISES = (RETURN_PURPOSE, RECOVERY_PURPOSE)
_SAMPLES = (SAMPLE_PURPOSE, RESAMPLE_PURPOSE)


def verify_pose(before, *statuses):
    from learning.supervised_transport import SequencePort
    angle = before['readReceipts'][-1]['json']['shoulderAngle']['angleDeg']
    for status in statuses:
        if (status['shoulderAngle']['active'] is not False
                or abs(SequencePort._shoulder_angle(status, boundary_margin=0) - angle) > .5):
            raise ValueError('m3_shoulder_pose_changed')


def trial_request(boot, *, returning=False, sampling=False):
    from learning.action_execution import canonical_request, M3_RETURN_PREFIX, M3_OUTPUT_PREFIX, M3_SAMPLE_PREFIX
    if returning and sampling:
        raise ValueError('measurement_profile_ambiguous')
    prefix, pwm = (M3_RETURN_PREFIX, -178) if returning else (M3_OUTPUT_PREFIX, 178)
    if sampling:
        prefix = M3_SAMPLE_PREFIX
    return canonical_request(dict(bootId=boot, commandId=prefix+boot, kind='pulse',
                                  motor=3, pwm=pwm, durationMs=1200, percent=0, targetDegrees=0))


def verify_isolated_trial(rows, resolutions, proof):
    """정비 전 원장과 새 부팅에 묶는다. 미결 이후 다른 제안이 생기면 재사용할 수 없다."""
    return _verify(rows, resolutions, proof, None)


def verify_return_trial(rows, resolutions, proof):
    """검증된 단발 하강 직후의 별도 상승만 심사한다. 재하강이나 두 번째 상승은 없다."""
    return _verify(rows, resolutions, proof, RETURN_PURPOSE)


def verify_sample_trial(rows, resolutions, proof):
    """두 번의 종료와 새 전용 부팅을 모두 대조한 별도 자세의 표본 한 건."""
    return _verify(rows, resolutions, proof, SAMPLE_PURPOSE)


def verify_recovery_trial(rows, resolutions, proof):
    """세 번째 취소가 확인된 경우에만 별도 부팅의 새 자세 상승을 심사한다."""
    return _verify(rows, resolutions, proof, RECOVERY_PURPOSE)


def verify_resample_trial(rows, resolutions, proof):
    """새 자세 상승을 확인한 뒤 또 다른 부팅에서 하강 한 건만 심사한다."""
    return _verify(rows, resolutions, proof, RESAMPLE_PURPOSE)


def verify_sample_entry(rows, resolutions, proof, *, prior, request, events_raw, post):
    """ARM 전 촬영 중단만 허용한다. 호출부가 보존 원본의 해시와 새 승인을 별도 확인한다."""
    return _prearm_failure(rows, resolutions, proof, prior, request, events_raw, post, powered=False)


def verify_registered_entry(rows, resolutions, proof, *, first, second):
    """두 IDLE 중단 사이를 포함해 동일 요청·부팅·원장의 연속성을 검증한다."""
    from learning.artifacts import _decode_json
    original = verify_sample_entry(rows, resolutions, second['prior'], **first)
    if (_decode_json(first['events_raw'])['session'] == _decode_json(second['events_raw'])['session']
            or digest(original) != digest(second['request'])):
        raise ValueError('m3_sample_entries_changed')
    return _prearm_failure(rows, resolutions, proof, **second, powered=True)


def verify_current_entry(rows, resolutions, proof, *, first, second, third):
    """세 차례의 ARM 전 중단과 그 사이의 같은 부팅·같은 미사용 명령을 검증한다."""
    from learning.artifacts import _decode_json
    from learning.action_execution import finite
    original = verify_registered_entry(rows, resolutions, third['prior'], first=first, second=second)
    events = [_decode_json(item['events_raw']) for item in (first, second, third)]
    boundary = events[2].get('idleBoundary')
    if (not finite(boundary) or boundary <= events[1]['idleBoundary']
            or len({e['session'] for e in events}) != 3 or digest(third['request']) != digest(original)):
        raise ValueError('m3_sample_entries_changed')
    return _prearm_failure(rows, resolutions, proof, **third, powered=True)


def _prearm_failure(rows, resolutions, proof, prior, request, events_raw, post, *, powered):
    from hashlib import sha256
    from learning.action_execution import finite
    from learning.artifacts import _decode_json
    events = _decode_json(events_raw)
    session = events.get('session')
    expected = dict(session=session, after=[], verifiedOff=False, disarmed=False,
                    trainingEligible=False, autonomous=False, measurementVerified=False,
                    outputWindowVerified=False, sampleStatus='incomplete',
                    captureExit='capture_process_failed', error='ValueError')
    if powered:
        boundary = events.get('idleBoundary')
        if not finite(boundary) or boundary <= 0:
            raise ValueError('m3_sample_prior_boundary')
        expected['idleBoundary'] = boundary
    if (not isinstance(session, str) or not session or digest(events) != digest(expected)
            or post.get('eventsSha256') != sha256(events_raw).hexdigest()
            or post.get('armAttempted') is not False or post.get('dispatchAttempted') is not False
            or post.get('snapshotSha256') != digest(rows)
            or digest(dict(proof, current=None)) != digest(dict(prior, current=None))):
        raise ValueError('m3_sample_prior_entry_uncertain')
    # 같은 검증을 중단 전, 중단 직후, 새 진입 시점에 적용한다. 초기 출력 기록도 같아야 한다.
    last = prior['report']['after']['outputStatus']['uptimeMs']
    for reading in (prior['current'], post['read'], proof['current']):
        checked = verify_sample_trial(rows, resolutions, dict(proof, current=reading))
        if digest(checked) != digest(request) or reading['initialStatus']['uptimeMs'] <= last:
            raise ValueError('m3_sample_prior_epoch_changed')
        last = reading['outputStatus']['uptimeMs']
    return checked


def _verify(rows, resolutions, proof, purpose):
    if (not isinstance(proof, dict) or proof.get('operatorReviewed') is not True
            or proof.get('sameControllerVerified') is not True
            or proof.get('trainingEligible') is not False
            or proof.get('originalOutcomeChanged') is not False):
        raise ValueError('m3_review_required')
    before, report = proof['before'], proof['report']
    if (report.get('beforeCanonicalSha256') != digest(before)
            or proof['confirmedReportSha256'] != digest(report)
            or report.get('executionAuthorized') is not False or report.get('journalChanged') is not False
            or report.get('originalOutcome') != 'outcome_unknown' or report.get('trainingEligible') is not False):
        raise ValueError('m3_maintenance_review_mismatch')
    returning, sampling = purpose in _RISES, purpose in _SAMPLES
    if purpose is not None:
        from learning.m3_return_review import (verify_return_before, verify_sample_before,
                                                verify_recovery_before, verify_resample_before)
        from learning.m3_maintenance import validate_after
        if (proof.get('purpose') != purpose or report.get('purpose') != purpose
                or proof.get('priorCommandChanged') is not False):
            raise ValueError('m3_return_review_required')
        verify = {RETURN_PURPOSE: verify_return_before, SAMPLE_PURPOSE: verify_sample_before,
                  RECOVERY_PURPOSE: verify_recovery_before, RESAMPLE_PURPOSE: verify_resample_before}[purpose]
        prior = verify(rows, resolutions, before)
        boot = validate_after(report['after'], prior['bootId'], returning=returning, sampling=sampling)
        current = validate_after(proof['current'], prior['bootId'], returning=returning, sampling=sampling)
        if any(validate_row(row)['bootId'] == boot for row in rows):
            raise ValueError('maintenance_boot_already_seen')
        pose = rows[-1]['request']['m3Review']['before' if purpose == RETURN_PURPOSE else 'poseReference']
        if digest(proof['poseReference']) != digest(pose):
            raise ValueError('m3_return_pose_reference_changed')
    else:
        if 'purpose' in proof or 'purpose' in report:
            raise ValueError('m3_unexpected_purpose')
        boot = verify_after(rows, resolutions, before, report['after'])
        current = verify_after(rows, resolutions, before, proof['current'])
        pose = before
    for readings in (report['after'], proof['current']):
        verify_pose(pose, readings['initialStatus'], readings['outputStatus'])
    if (current != boot or digest(proof['current']['outputs']) != digest(report['after']['outputs'])
            or proof['current']['initialStatus']['uptimeMs'] <= report['after']['outputStatus']['uptimeMs']):
        raise ValueError('m3_measurement_epoch_changed')
    return trial_request(boot, returning=returning, sampling=sampling)


def verify_measurement(rows, resolutions, proof, command_id):
    if not isinstance(proof, dict) or proof.get('purpose') not in _STEPS:
        raise ValueError('m3_unrecognized_measurement')
    expected = _verify(rows, resolutions, proof, proof.get('purpose'))
    if command_id != expected['commandId']:
        raise ValueError('m3_measurement_request_mismatch')
    return expected


def verify_proposal(rows, resolutions):
    proposal = rows[-1]
    cid = proposal['commandId']
    proof = proposal['request'].get('m3Review')
    expected = verify_measurement(rows[:-1], resolutions, proof, cid)
    if proposal['phase'] != 'pending' or validate_row(proposal) != expected:
        raise ValueError('m3_proposal_binding_changed')
    # 위의 전체 연쇄 심사를 통과한 원래 미결 행만 예약 시 예외로 삼는다.
    return rows[-2 - _STEPS.index(proof.get('purpose'))]


def verify_current_view(sample, session, boot, *, returning):
    """새 상승·하강의 영상 모드를 해당 촬영과 새 부팅에 고정한다."""
    from learning.m3_maintenance import _hex
    from learning.m3_sample_registration import verify_background
    mode = 'm3_pose_return_start' if returning else 'm3_sample_start'
    if not isinstance(sample, dict) or sample.get('sideMode') != mode or 'sourceSide' in sample:
        raise ValueError('m3_current_view_required')
    idle = sample.get('idleReference')
    if (not isinstance(session, str) or not session or not isinstance(idle, dict)
            or idle.get('session') != session or idle.get('boot') != boot
            or not isinstance(idle.get('firstFrameId'), str) or not idle['firstFrameId']
            or not _hex(idle.get('firstGraySha256'), 64) or not _hex(idle.get('pairsSha256'), 64)):
        raise ValueError('m3_current_view_required')
    verify_background(sample.get('background'), idle['firstGraySha256'])


class MeasurementLimits:
    """동일 제어기의 정비 증거와 새 제안을 잠근 원장에서 대조한다."""
    def __init__(self, proof):
        self.proof = deepcopy(proof)

    def validate(self, request):
        from learning.action_execution import canonical_request
        value = canonical_request(request)
        if value != trial_request(self.proof['current']['capability']['bootId'],
                                  returning=self.proof.get('purpose') in _RISES,
                                  sampling=self.proof.get('purpose') in _SAMPLES):
            raise ValueError('m3_measurement_request_mismatch')
        return value

    def verify_monitor(self, proposal, feedback, guard, expiry):
        from learning.m3_feedback import MeasurementFeedback
        if (digest(self.proof) != digest(proposal['m3Review'])
                or type(feedback) is not MeasurementFeedback or feedback.request != proposal['action']
                or getattr(guard, '__self__', None) is not feedback
                or getattr(guard, '__func__', None) is not MeasurementFeedback.guard
                or getattr(expiry, '__self__', None) is not feedback
                or getattr(expiry, '__func__', None) is not MeasurementFeedback.expiry):
            raise ValueError('m3_monitor_binding_required')
        self._verify_reference(feedback)

    def _verify_reference(self, feedback):
        ref = feedback.reference
        purpose = self.proof.get('purpose')
        if purpose == RETURN_PURPOSE and (not isinstance(ref, dict) or ref.get('sideMode') != 'm3_return_start'):
            raise ValueError('m3_return_view_required')
        if purpose not in (RECOVERY_PURPOSE, RESAMPLE_PURPOSE):
            return
        returning = purpose == RECOVERY_PURPOSE
        boot = self.proof['current']['capability']['bootId']
        verify_current_view(ref, feedback.session, boot, returning=returning)
        if type(ref.get('pairCount')) is not int or ref['pairCount'] != 4:
            raise ValueError('m3_current_view_required')

    def verify_dispatch_view(self, feedback):
        """제출 직전 잠긴 두 관측도 검증한 영상 경로와 같은 기준을 써야 한다."""
        self._verify_reference(feedback)
        if self.proof.get('purpose') not in (RECOVERY_PURPOSE, RESAMPLE_PURPOSE):
            return
        for pair in (feedback.last['previousPair'], feedback.last):
            sample = pair['features']
            verify_current_view(sample, feedback.session, self.proof['current']['capability']['bootId'],
                                returning=self.proof['purpose'] == RECOVERY_PURPOSE)
            if (pair['session'] != feedback.session
                    or digest(sample['idleReference']) != digest(feedback.reference['idleReference'])):
                raise ValueError('m3_current_view_changed')

    def verify_initial_outputs(self, output, status):
        if self.proof.get('purpose') in _RISES + _SAMPLES:
            verify_pose(self.proof['poseReference'], status)
        else:
            verify_pose(self.proof['before'], status)
        if status['uptimeMs'] <= self.proof['current']['outputStatus']['uptimeMs']:
            raise ValueError('m3_preflight_stale')
        if (output.get('verifiedOffSequence') != 5 or
                digest({k: v for k, v in output.items() if k != 'verifiedOffSequence'})
                != digest(self.proof['current']['outputs'])):
            raise ValueError('m3_initial_outputs_changed')
