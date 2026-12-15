"""Read-only linkage of existing dual-view decisions and bounded-action records."""
from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
from statistics import median

SCHEMA = 'motionbrain.policy_visualization.v1'
COORDINATES = ('sx', 'sy', 'nx', 'ny', 'gap')


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def pair_id(decision):
    return decision['frameId'], decision['nearFrameId']


def timely(observed, now, max_age, max_skew):
    a, b = observed['clocks'].values()
    age = now - min(a['sourceEarliest'], b['sourceEarliest'])
    skew = max(a['sourceLatest'] - b['sourceEarliest'], b['sourceLatest'] - a['sourceEarliest'])
    return 0 <= age <= max_age and skew <= max_skew


def observation(decision):
    clocks = {key: decision[key] for key in ('extClock', 'nearClock')}
    for clock in clocks.values():
        values = [clock[key] for key in ('sourceEarliest', 'sourceLatest', 'availableAt')]
        if not all(_finite(value) for value in values) or not 0 <= values[0] <= values[1] <= values[2]:
            raise ValueError('invalid_observation_clock')
    decided = decision['decidedAt']
    if not _finite(decided) or any(clock['availableAt'] > decided for clock in clocks.values()):
        raise ValueError('decision_precedes_observation')
    features = decision.get('features') or {}
    if not isinstance(features, dict):
        raise ValueError('invalid_observation_features')
    coordinates = {key: features[key] for key in COORDINATES if key in features}
    if not all(_finite(value) for value in coordinates.values()):
        raise ValueError('nonfinite_observation')
    return dict(frameIds=list(pair_id(decision)), clocks=clocks, decidedAt=decided,
                coordinates=coordinates, action=decision['action'],
                modelAction=decision.get('modelAction'), reason=decision.get('reason'),
                activeCommandId=decision.get('activeCommandId'),
                candidates=decision.get('closeCoordinateCandidates', {}),
                eligibleActions=decision.get('eligibleActions', []))


class JsonLines:
    """Follow complete append-only records without re-reading a growing log."""
    def __init__(self, path):
        self.path = Path(path)
        self.identity = None
        self.offset = 0
        self.pending = b''
        self.rows = []

    def update(self):
        if not self.path.exists():
            if self.identity is not None:
                raise ValueError('trace_log_removed')
            return
        with self.path.open('rb') as stream:
            stat = os.fstat(stream.fileno())
            identity = stat.st_dev, stat.st_ino
            if self.identity is not None and (identity != self.identity or stat.st_size < self.offset):
                raise ValueError('trace_log_replaced_or_truncated')
            self.identity = identity
            stream.seek(self.offset)
            chunk = stream.read(16 * 1024 * 1024)
            self.offset += len(chunk)
        lines = (self.pending + chunk).split(b'\n')
        self.pending = lines.pop()
        if len(self.pending) > 1024 * 1024:
            raise ValueError('trace_record_too_large')
        for line in lines:
            row = json.loads(line)
            if not isinstance(row, dict):
                raise ValueError('trace_record_not_object')
            self.rows.append(row)
        if len(self.rows) > 10000:
            raise ValueError('trace_session_too_large')


class PolicyTrace:
    def __init__(self, root):
        self.root = Path(root)
        raw = (self.root / 'plan.json').read_bytes()
        self.plan = json.loads(raw)
        if any(not _finite(self.plan[key]) or not 0 < self.plan[key] <= .69 for key in ('maxAge', 'maxSkew')):
            raise ValueError('invalid_trace_time_budget')
        self.plan_hash = hashlib.sha256(raw).hexdigest()
        self.decisions = JsonLines(self.root / 'decisions.jsonl')
        self.actions = JsonLines(self.root / 'actions.jsonl')

    def command_summary(self, result, decisions, following_start=None, following_unbounded=False):
        # The ROS display only needs display_state; execution dependencies stay
        # on the host that verifies original action records.
        from learning.action_execution import canonical_request, checked_record
        from learning.runner import KNOWN_TERMINAL

        command_id = result['commandId']
        attempted = result.get('cancelAttempted', False)
        confirmed = result.get('cancelConfirmed', False)
        if type(attempted) is not bool or type(confirmed) is not bool or (confirmed and not attempted):
            raise ValueError('invalid_cancel_flags')
        summary = dict(commandId=command_id, label=result.get('actionLabel'),
                       executionState=result['executionState'], reason=result.get('reason'),
                       dispatchAttempted=result.get('dispatchAttempted'),
                       hostCancelStatus='unconfirmed' if attempted else 'not_recorded',
                       outcomeStatus='unverified', beforeCount=0, afterCount=0)
        action = result.get('action')
        if result['executionState'] != 'known_terminal' or not isinstance(action, dict):
            return summary
        request = canonical_request(action['request'])
        if request['commandId'] != command_id or request['bootId'] != self.plan['controllerBootId']:
            raise ValueError('action_epoch_mismatch')
        record = checked_record(action['record'], request)
        if record['state'] not in KNOWN_TERMINAL or record['outputOff'] is not True:
            raise ValueError('action_off_not_verified')
        # A fallback cancel can report OFF even when the original outcome is
        # unknown. Only a matching terminal cancellation confirms this request.
        if confirmed and record['state'] == record['reason'] == 'cancelled':
            summary['hostCancelStatus'] = 'confirmed'
        registered = self.plan['profiles'][result['actionLabel']]['command']
        if any(request[key] != value for key, value in registered.items()):
            raise ValueError('action_profile_mismatch')
        summary.update(request=request, terminal=record, outputSequenceBounds=action.get('outputSequenceBounds'),
                       startHostBounds=action.get('startHostBounds'),
                       outputOffHostBounds=action.get('outputOffHostBounds'),
                       startPoseChecks=result.get('startPoseChecks', []))
        by_pair = {pair_id(row): row for row in decisions}
        ids = result.get('admissionPairs', [])
        before = [by_pair.get(tuple(identity)) for identity in ids]
        if len(ids) < 2 or len(set(map(tuple, ids))) != len(ids) or any(row is None for row in before):
            summary['outcomeStatus'] = 'admission_observation_missing'
            return summary
        start = action['startHostBounds']['earliest']
        off = action['outputOffHostBounds']['latest']
        if not _finite(start) or not _finite(off) or not 0 <= start <= off:
            raise ValueError('invalid_action_time_bounds')
        before_observations = [observation(row) for row in before]
        if any(row['action'] != result['actionLabel'] or row['decidedAt'] > start
               or len(row['coordinates']) != len(COORDINATES)
               or not timely(row, start, self.plan['maxAge'], self.plan['maxSkew'])
               for row in before_observations):
            raise ValueError('admission_observation_mismatch')
        if any(len({identity[index] for identity in ids}) != len(ids) for index in (0, 1)):
            raise ValueError('reused_admission_frame')
        if following_unbounded:
            summary.update(outcomeStatus='unverified_later_dispatch', before=before_observations,
                           beforeCount=len(before))
            return summary
        after = []
        for row in decisions:
            if row['decidedAt'] <= off or following_start is not None and row['decidedAt'] >= following_start:
                continue
            candidate = observation(row)
            boundary = row.get('candidateVerifiedOffAt')
            if (not _finite(boundary) or boundary < off
                    or any(clock['sourceEarliest'] <= boundary for clock in candidate['clocks'].values())
                    or row.get('activeCommandId') not in (None, command_id)
                    or not timely(candidate, candidate['decidedAt'], self.plan['maxAge'], self.plan['maxSkew'])
                    or len(candidate['coordinates']) != len(COORDINATES)):
                continue
            if any(candidate['frameIds'][index] == previous['frameIds'][index]
                   for previous in after for index in (0, 1)):
                continue
            after.append(candidate)
            if len(after) == 4:
                break
        summary.update(before=before_observations, beforeCount=len(before), after=after, afterCount=len(after))
        predicted = before[-1].get('predictedDelta')
        if (isinstance(predicted, list) and len(predicted) == len(COORDINATES)
                and all(_finite(value) for value in predicted)):
            summary['predictedDelta'] = dict(zip(COORDINATES, predicted))
            summary['predictionStatus'] = 'available'
        else:
            summary['predictionStatus'] = 'prospective_prediction_missing'
        if len(after) < 2:
            summary['outcomeStatus'] = 'waiting_for_post_off_pairs'
            return summary
        initial = {key: median(row['coordinates'][key] for row in before_observations) for key in COORDINATES}
        final = {key: median(row['coordinates'][key] for row in after) for key in COORDINATES}
        measured = {key: final[key] - initial[key] for key in COORDINATES}
        summary.update(outcomeStatus='observed_after_off', beforeMedian=initial, afterMedian=final,
                       measuredDelta=measured)
        if 'predictedDelta' in summary:
            summary['absoluteError'] = {key: abs(summary['predictedDelta'][key] - measured[key]) for key in COORDINATES}
        return summary

    def snapshot(self, *, mode, source_now, unix_now):
        if mode not in ('replay', 'live') or not all(_finite(value) for value in (source_now, unix_now)):
            raise ValueError('invalid_display_clock')
        if hashlib.sha256((self.root / 'plan.json').read_bytes()).hexdigest() != self.plan_hash:
            raise ValueError('trace_plan_changed')
        self.decisions.update()
        self.actions.update()
        decisions = self.decisions.rows
        identities = [pair_id(row) for row in decisions]
        if len(set(identities)) != len(identities):
            raise ValueError('duplicate_observation_pair')
        previous = -1
        for row in decisions:
            ext_id, near_id = pair_id(row)
            if (not ext_id.startswith(self.root.name + ':')
                    or not near_id.startswith(self.plan['gripperBootId'] + ':')):
                raise ValueError('observation_epoch_mismatch')
            if not _finite(row['decidedAt']) or row['decidedAt'] <= previous:
                raise ValueError('observation_order_mismatch')
            previous = row['decidedAt']
        current = observation(decisions[-1]) if decisions else None
        age = None
        state = 'waiting'
        if current is not None:
            age = source_now - min(clock['sourceEarliest'] for clock in current['clocks'].values())
            state = 'replay' if mode == 'replay' else 'fresh' if timely(current, source_now, self.plan['maxAge'], self.plan['maxSkew']) else 'stale'
        commands = []
        seen = set()
        for index, result in enumerate(self.actions.rows):
            if result['commandId'] in seen:
                raise ValueError('duplicate_command_result')
            seen.add(result['commandId'])
            following_start = None
            following_unbounded = False
            for following_result in self.actions.rows[index + 1:]:
                if following_result.get('dispatchAttempted') is False:
                    continue
                following = following_result.get('action') or {}
                following_start = following.get('startHostBounds', {}).get('earliest')
                # A failed lookup does not prove that the next dispatch had no
                # physical effect. Never attribute those observations backwards.
                following_unbounded = following_start is None and following_result.get('dispatchAttempted') is not False
                if following_start is not None and (not _finite(following_start) or following_start < 0):
                    raise ValueError('invalid_following_dispatch_time')
                break
            commands.append(self.command_summary(result, decisions, following_start, following_unbounded))
        return dict(schemaVersion=SCHEMA, mode=mode, sessionId=self.root.name,
                    controllerBootId=self.plan['controllerBootId'], planSha256=self.plan_hash,
                    modelSha256=self.plan.get('responsePolicy', {}).get('sha256'),
                    createdAtUnix=unix_now, sourceNow=source_now, observationAgeSeconds=age,
                    maxAgeSeconds=self.plan['maxAge'], state=state, observation=current, commands=commands,
                    coordinateSpace='existing_two_view_observation_features', controlEligible=False)


def display_state(snapshot, unix_now):
    """The viewer may share wall time, but never assumes a shared monotonic clock."""
    if (snapshot.get('schemaVersion') != SCHEMA or snapshot.get('controlEligible') is not False
            or snapshot.get('mode') not in ('live', 'replay')):
        raise ValueError('invalid_policy_snapshot')
    if snapshot['mode'] == 'replay':
        return 'replay'
    elapsed = unix_now - snapshot['createdAtUnix']
    age = snapshot['observationAgeSeconds']
    if (snapshot['state'] != 'fresh' or not _finite(elapsed) or elapsed < 0
            or not _finite(age) or age + elapsed > snapshot['maxAgeSeconds']):
        return 'stale'
    return 'fresh'
