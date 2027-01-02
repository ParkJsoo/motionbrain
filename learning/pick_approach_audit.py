"""접근 원장을 회차별로 대조한다. 접근 종료만으로 전체 주기를 채점하지 않는다."""
from collections import Counter
import hashlib
from pathlib import Path
import re

from learning.approach_replay import replay_approach, replay_commands
from learning.artifacts import _decode_json
from learning.dual_view_capture import load_policy
from learning.action_execution import finite
from learning.dual_view_policy import Catalog, intentional_stop, transition_output, usable
from learning.supervised_collection import identifier, plan_digest

SLOTS = tuple(f'{i:02d}' for i in range(1, 11))
HOLD = ('hold_or_uncommissioned', 'fresh_pair_timeout', 'camera_stopped')
DIGEST = re.compile('[0-9a-f]{64}')


def _require(ok, reason):
    if not ok:
        raise ValueError(reason)


def _end(commands, budget, end, writes):
    """Reconcile run_actions outcomes. Cancellation can precede a fresh decision."""
    final = commands[-1] if commands else None
    count = sum(c.get('dispatchAttempted', True) for c in commands)
    expected = {}
    if 'submitted' in end:
        expected['submitted'] = count
    if final and ('submitted' not in end or budget == 1):
        expected.update(commandId=final['commandId'], actionLabel=final['actionLabel'],
                        executionState=final['executionState'])
    if final:
        for key in ('commandId', 'actionLabel', 'executionState', 'dispatchAttempted',
                    'cancelAttempted', 'cancelConfirmed'):
            if key in end:
                expected[key] = final.get(key, key == 'dispatchAttempted')
    else:
        _require(not any(k in end for k in ('commandId', 'actionLabel', 'executionState'))
                 and all(end.get(k, False) is False
                         for k in ('dispatchAttempted','cancelAttempted','cancelConfirmed')), 'orphan_terminal')
    outcome = end['outcome']
    reason = outcome
    if final and final['executionState'] != 'known_terminal':
        _require(outcome == final['executionState'] and final['reason'] != 'return_path_unavailable' or
                 final['executionState'] == 'not_sent' and outcome == final['reason']
                 and outcome in ('outside_demonstrated_start_pose','shoulder_target_direction_mismatch',
                                 'invalid_measured_start_pose','return_path_unavailable'), 'host_outcome_changed')
        reason = final['reason']
        if final['executionState'] == 'not_sent':
            if len(commands) > 1:
                expected['finalCursor'] = commands[-2]['last']
            if 'ownedNonzeroEvents' in end:
                expected['ownedNonzeroEvents'] = writes
    else:
        if final:
            expected['finalCursor'] = final['last']
        if final and final['cancelAttempted'] and not final['cancelConfirmed']:
            _require(outcome == 'unowned_or_late_cancel', 'late_cancel_hidden')
        elif final and final['controllerState'] != 'completed' and not final['cancelConfirmed']:
            _require(outcome == 'device_stopped', 'device_stop_hidden')
            reason = final['controllerReason']
        elif len(commands) == budget:
            _require(outcome == 'action_budget', 'budget_outcome_changed')
        elif final and final.get('cancelAllowsReassessment') is False:
            _require(outcome == 'action_cancelled', 'cancel_stop_hidden')
        elif outcome == 'cancelled_action_reselected':
            _require(any(c.get('cancelAllowsReassessment') for c in commands), 'no_prior_visual_cancel')
        else:
            _require(outcome in HOLD, 'unverified_session_end')
        if 'ownedNonzeroEvents' in end:
            expected['ownedNonzeroEvents'] = writes
    for key, value in expected.items():
        _require(type(end.get(key)) is type(value) and end[key] == value, 'session_end_mismatch_'+key)
    # A supervisor may fail after normal policy exit. Keep both facts.
    code = int(outcome not in ('action_budget', 'hold_or_uncommissioned'))
    _require(type(end.get('exitCode')) is int and
             (end['exitCode'] != 0 or code == 0) and
             all(type(end[k]) is int and end[k] == code for k in ('policyExitCode','runnerExitCode') if k in end),
             'session_exit_mismatch')
    return dict(outcome=outcome, reason=reason, exitCode=end['exitCode'], dispatched=count)


def policy_digest(plan):
    # Bind all decision options, including budgets. Omit per-connection paths
    # and addresses. A wired and a wireless session must never match.
    mutable = {'controllerUrl', 'controllerBootId', 'gripperUrl', 'gripperBootId',
               'captureRoot', 'captureStorage', 'mount', 'volumeUuid', 'helper', 'pickTrial'}
    fixed = {k:v for k,v in plan.items() if k not in mutable}
    fixed['responsePolicy'] = {k:v for k,v in plan['responsePolicy'].items() if k != 'artifact'}
    if 'gripperSerial' in plan:
        fixed['gripperSerial'] = {'hardwareMac':plan['gripperSerial']['hardwareMac']}
    return plan_digest(fixed)


def policy_and_catalog(p, execution_profiles):
    _require(p.get('poseAwareCandidates') is True and 'responsePolicy' in p
             and type(p['maxActions']) is int and 1 <= p['maxActions'] <= 32
             and not p.get('terminalPickVerification') and 'developmentPick' not in p
             and not any(k.endswith('Measurement') for k in p), 'ordinary_approach_required')
    from learning.approach_selection import exclusions
    return load_policy(p), Catalog(execution_profiles(p), excluded=exclusions(p))


def _stop_candidate(plan, policy, rows, after, *, cancelled=None):
    # The host's exact read is not logged for a hold. Require at least one
    # compatible, published decision under a new stationary boundary.
    for row in rows:
        boundary = row.get('candidateVerifiedOffAt')
        if (not finite(boundary) or boundary <= after or row.get('activeCommandId')
                or row.get('closeCommandId') or row.get('fault') or row.get('supervisedMotor')
                or row['action'] != row['modelAction']
                or 'eligibleActions' not in row
                or not usable(row, boundary, row['decidedAt'], plan['maxAge'], plan['maxSkew'])):
            continue
        if cancelled is not None:
            if row['action'] not in cancelled or row['action'] not in row['eligibleActions']:
                continue
        elif row['action'] in plan['profiles']:
            continue
        if row.get('features'):
            vote = policy.decide(row['features'], eligible=row['eligibleActions'])
            if vote['action'] != row['action'] or vote['reason'] != row['reason']:
                continue
        elif row['action'] != 'hold':
            continue
        return [row['frameId'],row['nearFrameId']]
    raise ValueError('no_stationary_hold_candidate' if cancelled is None else 'no_cancelled_action_candidate')


def audit_session(live, execution_profiles):
    """Read one original supervisor directory. Never invoke a collector or executor."""
    live = Path(live)
    plans = list((live/'capture').glob('*/plan.json'))
    _require(len(plans) == 1, 'one_capture_session_required')
    root = plans[0].parent
    raw = {k:(root/k).read_bytes() for k in ('plan.json','decisions.jsonl','actions.jsonl')}
    raw['end.json'] = (live/'end.json').read_bytes()
    hashes = {k:hashlib.sha256(v).hexdigest() for k,v in raw.items()}
    p, end = (_decode_json(raw[k]) for k in ('plan.json','end.json'))
    rows, actions = ([_decode_json(line) for line in raw[k].splitlines()]
                     for k in ('decisions.jsonl','actions.jsonl'))
    policy, catalog = policy_and_catalog(p, execution_profiles)
    replay = replay_approach(p, policy, rows, session=root.name)
    commands = replay_commands(p, policy, catalog, rows, replay, actions)
    tracked = any('lastUnsafeHold' in row for row in rows)
    for command, action in zip(commands, actions):
        _require(command['actionLabel'] in catalog.profiles, 'unregistered_action')
        _require(type(action.get('dispatchAttempted')) is bool and identifier(command['commandId'])
                 and isinstance(command['reason'], str) and command['reason'].strip(), 'missing_dispatch_status')
        # Never count a disputed driver trace as verified output in a trial.
        _require('transitionOutputError' not in action, 'unverified_transition_output')
        if tracked and command['executionState'] == 'known_terminal' and command['cancelConfirmed']:
            command['cancelAllowsReassessment'] = intentional_stop(
                action, command['actionLabel'], command['lastPoll'], active_context=True)
        if ('transitionOffSequence' in action or tracked and
                (command.get('controllerState') == 'completed' or command.get('cancelAllowsReassessment'))):
            cursor = action.get('transitionOffSequence')
            _require(type(cursor) is int and cursor >= 0 and command['executionState'] == 'known_terminal',
                     'unverified_transition_cursor')
            transition_output(action, command['actionLabel'], action['action']['request'], cursor, None)
        if command['executionState'] != 'known_terminal':
            attempted, confirmed = (action.get(k, False) for k in ('cancelAttempted', 'cancelConfirmed'))
            _require(type(attempted) is type(confirmed) is bool and (not confirmed or attempted)
                     and (not attempted or action['dispatchAttempted']), 'invalid_cancel_status')
            # A defensive cancellation may be acknowledged without a verified
            # action or output interval. Preserve only the host's report.
            command.update(cancelAttempted=attempted, cancelConfirmed=confirmed)
    writes = sum(e['pwm'] != 0 for a in actions if 'action' in a for e in a['action']['outputLog']['entries'])
    stop = _end(commands, p['maxActions'], end, writes)
    if stop['outcome'] == 'hold_or_uncommissioned':
        stop['possibleHoldFrames'] = _stop_candidate(p, policy, rows, commands[-1]['off'] if commands else 0)
    elif stop['outcome'] == 'cancelled_action_reselected':
        cancelled = {c['actionLabel'] for c in commands if c.get('cancelAllowsReassessment')}
        stop['possibleReselectionFrames'] = _stop_candidate(p, policy, rows, commands[-1]['off'], cancelled=cancelled)
    for c in commands:
        c['hostReportedCancelConfirmed'] = c['cancelConfirmed']
        c['cancelConfirmed'] = (c['cancelConfirmed'] and c.get('controllerState') == 'cancelled'
                                and c.get('controllerReason') == 'cancelled')
    cancels = [c for c in commands if c.get('cancelAttempted')]
    first = cancels[0] if cancels else None
    if first:
        last = first.get('lastPoll') or first.get('hostFeedback', {}).get('lastPoll') or {}
        cancel_reason = last['reason'] if last.get('decision') == 'cancel' else first['reason']
    unknown = any(c['executionState']=='outcome_unknown' for c in commands)
    return dict(sessionId=root.name, bootId=p['controllerBootId'], policySha256=policy_digest(p),
                pickTrial=p.get('pickTrial'),
                sourceSha256=plan_digest(hashes), inputs=hashes, terminal=stop, commands=commands,
                firstCancellation=None if not first else dict(commandId=first['commandId'],
                    hostReportedConfirmed=first['hostReportedCancelConfirmed'], confirmed=first['cancelConfirmed'],
                    reason=cancel_reason),
                frameIds=[[v['frameId'],v['nearFrameId']] for v in rows],
                verifiedNonzeroWrites=writes, outputUnknown=unknown)


def _check_sources(sessions, *, ordered):
    seen, intervals, previous = set(), {}, {}
    for s in sessions:
        boot = s['bootId']
        keys = [('session', s['sessionId'])]
        for pair in s['frameIds']:
            for i, frame in enumerate(pair):
                origin, _, index = frame.rpartition(':')
                _require(origin and index.isdecimal(), 'invalid_frame_identity')
                keys.append(('frame', i, origin, int(index)))
        for c in s['commands']:
            keys.append(('command', boot, c['commandId']))
            if 'ordinal' in c:
                keys.append(('ordinal', boot, c['ordinal']))
                intervals.setdefault(boot, []).append((c['first'],c['last']))
                if ordered and boot in previous:
                    last = previous[boot]
                    _require(last['ordinal'] < c['ordinal'] and last['last'] < c['first'],
                             'trial_order_disagrees_with_controller')
                previous[boot] = c
        for key in keys:
            _require(key not in seen, 'reused_'+key[0])
            seen.add(key)
    for group in intervals.values():
        group.sort()
        _require(all(a[1] < b[0] for a,b in zip(group,group[1:])), 'overlapping_outputs')


def summarize(sessions, *, ordered=False):
    _check_sources(sessions, ordered=ordered)
    commands = [c for s in sessions for c in s['commands']]
    return dict(scope='offline_approach_only', controlEligible=False, sessions=len(sessions),
                commands=len(commands), sessionsWithOutput=sum(s['verifiedNonzeroWrites']>0 for s in sessions),
                unknownOutputSessions=sum(s['outputUnknown'] for s in sessions),
                controllerStates=dict(Counter(c.get('controllerState','unverified') for c in commands)),
                sessionOutcomes=dict(Counter(s['terminal']['outcome'] for s in sessions)),
                fullCycleSuccesses=None, evaluationComplete=False)


def _registration(raw, expected):
    """The independently retained digest is required even with no attempts."""
    _require(hashlib.sha256(raw).hexdigest() == expected, 'registration_changed')
    plan = _decode_json(raw)
    digests = {'policySha256','conditionsSha256','criteriaSha256'}
    _require(set(plan) == digests | {'slots','development'} and
             all(isinstance(plan[k], str) and DIGEST.fullmatch(plan[k]) for k in digests),
             'invalid_registration')
    _require(isinstance(plan['slots'], list) and isinstance(plan['development'], list)
             and [s['trialId'] for s in plan['slots']] == list(SLOTS), 'ten_ordered_trials_required')
    # A camera reconnection does not create an independent episode.
    owners, groups, evaluation_episodes = {}, {}, set()
    for partition in ('development', 'slots'):
        for row in plan[partition]:
            keys = {'placementId','originEpisodeId','splitGroupId'}
            _require(set(row) == (keys if partition=='development' else keys | {'trialId'})
                     and all(identifier(row[k]) for k in keys), 'invalid_group_identity')
            group = row['splitGroupId']
            _require(groups.setdefault(group, partition) == partition, 'development_group_overlap')
            for k in ('placementId','originEpisodeId'):
                _require(owners.setdefault((k,row[k]),group) == group, 'split_group_changed')
            if partition == 'slots':
                _require(row['originEpisodeId'] not in evaluation_episodes, 'duplicate_trial_episode')
                evaluation_episodes.add(row['originEpisodeId'])
    return plan


def audit_ten(raw, expected, attempts, execution_profiles):
    """Account for the approach portion of a fixed run, including missing evidence.

    Attempts are an ordered prefix. Unfilled slots stay pending. This cannot
    certify preregistration time, raw image lineage or any downstream stage.
    """
    plan = _registration(raw, expected)
    _require(isinstance(attempts, list) and [a['trialId'] for a in attempts] == list(SLOTS[:len(attempts)]),
             'missing_duplicate_or_reordered_trial')
    rows, all_sessions = [], []
    for i, slot in enumerate(plan['slots']):
        row = dict(slot, sessions=[], status='pending', intervention=None, controllerOverride=None, nonzeroOutput=None,
                   firstStop=None, outputUnknown=False)
        rows.append(row)
        if i >= len(attempts):
            continue
        a = attempts[i]
        if a['status'] in ('not_started','missing'):
            _require(set(a) == {'trialId','status','reason'} and isinstance(a['reason'],str)
                     and a['reason'].strip(), 'exclusion_reason_required')
            row.update(status=a['status'], firstStop=dict(stage='approach', reason=a['reason']),
                       nonzeroOutput=False if a['status']=='not_started' else None,
                       outputUnknown=a['status']=='missing')
            continue
        _require(set(a) == {'trialId','status','sessions','intervention'} and a['status']=='observed'
                 and type(a['intervention']) is bool and isinstance(a['sessions'],list) and a['sessions'],
                 'observed_session_required')
        sessions = []
        for index, ref in enumerate(a['sessions'], 1):
            _require(set(ref)=={'live','sourceSha256'}, 'session_binding_required')
            s = audit_session(ref['live'], execution_profiles)
            _require(s['sourceSha256']==ref['sourceSha256'], 'session_changed')
            _require(s['pickTrial']==dict(slot, registrationSha256=expected, sessionIndex=index)
                     and type(s['pickTrial']['sessionIndex']) is int
                     and plan['policySha256']==s['policySha256'], 'unregistered_session_or_policy')
            sessions.append(s)
        all_sessions.extend(sessions)
        first = sessions[0]
        unknown = any(s['outputUnknown'] for s in sessions)
        nonzero = any(s['verifiedNonzeroWrites'] for s in sessions)
        override = any(c.get('controllerReason') == 'operator_override' for s in sessions for c in s['commands'])
        row.update(status='observed', sessions=[s['sessionId'] for s in sessions],
                   intervention=a['intervention'], controllerOverride=override, outputUnknown=unknown,
                   nonzeroOutput=True if nonzero else None if unknown else False,
                   firstStop=dict(stage='approach', **first['terminal']),
                   additionalSessionsAfterStop=len(sessions)-1)
    summary = summarize(all_sessions, ordered=True)
    return dict(summary, registrationSha256=expected, trialCount=len(rows), trials=rows,
                statusCounts=dict(Counter(r['status'] for r in rows)),
                trialsWithOutput=sum(r['nonzeroOutput'] is True for r in rows),
                trialsWithUnknownOutput=sum(r['outputUnknown'] for r in rows),
                reportedInterventions=sum(r['intervention'] is True for r in rows),
                unreportedOverrides=[r['trialId'] for r in rows if r['controllerOverride'] and not r['intervention']],
                trialGroups=len({r['splitGroupId'] for r in rows}), evidence=all_sessions)
