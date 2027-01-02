"""가상 접근 종료와 1회 보정 뒤 같은 양안 원본으로 형상과 후반 관측을 대조한다."""
from copy import deepcopy
import hashlib
from itertools import product

import cv2
import numpy as np

from learning.approach_feedback import feedback_vote
from learning.close_gate import verified_window
from learning.close_goal import (CORRECTABLE, feedback_accepts_stop, measurable_gain, projection_blocker,
                                 select_after_approach)
from learning.close_observation import observe_close
from learning.close_transition import evaluate_window
from learning.dual_view_policy import Catalog, usable
from learning.near_gripper_tip_observer import needs_extended_tip_window
from learning.open_grasp import projection_window
from learning.postclose_cycle import (AGE, DISPATCH_RESERVE, _jaw_binding, _require, _sequence, prism_external)
from learning.sequence_approach import (JITTER, SequenceApproachPolicy, observed_progress, side_progress)
from learning.side_visibility import compare_visibility, visibility_sample, visibility_start
from learning.stationary_pick_policy import stationary_pick_evidence
from learning.table_grip import overlap, stable
from learning.visual_servo import VisualServo


def _near_png(near):
    _require(near.size == (320, 240), 'invalid_simulated_image')
    try:
        ok, encoded = cv2.imencode('.png', cv2.cvtColor(np.asarray(near.convert('RGB')), cv2.COLOR_RGB2BGR))
    except cv2.error as exc:
        raise ValueError('invalid_simulated_image') from exc
    _require(ok, 'invalid_simulated_image')
    return encoded.tobytes()


def simulated_geometry(policy, row, side, near):
    """합성 RGB 한 쌍을 기존 후반 관측 형식으로도 판독한다. 근접 원본은 접근과 같은 PNG다."""
    rgb = np.asarray(side.convert('RGB'))
    external = prism_external(rgb, row['referenceHeight'], row['viewId'])
    raw = _near_png(near)
    n = policy.near.observe(raw)
    evidence = stationary_pick_evidence(rgb, raw, external['object']['bbox'], n, view_id=row['viewId'],
                                        extended_tips=needs_extended_tip_window(n))
    result = dict(external=external, near=n, nearSha256=n['imageSha256'], jawEvidence=evidence)
    result['jawBinding'] = _jaw_binding(dict(row, **result))
    return result


def _edge_trace(features):
    """폭 1열이 세 밝기에서 두 번 보인 경우만 모의 회복의 출발점으로 삼는다."""
    depths = []
    for f in features:
        profile = (f or {}).get('sideProjectionProfile', {})
        if (profile.get('widthPx') != [1]*3 or profile.get('twoColumnDepthPx') != [None]*3
                or not overlap(profile.get('oneColumnDepthPx'), f['height'])):
            return False
        depths.extend(profile['oneColumnDepthPx'])
    return len(depths) == 6 and max(depths)-min(depths) <= JITTER


def _visibility_example(label, before, after):
    """제출할 수 있었던 시작만 사용한다. 전이의 실패·판독 불가도 비교에 남긴다."""
    def window(observations):
        blockers = {b for o in observations for b in o['blockers']}
        return (dict(referenceBound=False, blockers=blockers,
                     state='geometry_only' if verified_window(observations) else 'hold',
                     openProjection=projection_window(observations, blockers)),
                [o['features'] for o in observations])

    start, initial = window(before)
    _require(visibility_start(start, initial, admission=True) and _edge_trace(initial)
             and all(o['vote']['action'] == label for o in before), 'invalid_visibility_admission')
    end, final = window(after)
    return visibility_sample(label, initial, end, final)


class SimulatedCloseGoal:
    """모의 비교 자료는 실행 전에 고정한다. 실물 재생의 원장 확인을 대신하지 않는다."""

    def __init__(self, policy, profiles, examples):
        _require(type(policy) in (SequenceApproachPolicy, VisualServo)
                 and profiles and set(profiles) <= {'wrist/up', 'elbow/up', 'wrist/down', 'elbow/down'},
                 'unsupported_correction_policy')
        self.policy, self.profiles = deepcopy((policy, profiles))
        self.catalog = Catalog(profiles)
        self.references = {}
        self.visibility = {}
        self.sources = set()
        groups = set()
        for example in examples:
            setup, label = example['setup'], example['label']
            _require(isinstance(setup, str) and setup.strip() == setup and setup and (setup, label) not in groups
                     and example['command'] == profiles[label]['command'], 'invalid_simulated_reference')
            groups.add((setup, label))
            mode = example.get('mode', 'alignment')
            _require(mode in ('alignment', 'visibility'), 'invalid_simulated_reference')
            # 표본의 명령만 남기면 실제로 다른 축이 선택되는 출발도 회복 근거가 된다.
            menu = self.catalog.eligible_at(example.get('shoulderDeg')) if mode == 'visibility' else [label]
            _require(label in menu, 'invalid_visibility_admission')
            windows = []
            for key in ('before', 'after'):
                _require(len(example[key]) == 2, 'invalid_simulated_reference')
                for side, near in example[key]:
                    for raw in (side.convert('RGB').tobytes(), _near_png(near)):
                        digest = hashlib.sha256(raw).hexdigest()
                        _require(digest not in self.sources, 'duplicate_reference_image')
                        self.sources.add(digest)
                observations = [observe_close(self.policy, *pair, eligible=menu) for pair in example[key]]
                if mode == 'visibility':
                    windows.append(observations)
                    continue
                blockers = {b for o in observations for b in o['blockers']}
                _require(len(observations) == 2 and blockers <= CORRECTABLE | {'approach_not_ready'}
                         and projection_blocker(projection_window(observations, blockers)) is None,
                         'invalid_simulated_reference')
                features = [o['features'] for o in observations]
                _require(stable(*features), 'unstable_simulated_reference')
                windows.append(features)
            if mode == 'visibility':
                self.visibility.setdefault(label, []).append(_visibility_example(label, *windows))
            else:
                self.references.setdefault(label, []).append(windows)

    def compare(self, rows, images, angle, now, seen, *, corrected=False):
        menu = self.catalog.eligible_at(angle)
        votes = []
        _require(images is not None and len(images) == len(rows) == 2, 'missing_goal_images')
        for row, pair in zip(rows, images):
            _require(row.get('motionDecision', 'continue') == 'continue', 'stationary_motion_veto')
            evidence = simulated_geometry(self.policy, row, *pair)
            _require(all(row[k] == v for k, v in evidence.items()), 'goal_image_mismatch')
            hashes = {row['external']['imageSha256'], row['nearSha256']}
            _require(seen.isdisjoint(hashes) and self.sources.isdisjoint(hashes), 'reused_goal_image')
            seen.update(hashes)
            # 후반 행동 투표와 V2의 접근 판단은 같은 원본에서 별도로 유지한다.
            vote = self.policy.predict(*pair, eligible=menu)
            votes.append(dict(row, **vote, modelAction=vote['action'], eligibleActions=menu))
        report, features = evaluate_window(self.policy, votes, images, decision_at=now, max_age=AGE, max_skew=AGE,
                                           dispatch_reserve=DISPATCH_RESERVE)
        comparison = select_after_approach(self.policy, self.profiles, votes, report, features, self.references,
                                           corrected=corrected)
        if not corrected and report['openProjection']['state'] == 'side_unobserved':
            recovery = compare_visibility(self.policy, self.profiles, votes, report, features, self.visibility)
            report['visibilityComparison'] = recovery
            # 직접 관측이 없는 시작은 보정 후보조차 만들지 않는다. 닫기는 보정 후 새 원본으로만 심사한다.
            if (recovery['reason'] == 'supported_recovery' and _edge_trace(features)
                    and all(row.get('stage') == 'correction' for row in rows)):
                label = recovery['selected']
                choice = dict(comparison['nextChoice'], action='correct', reason='simulate_visibility_recovery',
                              label=label)
                comparison = dict(recovery, nextChoice=choice)
        return dict(report, comparison=comparison, pairChoices=comparison['pairChoices'],
                    profile=votes[-1].get('profile')), features


def correction_progress(policy, before, after, label):
    for a, b in product(before, after):
        _require(observed_progress(a, b, label) and abs(a['gap']-b['gap']) <= JITTER,
                 'correction_motion_unverified')
        _require(feedback_accepts_stop(policy, label, a, b), 'correction_feedback_rejected')
        if a['width']/2-abs(a['sx']) <= JITTER:
            _require(side_progress(a, b), 'correction_side_progress_unverified')
        _require(measurable_gain(a, b), 'correction_gain_unverified')


class CorrectionFeedback:
    """모의 포트의 구동 중 프레임은 투표 없이 받는다. 같은 쌍의 반복 조회는 한 번만 판독한다."""

    def __init__(self, goal, admitted, start, seen):
        self.goal, self.start, self.seen = goal, start, seen
        self.previous = admitted
        self.vote = None

    def review_ms(self, label):
        # 모의 보정에서는 등록된 근접 검토 시각 중 가장 이른 것을 상한으로 쓴다.
        timing = self.goal.policy.timings.get(label, {})
        times = [timing[k] for k in ('nearReviewMs', 'clearanceReviewMs', 'alignmentEdgeReviewMs') if k in timing]
        _require(all(type(t) is int and 0 < t <= self.goal.profiles[label]['command']['durationMs'] for t in times),
                 'invalid_correction_review')
        return min(times, default=None)

    def read(self, sample, label, cid, ack, now):
        row = dict(sample)
        pair = row.pop('imagePair')
        _require(not any(k in row for k in ('action', 'modelAction', 'proposal', 'policyAction', 'motionDecision'))
                 and not row.get('fault') and row['decidedAt'] <= now
                 and row['candidateVerifiedOffAt'] == self.previous['candidateVerifiedOffAt']
                 and row['previousCommandId'] == self.previous['previousCommandId']
                 and usable(row, ack, row['decidedAt'], AGE, AGE) and usable(row, ack, now, AGE, AGE)
                 and row['activeCommandId'] == cid and row['activeAcknowledgedAt'] == ack,
                 'unverified_correction_feedback')
        side, near = pair
        _require(side.size == (1920, 1080), 'invalid_simulated_image')
        hashes = (hashlib.sha256(side.convert('RGB').tobytes()).hexdigest(),
                  hashlib.sha256(_near_png(near)).hexdigest())
        _require(hashes == (row['sideSha256'], row['nearSha256']), 'feedback_image_mismatch')
        if self.vote is not None and row == self.previous:
            return self.vote
        _sequence(self.previous, row)
        _require(self.seen.isdisjoint(hashes) and self.goal.sources.isdisjoint(hashes), 'reused_feedback_image')
        self.seen.update(hashes)
        policy = self.goal.policy
        vote = feedback_vote(policy, pair, row, label=label, start=self.start, cid=cid, ack=ack,
                             limits=getattr(policy, 'descent_limits', None))
        self.previous = deepcopy(row)
        self.vote = dict(row, **vote, modelAction=vote['action'])
        return self.vote
