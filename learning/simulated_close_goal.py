"""가상 접근 종료와 1회 보정 뒤 같은 양안 원본으로 형상과 후반 관측을 대조한다."""
from copy import deepcopy
import hashlib
from itertools import product

import cv2
import numpy as np

from learning.close_goal import CORRECTABLE, compare_goal, feedback_accepts_stop, measurable_gain
from learning.close_observation import observe_close
from learning.close_transition import evaluate_window
from learning.dual_view_policy import Catalog
from learning.near_gripper_tip_observer import needs_extended_tip_window
from learning.postclose_cycle import (AGE, DISPATCH_RESERVE, _jaw_binding, _require, prism_external)
from learning.sequence_approach import (JITTER, SequenceApproachPolicy, observed_progress, side_progress)
from learning.stationary_pick_policy import stationary_pick_evidence
from learning.table_grip import stable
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


class SimulatedCloseGoal:
    """모의 비교 자료는 실행 전에 고정한다. 실물 재생의 원장 확인을 대신하지 않는다."""

    def __init__(self, policy, profiles, examples):
        _require(type(policy) in (SequenceApproachPolicy, VisualServo)
                 and profiles and set(profiles) <= {'wrist/up', 'elbow/up', 'wrist/down', 'elbow/down'},
                 'unsupported_correction_policy')
        self.policy, self.profiles = deepcopy((policy, profiles))
        self.catalog = Catalog(profiles)
        self.references = {}
        self.sources = set()
        groups = set()
        for example in examples:
            setup, label = example['setup'], example['label']
            _require(isinstance(setup, str) and setup.strip() == setup and setup and (setup, label) not in groups
                     and example['command'] == profiles[label]['command'], 'invalid_simulated_reference')
            groups.add((setup, label))
            windows = []
            for key in ('before', 'after'):
                for side, near in example[key]:
                    for raw in (side.convert('RGB').tobytes(), _near_png(near)):
                        digest = hashlib.sha256(raw).hexdigest()
                        _require(digest not in self.sources, 'duplicate_reference_image')
                        self.sources.add(digest)
                observations = [observe_close(policy, *pair, eligible=[label]) for pair in example[key]]
                _require(len(observations) == 2 and all(
                    set(o['blockers']) <= CORRECTABLE | {'approach_not_ready'} for o in observations),
                    'invalid_simulated_reference')
                features = [o['features'] for o in observations]
                _require(stable(*features), 'unstable_simulated_reference')
                windows.append(features)
            self.references.setdefault(label, []).append(windows)

    def compare(self, rows, images, angle, now, seen):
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
        comparison = compare_goal(self.policy, self.profiles, votes[-1], report, features, self.references)
        # 두 쌍을 합친 최악값의 순위와 각 쌍 단독 순위가 다르면 제출하지 않는다.
        choices = []
        if comparison['selected'] != 'hold':
            choices = [compare_goal(self.policy, self.profiles, row, report, [f], self.references)['selected']
                       for row, f in zip(votes, features)]
        return dict(report, comparison=comparison, pairChoices=choices, profile=votes[-1].get('profile')), features


def correction_progress(policy, before, after, label):
    for a, b in product(before, after):
        _require(observed_progress(a, b, label) and abs(a['gap']-b['gap']) <= JITTER,
                 'correction_motion_unverified')
        _require(feedback_accepts_stop(policy, label, a, b), 'correction_feedback_rejected')
        if a['width']/2-abs(a['sx']) <= JITTER:
            _require(side_progress(a, b), 'correction_side_progress_unverified')
        _require(measurable_gain(a, b), 'correction_gain_unverified')
