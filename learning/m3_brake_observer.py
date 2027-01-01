"""V2 무구동 관측에서만 뒤 턱 추정과 기존 정책의 판단을 대조한다."""
from collections import deque
from pathlib import Path
import time

import numpy as np

from learning.dual_view_policy import usable
from learning.jaw_body_flow import M3BrakeFlow
from learning.occluded_jaw import JawCorrespondence, _require
from learning.sequence_approach import (JITTER, SequenceApproachPolicy, _depth_verified,
                                        observed_progress)


class M3BrakeObserver:
    def __init__(self, policy, idle, motion):
        self.policy, self.idle, self.motion = policy, idle, motion
        self.refs = deque(maxlen=3)
        self.flow = self.failure = self.record = None
        self.next_index = 0
        self.replay_stopped = False

    @classmethod
    def load(cls, plan, policy, read_side):
        _require(type(policy) is SequenceApproachPolicy and plan.get('maxActions') == 1
                 and plan.get('poseAwareCandidates') is True
                 and plan.get('jointTiming') == 'approach_near_brake_v3', 'm3_observer_requires_near_v2')
        refs = plan['m3BrakeObserver']

        def image(key):
            ref = refs[key]
            frame = ref['frame']
            _require((frame['width'], frame['height']) == (1920, 1080)
                     and all(Path(frame[k]).name == frame[k] for k in ('metadataFile', 'imageFile')),
                     'invalid_m3_reference')
            return np.asarray(read_side(Path(ref['root']), frame, plan['external']).convert('RGB'))

        return cls(policy, JawCorrespondence(image('idleStart'), image('idleEnd')),
                   JawCorrespondence(image('downStart'), image('downEnd')))

    def advance(self, index, rgb):
        _require(self.failure is None, 'm3_observer_ended')
        self.failure = 'body_frame_gap'
        _require(type(index) is int and index == self.next_index, self.failure)
        self.next_index += 1
        if self.flow is None:
            self.refs.append((index, rgb))
            self.failure = None
            if len(self.refs) == 3:
                # 정지 기준이 생기기 전만 새 세 장을 기다릴 수 있다.
                self.flow = M3BrakeFlow(self.idle, self.refs, motion=self.motion)
                self.refs.clear()
            return None
        self.failure = 'body_track_ended'
        self.record = self.flow.observe(index, rgb)
        self.failure = None

    def compare(self, features, eligible, *, replay_action=None):
        """실시간 입력은 정지 쌍뿐이다. 제동 전환은 저장된 하강 구간 재생용이다."""
        record, self.record = self.record, None
        stopped = self.replay_stopped
        if replay_action is not None:
            # 재생에서 명시적 계속 판정만 다음 방향 비교를 허용한다.
            self.replay_stopped = True
        _require(self.failure is None and self.flow is not None and record is not None,
                 'await_m3_references')
        _require(features and features.get('sideTracking') == 'paired_markers'
                 and eligible and record['covered'], 'm3_occlusion_required')
        x, y, w, _ = features['sideBox']
        u, v = record['estimatedRear']
        f = dict(features, sx=u-x-w/2, sy=v-y)
        _require(_depth_verified(f) and all(abs(record['bottom']-y-z) <= JITTER
                                           for z in f['distalDepth']), 'm3_depth_disagreement')
        evidence = dict(controlEligible=False, trainingEligible=False, tracking=record, features=f)
        if stopped:
            return dict(evidence, action='hold', reason='after_brake_observation')
        if replay_action is not None:
            _require(replay_action['label'] == 'elbow/down', 'm3_descent_only')
        vote = self.policy.decide(f, eligible=eligible, active_action=replay_action)
        if (replay_action is not None and vote.get('motionDecision') == 'continue'
                and vote['action'] == 'elbow/down'):
            self.replay_stopped = False
        if (replay_action is not None and vote.get('motionDecision') == 'planned_stop'
                and vote['reason'] == 'visual_brake'
                and observed_progress(replay_action['startFeatures'], f, 'elbow/down')):
            self.flow.mark_brake(self.flow.index)
        proposal = dict(evidence, action=vote['action'], reason=vote['reason'])
        if replay_action is not None and 'motionDecision' in vote:
            proposal['motionDecision'] = vote['motionDecision']
        return proposal

    def observe(self, camera, frame, side, vote, plan, read_side):
        result = dict(controlEligible=False, trainingEligible=False, action='hold')
        end = frame['frameIndex']
        try:
            _require(self.failure is None, self.failure)
            with camera.lock:
                pending = camera.frames[self.next_index:end+1]
            if (not pending or pending[-1]['frameId'] != frame['frameId']
                    or pending[-1]['frameIndex'] != end):
                self.failure = 'm3_frame_missing'
                raise ValueError(self.failure)
            for row in pending:
                self.failure = 'm3_frame_unverified'
                image = side if row is pending[-1] else read_side(camera.root, row, plan['external'])
                self.failure = None
                self.advance(row['frameIndex'], np.asarray(image.convert('RGB')))
            result = self.compare(vote.get('features'), vote.get('eligibleActions'))
        except ValueError as exc:
            result['reason'] = str(exc)
        now = time.monotonic()
        fresh = usable(vote, 0, now, plan['maxAge'], plan['maxSkew'])
        if not fresh:
            result.update(action='hold', reason='expired_m3_pair')
        return dict(result, decidedAt=now, fresh=fresh, frameIndex=end)
