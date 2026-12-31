"""관측 전용 Gazebo Sim 8 Python 플러그인. 한 실행마다 빈 공유 폴더를 쓴다.

생산자는 pose.json을 원자 교체한다. seq는 증가하는 프레임 번호,
captured는 원본 촬영 시각을 Unix 초로 환산한 값이다. 호스트와 게스트
시계가 동기화되어야 한다. 오래되거나 잘못된 입력이면 마지막 표시를
유지하되 수신 확인을 만들지 않는다. 제어기나 네트워크에 접근하지 않는다.
"""

import json
import math
import os
import time
from pathlib import Path

LIMITS = ((-130, 130), (-90, 60), (-60, 90), (-45, 45))
JOINTS = ("Model_Rotation", "Rotation_Base", "Base_Elbow", "Elbow_Wrist")


def side_pose(observation, wrist_deg):
    """정측면 가정과 OWI 링크의 영점 오프셋을 적용한 표시용 각도."""
    pitch = observation["pitch"]
    offset = math.degrees(math.atan2(0.3902587890625, 113.5781021118164))
    return [0, pitch, offset - observation["down"] - pitch, wrist_deg]


def accepted(item, previous, now):
    if not isinstance(item, dict):
        return False
    seq, stamp, angles = (item.get(k) for k in ("seq", "captured", "degrees"))
    return (
        type(seq) is int and seq > previous[0]
        and type(stamp) in (int, float) and previous[1] < stamp <= now
        and stamp >= now - 1.5
        and isinstance(angles, list) and len(angles) == 4
        and all(type(a) in (int, float) and lo <= a <= hi
                for a, (lo, hi) in zip(angles, LIMITS))
    )


class PoseMirror:
    def configure(self, entity, sdf, ecm, mgr):
        from gz.sim8 import Joint, Model

        model = Model(entity)
        self.joints = [Joint(model.joint_by_name(ecm, name)) for name in JOINTS]
        for joint in self.joints:
            if not joint.valid(ecm):
                raise ValueError("missing OWI joint")
            joint.enable_position_check(ecm)
        self.folder = Path(os.environ["POSE_MIRROR_DIR"])
        self.log = (self.folder / "observed.jsonl").open("x", buffering=1)
        self.ready = False
        self.previous = (-1, 0)
        self.pending = None

    def pre_update(self, info, ecm):
        if info.paused:
            return
        for joint in self.joints:
            joint.set_velocity(ecm, [0.0])
        if not self.ready:
            (self.folder / "ready").touch(exist_ok=False)
            self.ready = True
        try:
            item = json.loads((self.folder / "pose.json").read_bytes())
        except (OSError, ValueError, RecursionError):
            return
        if not accepted(item, self.previous, time.time()):
            return
        self.previous = item["seq"], item["captured"]
        for joint, angle in zip(self.joints, item["degrees"]):
            joint.reset_position(ecm, [math.radians(angle)])
        self.pending = item

    def post_update(self, info, ecm):
        if info.paused or self.pending is None:
            return
        now = time.time()
        item = self.pending
        if not accepted(item, (-1, 0), now):
            self.pending = None
            return
        values = [j.position(ecm) for j in self.joints]
        if not all(values):
            return
        degrees = [math.degrees(v[0]) for v in values]
        if all(abs(a - b) <= 0.01 for a, b in zip(degrees, item["degrees"])):
            print(json.dumps(dict(seq=item["seq"], degrees=degrees, read_at=now)),
                  file=self.log)
            self.pending = None


def get_system():
    return PoseMirror()
