#!/usr/bin/env python3
"""격리 Gazebo의 물체 접촉·자세 원본을 수집하고 같은 시각의 자료만 비교한다."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from learning.gazebo_contact import OBJECT, score_contact_trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=4.)
    args = parser.parse_args()
    if not args.output.resolve().is_relative_to(ROOT/'.local'):
        parser.error('가상 관측 원본은 .local 아래에 저장해야 합니다')
    if not 0 < args.seconds <= 10:
        parser.error('수집 길이는 0~10초여야 합니다')
    raw = args.manifest.read_bytes()
    manifest = json.loads(raw)
    if (manifest.get('schema') != 'motionbrain.gazebo_contact.v1'
            or manifest.get('controlEligible') is not False
            or manifest.get('object') != OBJECT
            or manifest.get('calibrationStatus') != 'uncalibrated'):
        raise ValueError('uncalibrated_contact_manifest_required')
    args.output.mkdir(parents=True, exist_ok=False)
    from learning.gazebo_transport import GazeboWorld
    from gz.msgs10.contacts_pb2 import Contacts
    from gz.msgs10.pose_v_pb2 import Pose_V
    world = GazeboWorld()
    lock = threading.Lock()
    contacts, poses = [], []
    def contact(message):
        with lock:
            contacts.append(dict(at=message.header.stamp.sec + message.header.stamp.nsec*1e-9,
                                 pairs=[(entry.collision1.name, entry.collision2.name) for entry in message.contact]))
    def pose(message):
        with lock:
            for item in message.pose:
                if item.name == OBJECT:
                    poses.append(dict(at=item.header.stamp.sec + item.header.stamp.nsec*1e-9,
                        position=[item.position.x, item.position.y, item.position.z],
                        rotation=[item.orientation.x, item.orientation.y, item.orientation.z, item.orientation.w]))
    if not world.node.subscribe(Contacts, '/motionbrain/contact/object', contact):
        raise RuntimeError('contact_subscription_failed')
    if not world.node.subscribe(Pose_V, manifest['objectPoseTopic'], pose):
        raise RuntimeError('pose_subscription_failed')
    # Discovery settles before deterministic stepping; no real device access.
    time.sleep(.3)
    steps = round(args.seconds / .02)
    try:
        for _ in range(max(1, steps)):
            world.step(.02)
        # Receive the final source-stamped messages; the server remains paused.
        time.sleep(.1)
    finally:
        with lock:
            captured_poses, captured_contacts = poses.copy(), contacts.copy()
        for name, rows in [('poses', captured_poses), ('contacts', captured_contacts)]:
            (args.output/(name+'.jsonl')).write_text(''.join(json.dumps(row)+'\n' for row in rows))
    result = score_contact_trace(captured_poses, captured_contacts, object_size=manifest['objectSizeMeters'])
    result.update(manifestSha256=hashlib.sha256(raw).hexdigest(), requestedSeconds=args.seconds,
                  simulationSecondsStepped=max(1, steps)*.02,
                  runningWorldBinding='operator_selected_partition_not_world_hash_verified')
    (args.output/'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(result, ensure_ascii=False))


if __name__ == '__main__':
    main()
