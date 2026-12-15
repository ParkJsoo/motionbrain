#!/usr/bin/env python3
"""RViz에서 읽기 전용 정책 기록과 원본 시각·유효 상태를 표시한다."""
import json
from pathlib import Path
import sys
import time
import textwrap

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from learning.policy_visualization import COORDINATES, display_state


def numbers(values):
    return '  '.join(f'{key}={values[key]:+.2f}' for key in COORDINATES if key in values)


class PolicyTracePublisher(Node):
    def __init__(self, path):
        super().__init__('motionbrain_policy_trace')
        self.path = Path(path)
        self.markers = self.create_publisher(MarkerArray, '/motionbrain/policy_trace', 10)
        self.diagnostics = self.create_publisher(DiagnosticArray, '/motionbrain/policy_trace_status', 10)
        self.create_timer(.1, self.publish_trace)

    def publish_trace(self):
        details = []
        state = 'unavailable'
        snapshot = {}
        command_status = {}
        try:
            snapshot = json.loads(self.path.read_bytes())
            state = display_state(snapshot, time.time())
            details.append(f'{state.upper()}   session {snapshot["sessionId"]}')
            observed = snapshot.get('observation')
            if observed and state in ('fresh', 'replay'):
                details.extend([f'Choice {observed["action"]}  |  {observed.get("reason")}',
                                'Observed features  ' + numbers(observed['coordinates']),
                                f'Source host time  {min(c["sourceEarliest"] for c in observed["clocks"].values()):.3f}',
                                'External frame  ' + observed['frameIds'][0],
                                'Gripper frame   ' + observed['frameIds'][1]])
                for label, candidate in observed['candidates'].items():
                    eligible = label in observed['eligibleActions']
                    details.append(f'{label}  side={candidate["side"]:.2f}  near={candidate["near"]:.2f}  eligible={eligible}')
            elif observed:
                details.append('Observation expired')
            if snapshot['commands']:
                action = snapshot['commands'][-1]
                command_status = dict(commandId=action['commandId'],
                                      controllerState=action.get('terminal', {}).get('state', 'unknown'),
                                      hostCancelStatus=action.get('hostCancelStatus', 'unavailable'))
                details.extend([f'RECORDED {action["label"]}  {action["commandId"]}',
                                f'{action["executionState"]}  controller {command_status["controllerState"]}',
                                f'Host cancel {command_status["hostCancelStatus"]}',
                                f'Outcome {action["outcomeStatus"]}  pairs {action["beforeCount"]}/{action["afterCount"]}'])
                for key, label in [('predictedDelta', 'Predicted change'), ('measuredDelta', 'Measured change'),
                                   ('absoluteError', 'Absolute error')]:
                    if key in action:
                        details.append(label + '  ' + numbers(action[key]))
            details.append('Feature coordinates in the recorded observation contract')
            details.append('Robot model pose is illustrative; full live joint pose is unmeasured')
        except (OSError, ValueError, KeyError, TypeError) as exc:
            state = 'unavailable'
            command_status = {}
            details = ['UNAVAILABLE', type(exc).__name__ + ': ' + str(exc)]
        stamp = self.get_clock().now().to_msg()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers = [clear]
        lines = [line for detail in details for line in textwrap.wrap(detail, width=70)]
        for index, line in enumerate(lines):
            marker = Marker()
            marker.header.frame_id = 'world'
            marker.header.stamp = stamp
            marker.ns = 'policy_trace'
            marker.id = index
            marker.type = Marker.TEXT_VIEW_FACING
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.
            marker.pose.position.x = .055
            marker.pose.position.z = .45 - index * .013
            marker.scale.z = .012
            # Jazzy TextViewFacing uses scale.x as the space width. Its
            # default was computed before our character height was applied.
            marker.scale.x = .006
            marker.color.r, marker.color.g, marker.color.b = (.1, .2, .1) if state in ('fresh', 'replay') else (.8, .1, .1)
            marker.color.a = 1.
            marker.lifetime.sec = 1
            marker.text = line
            markers.append(marker)
        self.markers.publish(MarkerArray(markers=markers))
        diagnostic = DiagnosticStatus()
        diagnostic.name = 'MotionBrain policy trace'
        diagnostic.hardware_id = snapshot.get('controllerBootId', 'unknown')
        diagnostic.level = DiagnosticStatus.OK if state in ('fresh', 'replay') else DiagnosticStatus.STALE
        diagnostic.message = state
        diagnostic.values = [KeyValue(key=key, value=str(snapshot.get(key))) for key in
                             ('mode', 'sessionId', 'planSha256', 'modelSha256', 'sourceNow', 'observationAgeSeconds')]
        diagnostic.values.extend(KeyValue(key=key, value=str(value)) for key, value in command_status.items())
        self.diagnostics.publish(DiagnosticArray(header=marker.header, status=[diagnostic]))


def main():
    rclpy.init()
    node = PolicyTracePublisher(sys.argv[1])
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
