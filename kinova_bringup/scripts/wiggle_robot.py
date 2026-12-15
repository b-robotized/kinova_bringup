#!/usr/bin/env python3
# Copyright (c) 2026 b»robotized Group
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Move the wrist joints of the Kinova Gen3 by a small angle and back, through the JTC."""

import math
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = [f'joint_{i}' for i in range(1, 7)]
WIGGLE_JOINTS = ['joint_4', 'joint_5', 'joint_6']


def to_duration(seconds):
    return Duration(sec=int(seconds), nanosec=int((seconds % 1.0) * 1e9))


class WiggleRobot(Node):

    def __init__(self):
        super().__init__('wiggle_robot')
        self.declare_parameter('amplitude_deg', 5.0)
        self.declare_parameter('segment_time_s', 2.0)
        self.declare_parameter('cycles', 3)
        self.declare_parameter('repeat', 1)  # number of goals, 0: until Ctrl+C

        self._start = None
        self.create_subscription(JointState, '/joint_states', self._joint_state_cb, 10)
        self._client = ActionClient(
            self, FollowJointTrajectory, '/joint_trajectory_controller/follow_joint_trajectory')

    def _joint_state_cb(self, msg):
        if self._start is None and all(j in msg.name for j in JOINTS):
            positions = dict(zip(msg.name, msg.position))
            self._start = [positions[j] for j in JOINTS]

    def wait_for_inputs(self):
        self.get_logger().info('Wait for the JTC action server and /joint_states.')
        self._client.wait_for_server()
        while rclpy.ok() and self._start is None:
            rclpy.spin_once(self, timeout_sec=0.1)

    def send_goal(self):
        goal_future = self._client.send_goal_async(self.build_goal())
        rclpy.spin_until_future_complete(self, goal_future)
        goal_handle = goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().error('The JTC rejected the goal.')
            return False
        self.get_logger().info('Goal accepted. The wrist joints move.')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        error_code = result_future.result().result.error_code
        self.get_logger().info(f'Done. JTC error code: {error_code} (0 is success).')
        return error_code == 0

    def run(self):
        repeat = self.get_parameter('repeat').value
        ok = failed = 0
        while rclpy.ok() and (repeat == 0 or ok + failed < repeat):
            if self.send_goal():
                ok += 1
            else:
                failed += 1
                time.sleep(1.0)  # do not send goals at a high rate when the JTC refuses them
            if repeat != 1:
                self.get_logger().info(f'Goals: {ok} OK, {failed} failed.')

    def build_goal(self):
        amplitude = math.radians(self.get_parameter('amplitude_deg').value)
        segment_time = self.get_parameter('segment_time_s').value
        cycles = self.get_parameter('cycles').value

        trajectory = JointTrajectory(joint_names=JOINTS)
        offsets = [amplitude, -amplitude] * cycles + [0.0]
        for k, offset in enumerate(offsets, start=1):
            positions = [
                p + offset if j in WIGGLE_JOINTS else p for j, p in zip(JOINTS, self._start)]
            trajectory.points.append(JointTrajectoryPoint(
                positions=positions,
                velocities=[0.0] * len(JOINTS),
                time_from_start=to_duration(k * segment_time)))
        return FollowJointTrajectory.Goal(trajectory=trajectory)


def main():
    rclpy.init()
    node = WiggleRobot()
    try:
        node.wait_for_inputs()
        node.run()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
