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

"""
Record the kortex_driver statistics during a long run.

Writes one CSV line per period and a summary JSON on Ctrl+C. Needs use_test_interfaces:=true
and the kortex_test_controller. Resets the driver statistics at the start.

With --no-driver-states, only the controller manager data is used: the statistics topic (read,
update, write and total time of each sampled cycle), the hardware and controller states, and the
trajectory goals. The driver statistics (late and lost replies, feedback age) are then not
available. Use this mode without the test interfaces: they load the b»controlled box.
"""

import argparse
import csv
from datetime import datetime
import json
import math
import statistics
import os
import signal
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from control_msgs.msg import DynamicInterfaceGroupValues, InterfaceValue
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from pal_statistics_msgs.msg import StatisticsNames, StatisticsValues
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

# Driver statistics, kept in the real-time loop since the last reset_stats
DRIVER_STATS = [
    'max_feedback_age', 'late_reply_cycles', 'late_replies', 'max_reply_delay_cycles',
    'lost_replies', 'max_read_us', 'max_write_us', 'max_period_us', 'overrun_cycles',
    'fault_cycles']
DRIVER_STATES = ['cycle_count', 'caught_exceptions', 'feedback_age'] + DRIVER_STATS
# Statistics with the largest value as the result; the others are counters
MAX_STATS = [name for name in DRIVER_STATS if name.startswith('max_')]
# Controller manager statistics: read, update and write time of the sampled cycles
CM_PARTS = ['read_time', 'update_time', 'write_time']


class LongRunMonitor(Node):

    def __init__(self, args):
        super().__init__('kortex_long_run_monitor')
        self.args = args
        self.states = {}
        self.stats_names = None
        self.stats_names_version = None
        self.cm_stats = {}
        self.reset_period()
        self.run_total_max = 0.0
        self.run_total_over_limit = 0
        self.run_samples = 0
        self.last_stats_time = None
        self.max_stats_gap = 0.0
        self.stats_stopped = False
        self.stats_gaps = []  # statistics stopped for longer than --stats-timeout
        self.goals = {}  # goal id -> final status
        self.hardware_state = 'unknown'
        self.hardware_changes = []
        self.controllers = {}
        self.start = datetime.now()

        cm = args.controller_manager
        if not args.no_driver_states:
            self.create_subscription(
                DynamicInterfaceGroupValues, f'/{args.controller}/gpio_states', self.on_states,
                10)
            self.commands = self.create_publisher(
                DynamicInterfaceGroupValues, f'/{args.controller}/commands', 10)
        # The names are published only on a change, as TRANSIENT_LOCAL: get the stored message
        names_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            StatisticsNames, f'/{cm}/statistics/names', self.on_stats_names, names_qos)
        # The values are published best effort: a reliable subscription gets nothing with DDS
        values_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            StatisticsValues, f'/{cm}/statistics/values', self.on_stats_values, values_qos)
        self.create_subscription(
            GoalStatusArray, f'/{args.jtc}/follow_joint_trajectory/_action/status',
            self.on_goal_status, 10)
        self.list_hardware = self.create_client(
            ListHardwareComponents, f'/{cm}/list_hardware_components')
        self.list_controllers = self.create_client(ListControllers, f'/{cm}/list_controllers')

        os.makedirs(args.output_dir, exist_ok=True)
        stamp = self.start.strftime('%Y-%m-%d_%H%M')
        self.csv_path = os.path.join(args.output_dir, f'long_run_{stamp}.csv')
        self.summary_path = os.path.join(args.output_dir, f'long_run_{stamp}_summary.json')
        self.csv_file = open(self.csv_path, 'w', newline='')
        self.csv = csv.writer(self.csv_file)
        self.driver_columns = [] if args.no_driver_states else DRIVER_STATES
        self.csv.writerow(
            ['time', 'hardware', 'controllers'] + self.driver_columns +
            ['cm_total_max_us', 'cm_total_over_1ms', 'cm_total_samples',
             'cm_read_max_us', 'cm_write_max_us', 'cm_read_min_rate_hz',
             'cm_total_median_us', 'cm_total_p99_us', f'cm_total_over_{args.limit_us:.0f}us'] +
            [f'cm_{part}_max_us' for part in CM_PARTS] +
            ['stats_max_gap_ms', 'goals_ok', 'goals_failed'])

    def reset_period(self):
        self.minute_total_max = 0.0
        self.minute_total_over = 0
        self.minute_total_samples = 0
        self.period_totals = []
        self.period_parts_max = {part: 0.0 for part in CM_PARTS}
        self.period_stats_gap = 0.0

    def on_states(self, msg):
        for values in msg.interface_values:
            self.states.update(zip(values.interface_names, values.values))

    def on_stats_names(self, msg):
        self.stats_names = list(msg.names)
        self.stats_names_version = msg.names_version

    def on_stats_values(self, msg):
        # Sampled: the publisher can drop values. Only the per-period CM total uses them.
        if self.stats_names is None or msg.names_version != self.stats_names_version:
            return
        values = dict(zip(self.stats_names, msg.values))
        self.cm_stats = values
        now = time.monotonic()
        if self.last_stats_time is not None:
            gap = now - self.last_stats_time
            self.period_stats_gap = max(self.period_stats_gap, gap)
            self.max_stats_gap = max(self.max_stats_gap, gap)
        self.last_stats_time = now
        if self.stats_stopped:
            self.stats_stopped = False
            self.stats_gaps[-1]['end'] = datetime.now().isoformat(timespec='seconds')
            self.get_logger().info('Controller manager statistics received again.')
        cm = self.args.controller_manager
        total = values.get(f'{cm}.total_time')
        if total is not None:
            self.minute_total_max = max(self.minute_total_max, total)
            self.minute_total_over += total > 1000.0
            self.minute_total_samples += 1
            self.period_totals.append(total)
            self.run_total_max = max(self.run_total_max, total)
            self.run_total_over_limit += total > self.args.limit_us
            self.run_samples += 1
        for part in CM_PARTS:
            value = values.get(f'{cm}.{part}')
            if value is not None:
                self.period_parts_max[part] = max(self.period_parts_max[part], value)

    def check_stats_timeout(self):
        # No statistics while the controller manager answers: the control loop may be blocked
        if self.last_stats_time is None or self.stats_stopped:
            return
        age = time.monotonic() - self.last_stats_time
        if age > self.args.stats_timeout:
            self.stats_stopped = True
            self.stats_gaps.append({'start': datetime.now().isoformat(timespec='seconds'),
                                    'end': None})
            self.get_logger().error(
                f'No controller manager statistics for {age:.1f} s: the control loop may be '
                'blocked. Check the box logbook.')

    def on_goal_status(self, msg):
        for status in msg.status_list:
            if status.status in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                                 GoalStatus.STATUS_CANCELED):
                self.goals[bytes(status.goal_info.goal_id.uuid)] = status.status

    def call(self, client, request):
        if not client.service_is_ready():
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        return future.result()

    def update_states(self):
        response = self.call(self.list_hardware, ListHardwareComponents.Request())
        if response is not None:
            for component in response.component:
                if component.name == self.args.hardware:
                    state = component.state.label
                    if state != self.hardware_state:
                        self.hardware_changes.append(
                            {'time': datetime.now().isoformat(timespec='seconds'),
                             'from': self.hardware_state, 'to': state})
                        self.hardware_state = state
        else:
            self.hardware_state = 'no controller manager'
        response = self.call(self.list_controllers, ListControllers.Request())
        self.controllers = {} if response is None else {
            c.name: c.state for c in response.controller}

    def reset_driver_stats(self):
        # A change of the value resets the statistics in the driver
        values = InterfaceValue(interface_names=['reset_stats'], values=[time.time()])
        self.commands.publish(DynamicInterfaceGroupValues(
            interface_groups=['kortex_test'], interface_values=[values]))

    def cm_hardware_stat(self, key):
        return self.cm_stats.get(f'{self.args.hardware}.stats/{key}', math.nan)

    def goal_counts(self):
        ok = sum(s == GoalStatus.STATUS_SUCCEEDED for s in self.goals.values())
        return ok, len(self.goals) - ok

    def write_line(self):
        self.update_states()
        totals = self.period_totals
        median = round(statistics.median(totals), 1) if totals else math.nan
        p99 = round(sorted(totals)[int(0.99 * (len(totals) - 1))], 1) if totals else math.nan
        not_active = sorted(n for n, s in self.controllers.items() if s != 'active')
        if not self.controllers:
            controllers = 'unknown'
        elif not_active:
            controllers = 'not active: ' + ' '.join(not_active)
        else:
            controllers = 'all active'
        self.csv.writerow(
            [datetime.now().isoformat(timespec='seconds'), self.hardware_state,
             controllers] +
            [self.states.get(name, math.nan) for name in self.driver_columns] +
            [round(self.minute_total_max, 1), self.minute_total_over, self.minute_total_samples,
             self.cm_hardware_stat('read_cycle/execution_time/max'),
             self.cm_hardware_stat('write_cycle/execution_time/max'),
             self.cm_hardware_stat('read_cycle/periodicity/min'),
             median, p99, sum(t > self.args.limit_us for t in totals)] +
            [round(self.period_parts_max[part], 1) for part in CM_PARTS] +
            [round(1000.0 * self.period_stats_gap, 1)] +
            list(self.goal_counts()))
        self.csv_file.flush()
        self.reset_period()

    def write_summary(self):
        ok, failed = self.goal_counts()
        summary = {
            'start': self.start.isoformat(timespec='seconds'),
            'end': datetime.now().isoformat(timespec='seconds'),
            'hardware_state_at_end': self.hardware_state,
            'hardware_state_changes': self.hardware_changes,
            'driver': {name: self.states.get(name) for name in self.driver_columns},
            'cm_sampled_cycles': {
                'samples': self.run_samples,
                'total_max_us': round(self.run_total_max, 1),
                f'total_over_{self.args.limit_us:.0f}us': self.run_total_over_limit,
                'max_stats_gap_ms': round(1000.0 * self.max_stats_gap, 1),
                'stats_stopped': self.stats_gaps,
            },
            'cm_hardware_lossless_since_activation': {
                'read_max_us': self.cm_hardware_stat('read_cycle/execution_time/max'),
                'write_max_us': self.cm_hardware_stat('write_cycle/execution_time/max'),
                'read_min_rate_hz': self.cm_hardware_stat('read_cycle/periodicity/min'),
            },
            'wiggle_goals': {'ok': ok, 'failed': failed},
            'csv': self.csv_path,
        }
        with open(self.summary_path, 'w') as f:
            json.dump(summary, f, indent=2)
        return summary


def stop(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--period', type=float, default=60.0, help='seconds between CSV lines')
    parser.add_argument('--output-dir', default='.')
    parser.add_argument('--controller-manager', default='b_controlled_box_cm')
    parser.add_argument('--controller', default='kortex_test_controller')
    parser.add_argument('--jtc', default='joint_trajectory_controller')
    parser.add_argument('--hardware', default='KortexMultiInterfaceHardware')
    parser.add_argument('--no-reset', action='store_true', help='keep the driver statistics')
    parser.add_argument('--no-driver-states', action='store_true',
                        help='controller manager data only, for a launch without test interfaces')
    parser.add_argument('--limit-us', type=float, default=910.0,
                        help='cycle time limit to count, 910 us: the watchdog limit of a 1 ms box')
    parser.add_argument('--stats-timeout', type=float, default=2.0,
                        help='seconds without statistics before the loop counts as blocked')
    args = parser.parse_args()

    # Ctrl+C and SIGTERM raise KeyboardInterrupt and keep the ROS context, for the last line and
    # the summary
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = LongRunMonitor(args)
    try:
        if not args.no_driver_states:
            node.get_logger().info('Wait for the driver states.')
            while rclpy.ok() and not node.states:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not args.no_reset:
                node.reset_driver_stats()
                node.get_logger().info('Driver statistics reset.')
        node.get_logger().info(f'Writing {node.csv_path} every {args.period:.0f} s.')
        next_line = time.monotonic() + args.period
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            node.check_stats_timeout()
            if time.monotonic() >= next_line:
                next_line += args.period
                node.write_line()
    except KeyboardInterrupt:
        pass
    node.write_line()
    summary = node.write_summary()
    node.csv_file.close()
    print(json.dumps(summary, indent=2))
    print(f'Summary: {node.summary_path}')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
