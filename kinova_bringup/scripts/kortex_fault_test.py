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
Run fault injection cases on kortex_driver and record how the driver responds.

Needs use_test_interfaces:=true and an active kortex_test_controller. For each case the
script injects the fault, optionally triggers an action, waits, clears the injection and
prints the driver states and the hardware lifecycle state before and after.

Each case adds one JSON line to the output file and publishes start and end events on
/kortex_fault_test/events, so a bag recorded at the same time can be cut per case.
The script stops after a case that leaves the hardware not active.

A UDP delay must fit in the free time of the cycle (period minus max read and write time
from the driver states, minus a margin for the controllers). Otherwise the case is skipped:
a delay longer than the free time overloads the real-time loop in every cycle, and a
controller such as the b»controlled box can stop the loop. --allow-overrun runs it anyway.
"""

import argparse
import datetime
import json
import math
import time

from control_msgs.msg import DynamicInterfaceGroupValues, InterfaceValue
from controller_manager_msgs.srv import (
    ListHardwareComponents, SetHardwareComponentState, SwitchController)
from lifecycle_msgs.msg import State
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

GPIO = 'kortex_test'
COMMANDS = [
    'inject_arm_state', 'inject_actuator_fault', 'inject_base_fault', 'inject_udp_exception',
    'inject_udp_delay_us', 'inject_tcp_exception', 'inject_prepare_error']
WRITE_BRANCHES = {
    0: 'none', 2: 'twist', 3: 'single_level_idle', 4: 'joint',
    5: 'low_level_idle', 6: 'unsupported_state', 7: 'in_fault', 8: 'fault_reset',
    9: 'gripper_only', 10: 'fault_deactivate'}
# Time of the cycle kept free for the controller manager and the controllers
DELAY_MARGIN_US = 200.0

# name: (injected commands, action, description)
CASES = {
    'baseline': ({}, None, 'No injection, print the states'),
    'switch_jtc': ({}, 'switch_jtc', 'Controller switch without injection'),
    'arm_in_fault': ({'inject_arm_state': 4}, None, 'ARMSTATE_IN_FAULT'),
    'arm_servoing_ready': ({'inject_arm_state': 7}, None, 'ARMSTATE_SERVOING_READY'),
    'arm_manual': ({'inject_arm_state': 9}, None, 'ARMSTATE_SERVOING_MANUALLY_CONTROLLED'),
    'arm_idle': ({'inject_arm_state': 2}, None, 'ARMSTATE_IDLE'),
    'actuator_fault': ({'inject_actuator_fault': 1}, None, 'Actuator FOLLOWING_ERROR'),
    'base_fault': ({'inject_base_fault': 16}, None, 'Base JOINT_FAULT'),
    'base_estop': ({'inject_base_fault': 8388608}, None, 'Base EMERGENCY_STOP_ACTIVATED'),
    'udp_miss_1': ({'inject_udp_exception': 1}, None, 'One missed UDP reply'),
    'udp_miss_2': ({'inject_udp_exception': 2}, None, 'Two missed UDP replies'),
    'udp_miss_many': ({'inject_udp_exception': 1e6}, None, 'UDP link lost'),
    'udp_delay_200us': ({'inject_udp_delay_us': 200}, None, 'Late UDP reply, 0.2 ms'),
    'udp_delay_500us': ({'inject_udp_delay_us': 500}, None, 'Late UDP reply, 0.5 ms'),
    'udp_delay_1500us': ({'inject_udp_delay_us': 1500}, None, 'Late UDP reply, 1.5 ms'),
    'tcp_fault_switch': (
        {'inject_tcp_exception': 1}, 'switch_jtc', 'TCP failure in the controller switch (only when the servoing mode changes)'),
    'prepare_error_switch': (
        {'inject_prepare_error': 1}, 'switch_jtc', 'ERROR from prepare_command_mode_switch (B5)'),
    'tcp_fault_deactivate': (
        {'inject_tcp_exception': 1}, 'hardware_inactive', 'TCP failure in on_deactivate'),
}


class FaultTest(Node):

    def __init__(self, args):
        super().__init__('kortex_fault_test')
        self.args = args
        self.states = None
        self.states_time = None
        self.max_feedback_age = 0.0
        self.create_subscription(
            DynamicInterfaceGroupValues, f'/{args.controller}/gpio_states', self.on_states, 10)
        self.publisher = self.create_publisher(
            DynamicInterfaceGroupValues, f'/{args.controller}/commands', 10)
        self.event_publisher = self.create_publisher(String, '~/events', 10)
        cm = args.controller_manager
        self.list_client = self.create_client(
            ListHardwareComponents, f'/{cm}/list_hardware_components')
        self.state_client = self.create_client(
            SetHardwareComponentState, f'/{cm}/set_hardware_component_state')
        self.switch_client = self.create_client(SwitchController, f'/{cm}/switch_controller')

    def on_states(self, msg):
        for group, values in zip(msg.interface_groups, msg.interface_values):
            if group == GPIO:
                self.states = dict(zip(values.interface_names, values.values))
                self.states_time = time.monotonic()
                self.max_feedback_age = max(self.max_feedback_age, self.states['feedback_age'])

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'Service {client.srv_name} is not available')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        return future.result()

    def hardware(self):
        response = self.call(self.list_client, ListHardwareComponents.Request())
        for component in response.component:
            if component.name == self.args.hardware:
                return component
        raise RuntimeError(f'Hardware component {self.args.hardware} not found')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, case, phase):
        self.event_publisher.publish(
            String(data=json.dumps({'case': case, 'phase': phase, 'time': self.now()})))

    def publish(self, commands):
        values = [float(commands.get(name, math.nan)) for name in COMMANDS]
        msg = DynamicInterfaceGroupValues()
        msg.interface_groups = [GPIO]
        msg.interface_values = [InterfaceValue(interface_names=COMMANDS, values=values)]
        self.publisher.publish(msg)

    def run_action(self, action):
        results = []
        if action == 'switch_jtc':
            for activate in (False, True):
                request = SwitchController.Request()
                if activate:
                    request.activate_controllers = [self.args.jtc]
                else:
                    request.deactivate_controllers = [self.args.jtc]
                request.strictness = SwitchController.Request.BEST_EFFORT
                start = time.monotonic()
                response = self.call(self.switch_client, request)
                results.append({
                    'action': 'activate' if activate else 'deactivate',
                    'ok': bool(response and response.ok),
                    'duration_s': time.monotonic() - start})
        elif action == 'hardware_inactive':
            request = SetHardwareComponentState.Request()
            request.name = self.args.hardware
            request.target_state = State(id=State.PRIMARY_STATE_INACTIVE, label='inactive')
            start = time.monotonic()
            response = self.call(self.state_client, request)
            results.append({
                'action': 'hardware_inactive',
                'ok': bool(response and response.ok),
                'state': response.state.label if response else 'no response',
                'duration_s': time.monotonic() - start})
        for result in results:
            print(f'  {result}')
        return results

    def wait_for_states(self):
        self.states = None
        end = time.monotonic() + 5.0
        while self.states is None and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.states is None:
            raise RuntimeError(f'No states from {self.args.controller}. Is it active?')
        while self.publisher.get_subscription_count() == 0 and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def delay_too_long(self, commands, rate):
        """Return a reason if the injected UDP delay does not fit in the free cycle time."""
        delay_us = commands.get('inject_udp_delay_us', 0.0)
        if delay_us <= 0.0 or self.args.allow_overrun:
            return None
        used_us = self.states['max_read_us'] + self.states['max_write_us']
        free_us = 1e6 / rate - used_us - DELAY_MARGIN_US
        if delay_us <= free_us:
            return None
        return (f'delay {delay_us:.0f} us > free time {free_us:.0f} us (period {1e6 / rate:.0f} us, '
                f'max read + write {used_us:.0f} us, margin {DELAY_MARGIN_US:.0f} us)')

    def run_case(self, name):
        commands, action, description = CASES[name]
        self.wait_for_states()
        self.max_feedback_age = 0.0
        hardware = self.hardware()
        rate = hardware.rw_rate or 1000
        too_long = self.delay_too_long(commands, rate)
        if too_long:
            print(f'Case {name}: skipped, {too_long}. Use a shorter delay or --allow-overrun.')
            return {'case': name, 'description': description, 'commands': commands,
                    'start_time': self.now(), 'note': self.args.note, 'skipped': too_long,
                    'hardware_after': hardware.state.label, 'states_stopped': False}
        result = {'case': name, 'description': description, 'commands': commands,
                  'start_time': self.now(), 'note': self.args.note,
                  'hardware_before': hardware.state.label, 'before': dict(self.states)}
        print(f'Case {name}: {description}')
        print(f'  before: hardware={hardware.state.label} {format_states(self.states, rate)}')
        self.event(name, 'start')

        try:
            self.publish(commands)
            self.spin_for(0.2)
            result['actions'] = self.run_action(action) if action else []
            self.spin_for(self.args.hold)
            result['during'] = dict(self.states)
        finally:
            # Clear the injection also when the action failed. This works only while the test
            # controller runs; the driver also clears the injections on deactivation and error.
            self.publish({})
        self.spin_for(0.5)
        hardware = self.hardware()
        self.event(name, 'end')
        states_age = time.monotonic() - self.states_time
        result.update({
            'end_time': self.now(),
            'hardware_after': hardware.state.label,
            'after': dict(self.states),
            'states_stopped': states_age > 0.5,
            'reaction_ms': reaction_ms(result['during'], rate),
            'max_feedback_age': self.max_feedback_age})

        print(f'  during: {format_states(result["during"], rate)}')
        print(f'  max feedback age: {result["max_feedback_age"]:.0f} cycles (from gpio_states)')
        if result['states_stopped']:
            print('  states stopped: kortex_test_controller is not active, or the control loop '
                  'stopped. Check /joint_states.')
        print(f'  after:  hardware={hardware.state.label} {format_states(self.states, rate)}')
        return result


def reaction_ms(states, rate):
    inject, react = states['inject_cycle'], states['react_cycle']
    if math.isnan(inject) or math.isnan(react):
        return None
    return (react - inject) / rate * 1e3


def format_states(states, rate):
    if states is None:
        return 'no states'
    branch = WRITE_BRANCHES.get(int(states['write_branch']), states['write_branch'])
    text = (f'cycle={states["cycle_count"]:.0f} branch={branch} '
            f'arm_state={states["arm_state"]:.0f} servoing_mode={states["servoing_mode"]:.0f} '
            f'feedback_age={states["feedback_age"]:.0f} '
            f'caught_exceptions={states["caught_exceptions"]:.0f}')
    reaction = reaction_ms(states, rate)
    if reaction is not None:
        text += f' reaction={reaction:.1f} ms'
    elif not math.isnan(states['inject_cycle']):
        text += ' reaction=none'
    return text


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('cases', nargs='*', help='Cases to run in this order, see --list')
    parser.add_argument('--list', action='store_true', help='List the cases')
    parser.add_argument('--hold', type=float, default=3.0, help='Seconds to keep the injection')
    parser.add_argument('--output', default='kortex_fault_results.jsonl',
                        help='File to append one JSON line per case to')
    parser.add_argument('--note', default='', help='Free text stored with each case')
    parser.add_argument('--controller-manager', default='b_controlled_box_cm')
    parser.add_argument('--controller', default='kortex_test_controller')
    parser.add_argument('--hardware', default='KortexMultiInterfaceHardware')
    parser.add_argument('--jtc', default='joint_trajectory_controller')
    parser.add_argument('--allow-overrun', action='store_true',
                        help='Run UDP delays longer than the free cycle time (overruns)')
    args = parser.parse_args()

    unknown = [name for name in args.cases if name not in CASES]
    if args.list or not args.cases or unknown:
        if unknown:
            print(f'Unknown cases: {unknown}')
        for name, (commands, action, description) in CASES.items():
            print(f'{name:22} {description}  {commands} {action or ""}')
        return

    rclpy.init()
    node = FaultTest(args)
    try:
        for name in args.cases:
            result = node.run_case(name)
            result['date'] = datetime.datetime.now().isoformat(timespec='seconds')
            with open(args.output, 'a') as output:
                output.write(json.dumps(result) + '\n')
            if result['hardware_after'] != 'active' or result['states_stopped']:
                print('Hardware or kortex_test_controller not active: stop. Recover (hardware '
                      'inactive, then active: this clears all injections), then continue with '
                      'the next case.')
                break
        print(f'Results appended to {args.output}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
