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
Run one fault injection case on kortex_driver and print how the driver responds.

Needs use_test_interfaces:=true and an active kortex_test_controller. The script
injects the case, optionally triggers an action, waits, clears the injection and
prints the driver states and the hardware lifecycle state before and after.
"""

import argparse
import math
import time

from control_msgs.msg import DynamicInterfaceGroupValues, InterfaceValue
from controller_manager_msgs.srv import (
    ListHardwareComponents, SetHardwareComponentState, SwitchController)
from lifecycle_msgs.msg import State
import rclpy
from rclpy.node import Node

GPIO = 'kortex_test'
COMMANDS = [
    'inject_arm_state', 'inject_actuator_fault', 'inject_base_fault', 'inject_udp_exception',
    'inject_udp_delay_us', 'inject_tcp_exception', 'inject_prepare_error']
WRITE_BRANCHES = {
    0: 'none', 1: 'block_write', 2: 'twist', 3: 'single_level_idle', 4: 'joint',
    5: 'low_level_idle', 6: 'unsupported_state', 7: 'in_fault'}

# name: (injected commands, action, description)
CASES = {
    'baseline': ({}, None, 'No injection, print the states'),
    'switch_jtc': ({}, 'switch_jtc', 'Controller switch without injection (200 ms block_write)'),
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
    'udp_delay_500us': ({'inject_udp_delay_us': 500}, None, 'Late UDP reply, 0.5 ms'),
    'udp_delay_1500us': ({'inject_udp_delay_us': 1500}, None, 'Late UDP reply, 1.5 ms'),
    'tcp_fault_switch': (
        {'inject_tcp_exception': 1}, 'switch_jtc', 'TCP failure in perform_command_mode_switch'),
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
        self.block_write_start = None
        self.block_write_end = None
        self.create_subscription(
            DynamicInterfaceGroupValues, f'/{args.controller}/gpio_states', self.on_states, 10)
        self.publisher = self.create_publisher(
            DynamicInterfaceGroupValues, f'/{args.controller}/commands', 10)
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
                if self.states['block_write'] > 0.0:
                    now = time.monotonic()
                    self.block_write_start = self.block_write_start or now
                    self.block_write_end = now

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

    def publish(self, commands):
        values = [float(commands.get(name, math.nan)) for name in COMMANDS]
        msg = DynamicInterfaceGroupValues()
        msg.interface_groups = [GPIO]
        msg.interface_values = [InterfaceValue(interface_names=COMMANDS, values=values)]
        self.publisher.publish(msg)

    def run_action(self, action):
        if action == 'switch_jtc':
            for activate in (False, True):
                request = SwitchController.Request()
                if activate:
                    request.activate_controllers = [self.args.jtc]
                else:
                    request.deactivate_controllers = [self.args.jtc]
                request.strictness = SwitchController.Request.BEST_EFFORT
                response = self.call(self.switch_client, request)
                print(f'  switch {"activate" if activate else "deactivate"} {self.args.jtc}: '
                      f'ok={response.ok}')
        elif action == 'hardware_inactive':
            request = SetHardwareComponentState.Request()
            request.name = self.args.hardware
            request.target_state = State(id=State.PRIMARY_STATE_INACTIVE, label='inactive')
            response = self.call(self.state_client, request)
            print(f'  set hardware inactive: ok={response.ok} state={response.state.label}')

    def wait_for_states(self):
        end = time.monotonic() + 5.0
        while self.states is None and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.states is None:
            raise RuntimeError(f'No states from {self.args.controller}. Is it active?')
        while self.publisher.get_subscription_count() == 0 and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)


def format_states(states, rate):
    if states is None:
        return 'no states'
    branch = WRITE_BRANCHES.get(int(states['write_branch']), states['write_branch'])
    text = (f'cycle={states["cycle_count"]:.0f} branch={branch} '
            f'arm_state={states["arm_state"]:.0f} servoing_mode={states["servoing_mode"]:.0f} '
            f'block_write={states["block_write"]:.0f} '
            f'caught_exceptions={states["caught_exceptions"]:.0f}')
    inject, react = states['inject_cycle'], states['react_cycle']
    if not math.isnan(inject) and not math.isnan(react):
        cycles = react - inject
        text += f' reaction={cycles:.0f} cycles ({cycles / rate * 1e3:.1f} ms)'
    elif not math.isnan(inject):
        text += ' reaction=none'
    return text


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('case', nargs='?', choices=CASES.keys())
    parser.add_argument('--list', action='store_true', help='List the cases')
    parser.add_argument('--hold', type=float, default=3.0, help='Seconds to keep the injection')
    parser.add_argument('--controller-manager', default='b_controlled_box_cm')
    parser.add_argument('--controller', default='kortex_test_controller')
    parser.add_argument('--hardware', default='KortexMultiInterfaceHardware')
    parser.add_argument('--jtc', default='joint_trajectory_controller')
    args = parser.parse_args()

    if args.list or args.case is None:
        for name, (commands, action, description) in CASES.items():
            print(f'{name:22} {description}  {commands} {action or ""}')
        return

    commands, action, description = CASES[args.case]
    rclpy.init()
    node = FaultTest(args)
    try:
        node.wait_for_states()
        node.block_write_start = node.block_write_end = None
        hardware = node.hardware()
        rate = hardware.rw_rate or 1000
        print(f'Case {args.case}: {description}')
        print(f'  before: hardware={hardware.state.label} {format_states(node.states, rate)}')

        node.publish(commands)
        node.spin_for(0.2)
        if action:
            node.run_action(action)
        node.spin_for(args.hold)
        during = dict(node.states)

        node.publish({})
        node.spin_for(0.5)
        hardware = node.hardware()
        print(f'  during: {format_states(during, rate)}')
        if node.block_write_start is not None:
            blocked = node.block_write_end - node.block_write_start
            print(f'  block_write seen for {blocked * 1e3:.0f} ms (from gpio_states)')
        print(f'  after:  hardware={hardware.state.label} {format_states(node.states, rate)}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
