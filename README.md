# kinova_bringup

Bringup for a Kinova Gen3 robot that is controlled through [b»controlled box](https://www.b-robotized.com/b-controlled-box).

| Package | Content |
|---|---|
| `kinova_bringup` | Robot description, controller configuration, MoveIt configuration, Foreman profiles, launch files, and the wiggle test script |

Only the Gen3 6-DoF with a Robotiq 2F-85 gripper on the wrist connector is supported now.

## Use without b»controlled box commissioning

Clone these repositories into `src` of your workspace:

- [ros2_kortex](https://github.com/Kinovarobotics/ros2_kortex), branch `jazzy`
- [ros2_robotiq_gripper](https://github.com/PickNikRobotics/ros2_robotiq_gripper), branch `main` (only `robotiq_description` is used; the Jazzy binary is too old for `kortex_description`)
- [foreman](https://github.com/ros-controls/foreman), branch `master`
- [b_robotized_moveit_plugins](https://github.com/b-robotized/b_robotized_moveit_plugins), branch `master`

Install the dependencies and build:

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to kinova_bringup cubic_spline_smoothing_adapter
```

## Test with mock hardware

Use one terminal for each command:

```bash
ros2 launch kinova_bringup kinova_bringup_mock.launch.xml
ros2 run kinova_bringup wiggle_robot.py
ros2 action send_goal /robotiq_gripper_controller/gripper_cmd control_msgs/action/ParallelGripperCommand "{command: {name: [robotiq_85_left_knuckle_joint], position: [0.0]}}"
ros2 launch kinova_bringup kinova_moveit.launch.xml
```

Foreman activates the `active` profile automatically with mock hardware.

## Real hardware

The robot controller is in the base of the arm. Connect the controller manager PC to the Ethernet port of the base. The default robot IP is `192.168.1.10`.

The hardware plugin is `kortex_driver/KortexMultiInterfaceHardware` from `ros2_kortex`. The hardware component name is `KortexMultiInterfaceHardware`.

```bash
ros2 launch kinova_bringup kinova_bringup.launch.xml robot_ip:=<robot_ip>
```

On real hardware, Foreman does not activate a profile automatically. Activate the `active` profile, then run the wiggle script.

## Known limitations

- The upstream `kortex_description` macro creates the `ros2_control` block. The b»controlled box async parameters (thread priority, CPU affinity) cannot be set yet.
- `kortex_api` downloads a prebuilt Kinova library for x86_64 only. It does not build for ARM.

## License

Apache-2.0. See `LICENSE`.
