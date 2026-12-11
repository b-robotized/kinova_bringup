# kinova_bringup

Bringup for a Kinova Gen3 robot that is controlled through [b»controlled box](https://www.b-robotized.com/b-controlled-box).

| Package | Content |
|---|---|
| `kinova_bringup` | Robot description, controller configuration, MoveIt configuration, Foreman profiles, launch files, and the wiggle test script |

Only the Gen3 6-DoF with a Robotiq 2F-85 gripper on the wrist connector is supported now.

## Use without b»controlled box commissioning

Clone this repository into `src` of your workspace, then import the dependencies from `kinova_bringup.jazzy.repos`:

```bash
cd <workspace>/src
git clone https://github.com/b-robotized/kinova_bringup.git
vcs import --recursive --input kinova_bringup/kinova_bringup.jazzy.repos .
```

| Repository | Version | Note |
|---|---|---|
| [ros2_kortex](https://github.com/b-robotized-forks/ros2_kortex) | `main-picknik` | Kinova driver and description, b»robotized fork of the PickNik fork. See [Driver fork](#driver-fork). |
| [robotiq_ros](https://github.com/b-robotized-forks/ros) | `main` | b»robotized fork of the official Robotiq repository. Only `robotiq_description` is used. `--recursive` fetches the submodules for `robotiq_driver`. |
| [foreman](https://github.com/ros-controls/foreman) | `master` | |
| [b_robotized_moveit_plugins](https://github.com/b-robotized/b_robotized_moveit_plugins) | `master` | Cubic spline smoothing adapter for Pilz |

Install the dependencies and build:

```bash
cd <workspace>
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
```

## Driver fork

We use the b»robotized fork [b-robotized-forks/ros2_kortex](https://github.com/b-robotized-forks/ros2_kortex), branch `main-picknik`. It is based on the PickNik fork, not on Kinova's `jazzy` branch:

- **ARM support:** it downloads the Kortex API for x86_64 and aarch64. Kinova's branch supports x86_64 only, so it cannot run on an ARM b»controlled box (ctrlX CORE X3).
- **Newer Kortex API:** 2.6.0 instead of 2.5.0. The API must match the arm firmware.
- **Active development:** we use the commit from `feat/load-arm-include-ros2-control` (own `ros2_control` block, for the b»controlled box async parameters). PickNik's `robot-specific-faults` branch (separate fault codes) is next.
- **One fork for the RT PC and the box:** the same driver code runs on both, so we test it once.

The b»robotized fork holds our own fixes until they are merged upstream.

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

The robot controller is in the base of the arm. Connect the controller manager PC to the Ethernet port of the base. The launch default is the Kinova factory default `192.168.1.10`. The SmartFactory arm was previously set to `10.73.117.110`: pass `robot_ip:=10.73.117.110` if it is configured that way again.

The hardware plugin is `kortex_driver/KortexMultiInterfaceHardware` from `ros2_kortex`. The hardware component name is `KortexMultiInterfaceHardware`.

```bash
ros2 launch kinova_bringup kinova_bringup.launch.xml robot_ip:=<robot_ip>
```

The hardware component runs read/write in the controller manager loop by default (`is_async:=false`). The launch arguments `is_async`, `scheduling_policy` (`slave`), `thread_priority` (`70`) and `cpu_affinity` (`[2,3]`) set the `<ros2_control>` async properties, like the other b»controlled box bringups. ros2_control 4.50 for Jazzy accepts only `synchronized` or `detached` as `scheduling_policy`, so set one of them with `is_async:=true` on such a version.

On real hardware, Foreman does not activate a profile automatically. Activate the `active` profile, then run the wiggle script.

## Known limitations

- `main-picknik` does not generate a URDF with the current Robotiq description. `kortex_description/grippers/robotiq_2f_85/urdf/robotiq_2f_85_macro.xacro` passes `sim_ignition` (renamed to `sim_gazebo` in Robotiq) and the deprecated `sim_isaac`/`isaac_*` parameters (now `sim_topic_based`/`sim_joint_commands_topic`/`sim_joint_states_topic`). The fix is not yet in [b-robotized-forks/ros2_kortex](https://github.com/b-robotized-forks/ros2_kortex). Until then, patch the file locally.
- The arm's `ros2_control` block is in `kinova_bringup/urdf/kinova.ros2_control.xacro`. `kinova.urdf.xacro` turns off the block from `kortex_description` with `include_arm_ros2_control="false"`. This argument of `load_robot` is not yet in [b-robotized-forks/ros2_kortex](https://github.com/b-robotized-forks/ros2_kortex).

## License

Apache-2.0. See `LICENSE`.
