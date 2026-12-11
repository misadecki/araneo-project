# Araneo: Quadruped Robot Control (ROS 2 + micro-ROS)

Control for a quadruped with two degrees of freedom per leg (coxa + tibia).
A motion command (`geometry_msgs/Twist`) passes through a gait generator and
inverse kinematics (IK), then goes to simulation (RViz) and to servos
via micro-ROS.

The robot walks forward, backward, and turns (including turning in place).

## Table of Contents

1. [Architecture](#architecture)
2. [Packages](#packages)
3. [Requirements](#requirements)
4. [Building](#building)
5. [Tests](#tests)
6. [Running](#running)
7. [Repeatable Maneuver and Recording](#repeatable-maneuver-and-recording)
8. [Parameters](#parameters)
9. [Topics and Messages](#topics-and-messages)
10. [Troubleshooting](#troubleshooting)

## Architecture

```
Controller (keyboard / PS4 gamepad / maneuver_node)
   │  geometry_msgs/Twist          /cmd_vel
   ▼
gait_node        speed (v, ω) → per-leg speed → trajectory (q1, q2)
   │             → forward kinematics (FK) → foot positions in body frame
   │  quadruped_msgs/FootTargets   /foot_targets
   ▼
ik_node          body frame → leg frame → IK → reachability check
   │             → model angles → URDF / servo angles
   ├─ sensor_msgs/JointState       /joint_states → robot_state_publisher → RViz
   └─ quadruped_msgs/ServoCmd      /servo_cmd    → micro-ROS agent → USB
                                                    → microcontroller (Zephyr) → PWM → servos
```

Rule: `gait_node` does not know joint angles, and `ik_node` does not know the gait.
Foot positions (`FootTargets`) are the interface between them.

### Turning

Each leg has its own speed `s_i`, computed from the rigid-body motion equation:

```
s_i = (v − ω · arm_i) / v_ref,      arm_i = y_i / v_ref
```

where `y_i` is the lateral foot position relative to the body longitudinal axis.
Speeds are normalized to `|s_i| ≤ 1` while preserving proportions between legs,
and then ramp toward the target value within acceleration limit `a_max`.

Because there are two degrees of freedom, a leg executes only the longitudinal
component of foot speed, so the feet slip when turning.

## Packages

| Package | Contents |
|---|---|
| `quadruped_msgs` | `FootTargets` and `ServoCmd` messages. |
| `quadruped_kinematics` | FK, IK, frame transforms, model ↔ URDF angle conversion. |
| `quadruped_config` | Loading leg configuration from ROS parameters (`legs.yaml`). |
| `quadruped_gait` | Gait and trajectory generator and tests (`tools/`). |
| `quadruped_gait_node` | `gait_node`. |
| `quadruped_control` | `ik_node`, kinematics check. |
| `quadruped_description` | URDF, STL meshes, RViz config, `leg_params.py`. |
| `quadruped_bringup` | Launch file and config files (`gait.yaml`, `legs.yaml`, `ps4.config.yaml`). |
| `quadruped_maneuver` | `maneuver_node`: repeatable `/cmd_vel` scenario for gait tests and recordings. |

## Requirements

- Ubuntu with ROS 2 Jazzy installed,
  `colcon`, `rosdep`.
- C++17 or newer compiler, CMake.
- For visualization: `rviz2`, `robot_state_publisher`.
- For control: `teleop_twist_keyboard` or `joy` + `teleop_twist_joy`.
- For hardware operation: micro-ROS agent
  (`micro_ros_agent`) and microcontroller firmware (Zephyr + micro-ROS client).
- For plots: Python 3 with `pandas`, `matplotlib`, `numpy`.

You can check micro-ROS
[here](https://github.com/micro-ROS/micro_ros_zephyr_module/tree/jazzy).

System dependencies:

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
pip install pandas matplotlib numpy
```

## Building

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Building a single package:

```bash
colcon build --packages-select quadruped_gait
```

After changing messages (`quadruped_msgs`), rebuild the packages that
use them (`--packages-up-to quadruped_control quadruped_gait_node`).

`legs.yaml` is generated from the URDF. After every URDF change, regenerate it
with `quadruped_description/scripts/leg_params.py` instead of editing values
by hand, then rebuild `quadruped_bringup`.

## Tests

Gait and trajectory tests are separate programs in
`quadruped_gait/tools`. They are not part of `ros2 launch`. They write CSV files
**to the current directory**, so run them from a separate output directory.
It is convenient to create it next to the workspace and use relative paths:

```bash
cd ros2_ws
mkdir -p results && cd results
```

### Gait Generator Test

```bash
../build/quadruped_gait/gait_generator_test ../src/quadruped_bringup/config/gait.yaml
echo $?
```

For `trot` and `walk` gaits, the test runs through a scenario: standing, driving forward,
stop, driving backward, stop, turning in place, stop, left arc, stop.
It checks:

| Condition | Meaning |
|---|---|
| min legs in stance | Minimum number of legs in stance during steady-state motion (trot ≥ 2, walk ≥ 3). |
| speed signs per segment | Signs of each leg's speed match `v − ω·arm_i` (checks speed split when turning). |
| idle position in the end | After the final stop, all legs stand in the idle position. |
| q1_max, q2_max | Maximum joint angular speeds do not exceed `SERVO_LIMIT_DPS`. |

Exit code: `0` all OK, `1` a condition failed, `2` YAML load error.

Output: `gait_trot.csv`, `gait_walk.csv` (time, command, speeds `s_i`, angles
`q1_i`, `q2_i` for all four legs, in radians).

### Trajectory Test

```bash
../build/quadruped_gait/test_traj ../src/quadruped_bringup/config/gait.yaml
```

Writes `traj.csv` (`q1`, `q2` angles and foot position from forward kinematics for
two gait periods). The `w` parameter (angular speed of `q1` in stance) is not
read from YAML, but computed from `q1_m` and the duty factor of the selected gait
in `make_traj`.

### Kinematics Test

The `quadruped_control` package includes `kinematics_check`, which verifies
consistency between FK and IK (`legIK(legFK(q)) ≈ q`). Check the target name in
`quadruped_control/CMakeLists.txt`.

### Plots

From the `results` directory, after running the tests:

```bash
python3 ../src/quadruped_gait/tools/charts.py
```

The script plots:

- an overview of the entire scenario (`s_i` speeds and command) and details of
  `q1`, `q2` in steady-state time windows (one for each motion),
- saves them as PDF.

The scenario takes about 2 minutes of simulated time because the acceleration ramp
(`a_max`) is long, so full-scenario plots are for overview and details are viewed
in windows.

## Running

All commands assume a sourced workspace:

```bash
source ros2_ws/install/setup.bash
```

The launch file `gait.launch.py` accepts the following arguments
(list them with `ros2 launch quadruped_bringup gait.launch.py --show-args`):

| Argument     | Default            | Description                                         |
|--------------|--------------------|-----------------------------------------------------|
| `gui`        | `false`            | Manual joint sliders instead of gait + IK           |
| `hardware`   | `false`            | Start the micro-ROS agent and drive the real robot  |
| `serial_dev` | `/dev/araneo_ros`  | Serial port of the micro-ROS link                   |

### Model Preview (Manual Joint Sliders)

Shows the URDF in RViz with `joint_state_publisher_gui`. Gait and IK are
not started. Useful for checking joint axes and the zero pose during
servo calibration.

```bash
ros2 launch quadruped_bringup gait.launch.py gui:=true
```

### RViz Simulation (No Hardware)

```bash
ros2 launch quadruped_bringup gait.launch.py
```

In a second terminal, keyboard control:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Keys: `i` forward, `,` backward, `j` / `l` turn in place, `u` / `o`
forward arc. The keyboard publishes only on keypress, so during
tests increase `cmd_timeout` to about 1 s, otherwise the robot stops
between key repeats.

PS4 gamepad control (`ps4.config.yaml`): `joy_node` + `teleop_twist_joy`.

In RViz you only see leg movement, because `JointState` does not move the body.
This project does not publish body odometry (for now).

Test command without a controller:

```bash
# turn left in place
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"
# drive forward
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
```

For a fixed, repeatable path use `maneuver_node` (see
[Repeatable Maneuver and Recording](#repeatable-maneuver-and-recording)).

### Real Robot (Hardware)

One-time setup: install the udev rules, so the robot's USB ports get
stable names (`/dev/araneo_ros` for micro-ROS, `/dev/araneo_shell` for
the Zephyr shell):

```bash
sudo cp araneo-project/tools/udev/99-araneo.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Your user also needs access to serial ports. Add yourself to the serial
group (`uucp` on Arch, `dialout` on Ubuntu/Debian), then log out and back in:

```bash
sudo usermod -aG uucp $USER      # Arch
sudo usermod -aG dialout $USER   # Ubuntu / Debian
```

Reconnect the robot and check:

```bash
ls -l /dev/araneo_*
```

Start the full stack with the micro-ROS agent:

```bash
ros2 launch quadruped_bringup gait.launch.py hardware:=true
```

Without udev rules, pass the port explicitly:

```bash
ros2 launch quadruped_bringup gait.launch.py hardware:=true serial_dev:=/dev/ttyACM0
```

Control the robot the same way as in simulation (keyboard, gamepad,
`maneuver_node` or `ros2 topic pub /cmd_vel ...`).

> **Safety:** the firmware uses three states (see `firmware/src/servo_thread.c`):
>
> - **LOCKED**: no fresh `ServoCmd` (at start, after link loss, or when the
>   last command is older than 250 ms). The robot slowly returns to the
>   `REST` pose; after 500 ms at rest the servos are released (PWM off).
> - **SYNC**: commands arrive; the robot slowly moves to the commanded pose.
> - **TRACK**: the robot has reached the commanded pose and follows ROS 2
>   commands at full speed.
>
> Every transition into motion goes through the slow SYNC ramp, so the servos
> never jump, whatever ROS 2 sends after (re)connecting. Run the first tests
> with the robot on a stand, legs in the air.

Zephyr shell (servo calibration, diagnostics, state transitions
`-> SYNC`, `-> TRACK`, `-> LOCKED`) on the second USB port. Open it
**before** starting the launch file: the shell drops its output while no
terminal is connected (`CONFIG_SHELL_BACKEND_SERIAL_CHECK_DTR`).

```bash
minicom -D /dev/araneo_shell
```

Monitoring:

```bash
ros2 topic hz   /foot_targets     # ~50 Hz
ros2 topic hz   /servo_cmd        # ~50 Hz, also when standing
ros2 topic echo /foot_targets
ros2 topic echo /joint_states
ros2 node list
```

## Repeatable Maneuver and Recording

`maneuver_node` (package `quadruped_maneuver`) publishes `/cmd_vel` according
to a fixed plan, so every run follows the same path. Use it for documentation,
videos and comparing gait parameters.

Default plan:

| Segment | `linear.x` [m/s] | `angular.z` [rad/s] | Time [s] |
|---|---|---|---|
| stand | 0.00 | 0.00 | 3 |
| forward | 0.05 | 0.00 | 8 |
| forward arc left | 0.05 | 0.40 | 8 |
| stop | 0.00 | 0.00 | 3 |
| backward | −0.05 | 0.00 | 8 |
| backward arc | −0.05 | 0.40 | 8 |
| stand | 0.00 | 0.00 | 3 |

The plan is defined in `quadruped_maneuver/src/maneuver_node.cpp` (`PLAN`).
The node publishes at `rate_hz` (default 10 Hz, well above `1 / cmd_timeout`),
sends zero commands at the end and exits.

Run it while the simulation or the robot is running:

```bash
ros2 run quadruped_maneuver maneuver_node
ros2 run quadruped_maneuver maneuver_node --ros-args -p scale:=0.5   # same path, slower
```

| Parameter | Default | Description |
|---|---|---|
| `scale` | `1.0` | Multiplies all velocities in the plan. |
| `rate_hz` | `10.0` | `/cmd_vel` publishing rate. |

Recommended order: RViz simulation → robot on a stand → robot on the ground.

### Recording a Run (`ros2 bag`)

`ros2 bag` records messages from selected topics with timestamps, so a run
can be replayed in RViz or analyzed later (plots, diagnostics). Start the
recording in a separate terminal before `maneuver_node`:

```bash
ros2 bag record -o run_$(date +%H%M) /cmd_vel /foot_targets /servo_cmd /joint_states
```

Useful commands:

```bash
ros2 bag info  run_XXXX      # topics, message counts, duration
ros2 bag play  run_XXXX      # replay (e.g. with RViz running, launched with gui:=false and no gait)
```

For videos of the real robot: camera above the floor looking straight
down, a tape grid (e.g. every 10 cm) for scale, a marked start point,
and 3–5 repetitions with the same settings.

## Parameters

Files: `quadruped_bringup/config/gait.yaml` (gait) and `legs.yaml`
(leg geometry and mounting, generated from the URDF).

| Parameter | Description |
|---|---|
| `gait` | Gait pattern: `walk` or `trot`. |
| `q1_m` | Coxa angle amplitude [rad]. |
| `q2_st` | Tibia angle in stance (idle position) [rad], model convention: π means the foot directly below the knee. `q2_zero + 2π` puts the tibia at URDF angle 0 (straight, as in CAD). |
| `dq2` | Tibia angle change in swing [rad]. |
| `Tsw` | Swing time [s]. Gait period follows from `Tsw` and duty factor. |
| `a_max` | Maximum speed acceleration `s` [1/s]. Determines startup and braking smoothness. |
| `rate_hz` | Gait timer frequency (default 50). |
| `speed_scale` | `linear.x` scale (recommended `1 / v_ref` when `linear.x` is in m/s). |
| `turn_scale` | `angular.z` scale (tuning turn sharpness). |
| `v_ref` | Foot speed in stance at `s = 1`, i.e. maximum robot speed [m/s]. Approximation: foot arc radius times `w`. Tune by measurement. |
| `cmd_timeout` | Time without a command after which the robot stops [s]. |
| `time_scale` | Gait time slowdown (for testing, default 1.0). |
| `ik_tol` | Allowed IK residual [m]. Above this, the command is rejected. |

After changing `q2_st` or the leg geometry, update `REST` in
`firmware/src/servo_thread.c` with the standing pose read from
`ros2 topic echo /servo_cmd --once` (robot standing, no motion command).
Unlocking does not depend on it, but the robot returns to `REST` at start and
after link loss.

## Topics and Messages

| Topic | Type | Publisher → Subscriber | QoS |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | controller / `maneuver_node` → `gait_node` | default |
| `/foot_targets` | `quadruped_msgs/FootTargets` | `gait_node` → `ik_node` | `best_effort`, depth 1 |
| `/joint_states` | `sensor_msgs/JointState` | `ik_node` (`joint_cmd` remapped in the launch file) → `robot_state_publisher` | `best_effort`, depth 1 |
| `/servo_cmd` | `quadruped_msgs/ServoCmd` | `ik_node` → micro-ROS agent → firmware | `best_effort`, depth 1 |

`FootTargets`: `float32[12] position`, foot positions in the body frame,
leg order FL, FR, BL, BR, `(x, y, z)` [m] for each.

`ServoCmd`: `seq` and `angle_rad[8]`, URDF joint angles [rad] in order
`front_left_coxa`, `front_left_tibia`, `front_right_coxa`, `front_right_tibia`,
`back_left_coxa`, `back_left_tibia`, `back_right_coxa`, `back_right_tibia`.
The firmware checks this order at compile time (`BUILD_ASSERT`).

Publisher and subscriber must have compatible QoS (a `best_effort` publisher with a default
`reliable` subscription will not connect and will give no error—only silence).

## Troubleshooting

| Symptom | Cause |
|---|---|
| `ik_node` publishes nothing, no error | Mismatched type or QoS on `/foot_targets` (must be `FootTargets` and `best_effort` on both sides). |
| `gait_node` / `ik_node` die at start (exit code −6) | Exception while loading `legs.yaml`: a missing field (e.g. `lateral`), a wrong type (`q1_sign` must be an integer, the rest floats) or report text in the file. Run the node with `ros2 run` to see `what()`. |
| RViz: "No transform" for all links below the coxa joints | Nobody publishes `/joint_states` (gait/IK died, or `gui` sliders not running), or joint names do not match the URDF. |
| "Wrong" leg moves | Different leg order in `legs.yaml`, `names`, `FootTargets`, and `angle_rad`. Everywhere: FL, FR, BL, BR. |
| Robot turns the other way | Sign of `y` in `mount.offset` or `q1_dir`. |
| "Out of reach" warnings in `ik_node` | IK residual greater than `ik_tol`: foot path outside the 2-DOF reachable workspace or `ik_tol` too small. |
| Robot stops between keypresses | `cmd_timeout` too small for `teleop_twist_keyboard`. |
| `invalid_argument ... need to be positive` | Parameter (`q1_m`, `w`, `Tsw`) equal to zero. `w` is computed by `make_traj`, not YAML. |
| Tests do not write CSV where expected | CSVs are created in the current directory; run from the `results` directory. |
| `q2_max` above servo limit | Peak swing speed: increase `Tsw` or decrease `dq2`. |
| Agent: `open device error ... errno: 13` | No permission for the serial port: add your user to `uucp` (Arch) / `dialout` (Ubuntu) and log in again. |
| Firmware: `Failed to enable USB`, `rclc_support_init failed` | The `-EALREADY` patch for the micro-ROS USB transport is not applied (see `firmware/README`). |
| No `-> SYNC` / `-> TRACK` in the shell | Shell opened after the transition (output is dropped while no terminal is connected). Open `minicom` first, then start the launch file. |
| Tibias not straight when standing | `q2_st` does not match the URDF zero: use `q2_zero + 2π` from `legs.yaml`. |
