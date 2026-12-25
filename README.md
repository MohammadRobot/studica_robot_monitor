# studica_robot_monitor

Publishes a standard ROS 2 diagnostic view of the `class_4wd` robot and a structured motor topic for dashboards and recordings.

## Beginner readiness check

`robot_check` observes a running simulation or robot and prints a small
PASS/WARN/FAIL table. It checks the controller manager, standard topic rates,
TF, diagnostics, and—in hardware mode—encoder freshness, Titan MCV2 support,
temperature, the Titan fault latch, and the fail-closed local/E-stop hardware
safety gate.

```bash
ros2 run studica_robot_monitor robot_check
```

The default `--mode auto` selects hardware only when it sees positive Titan
hardware evidence. In supervised hardware classes, make the intent explicit:

```bash
ros2 run studica_robot_monitor robot_check --mode hardware --timeout 5
```

For a deliberate motor-only launch that used `use_lidar:=false`, skip the scan,
LiDAR TF, and LiDAR diagnostic requirements together:

```bash
ros2 run studica_robot_monitor robot_check \
  --mode hardware --timeout 5 --skip-lidar
```

Do not use `--skip-lidar` when the LiDAR was expected to be running.

Use `--mode simulation` for Gazebo and `--strict` when warnings should fail a
classroom or CI check. Exit code `0` means PASS or non-strict WARN, `1` means a
required check failed (or strict WARN), and `2` means invalid arguments, setup
failure, or cancellation.

The command is read-only. It subscribes to status topics, inspects topic
endpoints, and calls only `/controller_manager/list_controllers`. It never
publishes `/cmd_vel`, switches controllers, or changes parameters.

The temporary checker first validates TF with its own buffer. If static TF
replay is delayed under load, it accepts an `OK` `Robot/Control/TF` status from
the continuously running monitor as independent current evidence. A missing or
non-OK monitor TF status never overrides a failed local check.

## Interfaces

- `/robot_status/motors` (`studica_robot_monitor/msg/MotorTelemetryArray`): per-wheel channel, target/actual velocity, velocity error, position, encoder age/freshness, saturation, and health, plus Titan temperature, whether temperature safety is enabled, firmware, PID capability, and fault latch.
- `/diagnostics` (`diagnostic_msgs/msg/DiagnosticArray`): motors, sensors,
  controllers, TF, Titan, physical hardware safety, and Raspberry Pi compute
  health. `Robot/Control/HardwareSafety` is enabled only in hardware mode.
- `/diagnostics_agg` and `/diagnostics_toplevel_state`: produced by `diagnostic_aggregator`, grouped under Motors, Sensors, Control, and Compute.

The monitor consumes `/dynamic_joint_states`, `/imu`, `/scan`, `/odom`, color
and depth `CameraInfo`, TF, and controller-manager state. Camera health checks
use the lightweight calibration metadata published with each active stream;
they do not subscribe to compressed images or activate image-transport
encoders. `monitor_color_camera` and `monitor_depth_camera` let bringup check
only the streams that were deliberately enabled. Its pure health rules are
unit-tested in `test/test_health.py`.

The physical safety diagnostic decodes the `hardware_safety` interfaces from
`/dynamic_joint_states`. Missing, non-finite, malformed, E-stop-not-OK,
drive-unhealthy, fault-latched, or internally inconsistent state is an error.
`WAITING_FOR_SAFE_RELEASE` is a warning; `READY` and consistent `ENABLED` states
are healthy. This path is read-only and cannot authorize motion.

## Guarded wheel validation

The validator refuses to move unless the robot-lifted, physical emergency-stop,
and charged-battery confirmations are all present. It also requires the local
hardware gate to report a live, internally consistent `ENABLED` state:

```bash
ros2 run studica_robot_monitor validate_motors \
  --robot-lifted --emergency-stop-ready --battery-ready
```

It atomically replaces `robot_base_controller` with the inactive
`motor_test_controller`, ramps and holds each wheel at `+2` and `-2 rad/s`,
always sends a final zero, and restores the base controller on every exit path.
The first failed trial, lost hardware authorization, or blocking diagnostic
stops the sequence. The YAML report is updated atomically after every trial and
is accompanied by an MCAP recording beneath `~/robot_test_results`. Camera
recording is disabled by default; add `--include-camera` only when it is needed.

Each trial also integrates measured RPM over the recorded sample times and
compares it with encoder position change. A disagreement greater than 0.25 rad
or 20 percent fails the trial. This catches incorrect encoder-resolution or RPM
scaling even when both streams are fresh and appear to follow the command.

This utility never invokes Titan autotune.

## Development

Build and run the package tests from the workspace root:

```bash
colcon build --symlink-install --packages-select studica_robot_monitor
source install/setup.bash
colcon test --packages-select studica_robot_monitor --event-handlers console_direct+
colcon test-result --verbose
```

The BSD-3-Clause license is in `LICENSE`. GitHub Actions runs the Humble build,
unit tests, and package linters on Ubuntu 22.04.

### Physical ROS 2 time checks

With hardware safety monitoring enabled and simulated time inactive, the existing
`/diagnostics` publisher includes `Robot/Compute/Joint timestamps`. Humble's
`diagnostic_updater.TimeStampStatus` checks incoming `/dynamic_joint_states`
headers against this monitor host (0–250 ms). Missing or future messages
remain visible. This measures the local observation path. Use RoboHiTec OS
**Card settings → SSH and time sync → Check time** to compare two machines.
No monitor check sets clocks, rewrites header stamps or changes control gates.
