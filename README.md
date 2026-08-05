# studica_robot_monitor

Publishes a standard ROS 2 diagnostic view of the `class_4wd` robot and a structured motor topic for dashboards and recordings.

## Interfaces

- `/robot_status/motors` (`studica_robot_monitor/msg/MotorTelemetryArray`): per-wheel channel, target/actual velocity, velocity error, position, encoder age/freshness, saturation, and health, plus Titan temperature, firmware, PID capability, and fault latch.
- `/diagnostics` (`diagnostic_msgs/msg/DiagnosticArray`): motors, sensors, controllers, TF, Titan, and Raspberry Pi compute health.
- `/diagnostics_agg` and `/diagnostics_toplevel_state`: produced by `diagnostic_aggregator`, grouped under Motors, Sensors, Control, and Compute.

The monitor consumes `/dynamic_joint_states`, `/imu`, `/scan`, `/odom`, compressed color/depth images, TF, and controller-manager state. Its pure health rules are unit-tested in `test/test_health.py`.

## Guarded wheel validation

The validator refuses to move unless the robot-lifted and physical emergency-stop confirmations are both present:

```bash
ros2 run studica_robot_monitor validate_motors \
  --robot-lifted --emergency-stop-ready
```

It atomically replaces `robot_base_controller` with the inactive `motor_test_controller`, ramps and holds each wheel at `+2` and `-2 rad/s`, always sends a final zero, and restores the base controller on every exit path. Results are written beneath `~/robot_test_results` as a YAML report plus an MCAP recording. Camera recording is disabled by default; add `--include-camera` only when it is needed.

This utility never invokes Titan autotune.
