from dataclasses import replace
import inspect
import math

from diagnostic_msgs.msg import DiagnosticStatus

from studica_robot_monitor.robot_check import (
    CheckLevel,
    DiagnosticEntry,
    MotorControllerObservation,
    MotorObservation,
    RobotCheckNode,
    RobotSnapshot,
    TopicObservation,
    evaluate_snapshot,
    format_report,
    graph_has_path,
    report_exit_code,
    resolve_mode,
    snapshot_tf_result,
    tf_buffer_edges,
    tf_result,
    topic_result,
)


WHEELS = (
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
)


def active_topics(rate=10.0):
    duration = 1.0
    samples = int(rate * duration) + 1
    observation = TopicObservation(1, 1, samples, 10.0, 10.0 + duration)
    return {
        "/cmd_vel": TopicObservation(publishers=0, subscribers=1),
        "/odom": observation,
        "/imu": observation,
        "/scan": observation,
        "/joint_states": observation,
    }


def healthy_motor(temperature=38.0, temperature_safety_enabled=True):
    motors = tuple(MotorObservation(name, 0.01, True, 0, "motor healthy") for name in WHEELS)
    return MotorControllerObservation(
        received=True,
        motors=motors,
        temperature_c=temperature,
        temperature_age_sec=0.1,
        temperature_safety_enabled=temperature_safety_enabled,
        pid_supported=True,
        pid_type=2,
        fault_latched=False,
        firmware=(2, 0, 5),
    )


def healthy_snapshot(motor=None):
    diagnostics = (
        DiagnosticEntry("Robot/Control/Controllers", DiagnosticStatus.OK, "active"),
        DiagnosticEntry("Robot/Control/TF", DiagnosticStatus.OK, "available"),
        DiagnosticEntry("Robot/Sensors/IMU", DiagnosticStatus.OK, "fresh"),
        DiagnosticEntry("Robot/Sensors/LiDAR", DiagnosticStatus.OK, "fresh"),
        DiagnosticEntry("Robot/Compute/Pi", DiagnosticStatus.OK, "healthy"),
        DiagnosticEntry("Robot/Control/Titan", DiagnosticStatus.OK, "healthy"),
    )
    return RobotSnapshot(
        topics=active_topics(),
        controller_service_responded=True,
        controllers={
            "joint_state_broadcaster": "active",
            "imu_sensor_broadcaster": "active",
            "robot_base_controller": "active",
        },
        tf_edges=frozenset(
            {
                ("odom", "base_footprint"),
                ("base_footprint", "base_link"),
                ("base_link", "imu_link"),
                ("base_link", "laser_scan_frame"),
            }
        ),
        diagnostics_received=True,
        diagnostics=diagnostics,
        motor=healthy_motor() if motor is None else motor,
    )


def test_graph_path_is_normalized_bidirectional_and_handles_cycles():
    edges = {("/odom", "base_footprint"), ("base_footprint", "base_link"), ("base_link", "odom")}
    assert graph_has_path(edges, "odom", "/base_link")
    assert graph_has_path(edges, "base_link", "odom")
    assert not graph_has_path(edges, "odom", "laser_scan_frame")


def test_tf_buffer_edges_uses_complete_dynamic_and_static_connectivity():
    class FakeBuffer:

        def __init__(self, connected):
            self.connected = set(connected)

        def can_transform(self, parent, child, _time):
            return (parent, child) in self.connected

    connected = {
        ("odom", "base_footprint"),
        ("base_link", "imu_link"),
        ("base_link", "laser_scan_frame"),
    }
    edges = tf_buffer_edges(FakeBuffer(connected))
    assert edges == frozenset(connected)
    assert tf_result(edges).level == CheckLevel.PASS

    without_lidar = tf_buffer_edges(FakeBuffer(connected), check_lidar=False)
    assert ("base_link", "laser_scan_frame") not in without_lidar
    assert tf_result(without_lidar, check_lidar=False).level == CheckLevel.PASS


def test_current_monitor_tf_status_recovers_incomplete_local_static_replay():
    snapshot = healthy_snapshot()
    snapshot = replace(
        snapshot,
        tf_edges=frozenset({("odom", "base_footprint")}),
    )

    result = snapshot_tf_result(snapshot)

    assert result.level == CheckLevel.PASS
    assert "confirmed by Robot/Control/TF diagnostic" in result.detail


def test_tf_fallback_requires_an_ok_monitor_status():
    snapshot = healthy_snapshot()
    failed_diagnostics = tuple(
        replace(entry, level=DiagnosticStatus.ERROR, message="missing transforms")
        if entry.name == "Robot/Control/TF"
        else entry
        for entry in snapshot.diagnostics
    )
    snapshot = replace(
        snapshot,
        tf_edges=frozenset({("odom", "base_footprint")}),
        diagnostics=failed_diagnostics,
    )

    assert snapshot_tf_result(snapshot).level == CheckLevel.FAIL


def test_topic_endpoint_message_and_rate_rules():
    assert topic_result("/cmd_vel", TopicObservation(subscribers=1), None).level == CheckLevel.PASS
    assert topic_result("/cmd_vel", TopicObservation(), None).level == CheckLevel.FAIL
    assert topic_result("/scan", TopicObservation(), 1.0).level == CheckLevel.FAIL
    no_message = TopicObservation(publishers=1)
    assert topic_result("/scan", no_message, 1.0).level == CheckLevel.FAIL
    one_message = TopicObservation(publishers=1, samples=1, first_sample=1.0, last_sample=1.0)
    assert topic_result("/scan", one_message, 1.0).level == CheckLevel.WARN
    slow = TopicObservation(publishers=1, samples=2, first_sample=1.0, last_sample=3.0)
    assert topic_result("/scan", slow, 1.0).level == CheckLevel.WARN


def test_healthy_hardware_snapshot_passes_every_check():
    mode, results = evaluate_snapshot(healthy_snapshot(), "auto")
    assert mode == "hardware"
    assert results
    assert all(result.level == CheckLevel.PASS for result in results)
    assert report_exit_code(results) == 0


def test_simulation_auto_mode_ignores_expected_titan_and_motor_errors():
    snapshot = healthy_snapshot(motor=MotorControllerObservation())
    diagnostics = tuple(
        replace(entry, level=DiagnosticStatus.STALE, message="Titan controller state is missing")
        if entry.name == "Robot/Control/Titan"
        else entry
        for entry in snapshot.diagnostics
    ) + (DiagnosticEntry("Robot/Motors/front_left_wheel_joint", DiagnosticStatus.ERROR, "missing"),)
    snapshot = replace(snapshot, diagnostics=diagnostics)
    assert resolve_mode("auto", snapshot) == "simulation"
    mode, results = evaluate_snapshot(snapshot, "auto")
    assert mode == "simulation"
    assert all(result.level == CheckLevel.PASS for result in results)
    assert not any(result.name == "Motor telemetry" for result in results)


def test_hardware_stale_encoder_pid_fault_and_temperature_fail():
    motor = healthy_motor(temperature=85.0)
    motors = list(motor.motors)
    motors[0] = replace(
        motors[0],
        feedback_age_sec=math.inf,
        encoder_fresh=False,
        health_level=DiagnosticStatus.ERROR,
        health_message="encoder stale",
    )
    motor = replace(motor, motors=tuple(motors), pid_supported=False, fault_latched=True)
    _mode, results = evaluate_snapshot(healthy_snapshot(motor=motor), "hardware")
    failures = {result.name for result in results if result.level == CheckLevel.FAIL}
    assert {"Encoders", "Motor health", "Titan PID", "Fault latch", "Titan temperature"} <= failures
    assert report_exit_code(results) == 1


def test_missing_controllers_topics_tf_and_diagnostics_fail():
    mode, results = evaluate_snapshot(RobotSnapshot(), "simulation")
    assert mode == "simulation"
    failed = {result.name for result in results if result.level == CheckLevel.FAIL}
    assert {"Controllers", "/cmd_vel", "/odom", "/imu", "/scan", "/joint_states", "TF", "Diagnostics"} <= failed


def test_lidar_disabled_mode_skips_scan_tf_and_diagnostics():
    snapshot = healthy_snapshot()
    topics = dict(snapshot.topics)
    topics.pop("/scan")
    diagnostics = tuple(
        replace(entry, level=DiagnosticStatus.ERROR, message="LiDAR unavailable")
        if entry.name == "Robot/Sensors/LiDAR"
        else entry
        for entry in snapshot.diagnostics
    )
    snapshot = replace(
        snapshot,
        topics=topics,
        tf_edges=frozenset(
            edge for edge in snapshot.tf_edges if "laser_scan_frame" not in edge
        ),
        diagnostics=diagnostics,
    )

    mode, results = evaluate_snapshot(snapshot, "hardware", check_lidar=False)

    assert mode == "hardware"
    assert not any(result.name == "/scan" for result in results)
    assert all(result.level == CheckLevel.PASS for result in results)


def test_warning_exit_policy_and_report_are_stable():
    motor = healthy_motor(temperature=72.0)
    mode, results = evaluate_snapshot(healthy_snapshot(motor=motor), "hardware")
    assert report_exit_code(results, strict=False) == 0
    assert report_exit_code(results, strict=True) == 1
    report = format_report(mode, 3.0, results)
    assert "STATUS" in report
    assert "Titan temperature" in report
    assert "1 WARN" in report


def test_untrusted_titan_temperature_is_reported_but_not_failed():
    motor = healthy_motor(temperature=-3.0, temperature_safety_enabled=False)
    _mode, results = evaluate_snapshot(healthy_snapshot(motor=motor), "hardware")
    temperature = next(result for result in results if result.name == "Titan temperature")
    assert temperature.level == CheckLevel.WARN
    assert "excluded from the motion safety gate" in temperature.detail
    assert report_exit_code(results, strict=False) == 0


def test_robot_check_node_source_has_no_publishers_or_command_clients():
    source = inspect.getsource(RobotCheckNode)
    assert "create_publisher" not in source
    assert "SwitchController" not in source
    assert "SetParameters" not in source
    assert "TransformListener" in source
    assert "TFMessage" not in source
