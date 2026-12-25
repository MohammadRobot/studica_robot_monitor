from control_msgs.msg import DynamicJointState, InterfaceValue
from diagnostic_msgs.msg import DiagnosticStatus
import rclpy
from sensor_msgs.msg import CameraInfo, Imu, LaserScan

from studica_robot_monitor.health import ERROR, OK
from studica_robot_monitor.monitor_node import RobotMonitor


JOINTS = [
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
]


def dynamic_state(
    target=2.0,
    actual=2.0,
    age=0.01,
    fresh=1.0,
    temperature=40.0,
    pid_supported=1.0,
    pid_type=2.0,
    temperature_age=0.01,
    temperature_safety_enabled=1.0,
    safety=None,
):
    message = DynamicJointState()
    message.joint_names = JOINTS + ["titan_controller"]
    for _joint in JOINTS:
        interfaces = InterfaceValue()
        interfaces.interface_names = [
            "position",
            "velocity",
            "commanded_velocity",
            "feedback_age",
            "encoder_fresh",
            "command_saturated",
        ]
        interfaces.values = [1.0, actual, target, age, fresh, 0.0]
        message.interface_values.append(interfaces)
    titan = InterfaceValue()
    titan.interface_names = [
        "controller_temperature",
        "temperature_age",
        "temperature_safety_enabled",
        "pid_supported",
        "pid_type",
        "fault_latched",
        "firmware_major",
        "firmware_minor",
        "firmware_patch",
    ]
    titan.values = [
        temperature,
        temperature_age,
        temperature_safety_enabled,
        pid_supported,
        pid_type,
        0.0,
        2.0,
        1.0,
        4.0,
    ]
    message.interface_values.append(titan)
    if safety is not None:
        safety_values = {
            "input_valid": 1.0,
            "estop_ok": 1.0,
            "start_active": 0.0,
            "reset_active": 0.0,
            "stop_ok": 1.0,
            "start_led_on": 0.0,
            "stop_led_on": 1.0,
            "drive_healthy": 1.0,
            "motion_enabled": 0.0,
            "gate_state": 1.0,
            "fault_reason": 0.0,
        }
        safety_values.update(safety)
        hardware_safety = InterfaceValue()
        hardware_safety.interface_names = list(safety_values)
        hardware_safety.values = list(safety_values.values())
        message.joint_names.append("hardware_safety")
        message.interface_values.append(hardware_safety)
    return message


def status_named(statuses, name):
    return next(status for status in statuses if status.name == name)


def camera_info(frame_id="camera_optical_frame", width=640, height=480):
    message = CameraInfo()
    message.header.stamp.sec = 123
    message.header.stamp.nanosec = 456
    message.header.frame_id = frame_id
    message.width = width
    message.height = height
    return message


def test_synthetic_healthy_stale_reversed_stuck_and_recovery():
    rclpy.init()
    node = RobotMonitor()
    now = [100.0]
    node._now = lambda: now[0]
    try:
        node._on_joint_state(dynamic_state())
        healthy = node._motor_message(JOINTS[0], 2)
        assert healthy.health_level == OK

        node._on_joint_state(dynamic_state(age=0.5, fresh=0.0))
        assert node._motor_message(JOINTS[0], 2).health_level == ERROR

        node._on_joint_state(dynamic_state(actual=-2.0))
        reversed_motor = node._motor_message(JOINTS[0], 2)
        assert reversed_motor.health_level == ERROR
        assert "reversed" in reversed_motor.health_message

        node._on_joint_state(dynamic_state(actual=0.0))
        node._motor_message(JOINTS[0], 2)
        now[0] += 0.6
        stuck = node._motor_message(JOINTS[0], 2)
        assert stuck.health_level == ERROR
        assert "stuck" in stuck.health_message

        node._on_joint_state(dynamic_state())
        recovered = node._motor_message(JOINTS[0], 2)
        assert recovered.health_level == OK
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_synthetic_malformed_sensors_overtemperature_and_controllers():
    rclpy.init()
    node = RobotMonitor()
    now = [200.0]
    node._now = lambda: now[0]
    try:
        invalid_imu = Imu()
        invalid_imu.orientation.w = 0.0
        node._record("imu", invalid_imu)
        malformed_scan = LaserScan()
        malformed_scan.range_min = 10.0
        malformed_scan.range_max = 1.0
        malformed_scan.angle_increment = 0.0
        node._record("scan", malformed_scan)
        sensor_statuses = node._sensor_diagnostics()
        assert status_named(sensor_statuses, "Robot/Sensors/IMU").level == DiagnosticStatus.ERROR
        assert status_named(sensor_statuses, "Robot/Sensors/LiDAR").level == DiagnosticStatus.ERROR

        node._on_joint_state(dynamic_state(temperature=85.0))
        assert node._titan_diagnostic().level == DiagnosticStatus.ERROR

        node._on_joint_state(dynamic_state(temperature_age=2.0))
        assert node._titan_diagnostic().level == DiagnosticStatus.WARN

        node._on_joint_state(dynamic_state(temperature_age=3.1))
        assert node._titan_diagnostic().level == DiagnosticStatus.ERROR

        node._on_joint_state(
            dynamic_state(temperature=-3.0, temperature_safety_enabled=0.0)
        )
        untrusted = node._titan_diagnostic()
        assert untrusted.level == DiagnosticStatus.WARN
        assert "untrusted" in untrusted.message

        node._on_joint_state(dynamic_state(pid_supported=0.0, pid_type=0.0))
        assert node._titan_diagnostic().level == DiagnosticStatus.OK

        node._last_seen["controllers"] = now[0]
        node._controller_states = {"joint_state_broadcaster": "active"}
        assert node._controller_diagnostic().level == DiagnosticStatus.ERROR
        node._controller_states = {
            "joint_state_broadcaster": "active",
            "imu_sensor_broadcaster": "active",
            "robot_base_controller": "active",
        }
        assert node._controller_diagnostic().level == DiagnosticStatus.OK
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_camera_info_health_is_lightweight_and_validates_metadata():
    rclpy.init()
    node = RobotMonitor()
    now = [300.0]
    node._now = lambda: now[0]
    try:
        assert node.get_parameter("color_info_topic").value == "/camera/color/camera_info"
        assert node.get_parameter("depth_info_topic").value == "/camera/depth/camera_info"

        node._record("color", camera_info("camera_color_optical_frame"))
        node._record("depth", camera_info("camera_depth_optical_frame"))
        statuses = node._sensor_diagnostics()

        color = status_named(statuses, "Robot/Sensors/Color Camera")
        depth = status_named(statuses, "Robot/Sensors/Depth Camera")
        assert color.level == DiagnosticStatus.OK
        assert depth.level == DiagnosticStatus.OK
        color_values = {value.key: value.value for value in color.values}
        assert color_values["frame_id"] == "camera_color_optical_frame"
        assert color_values["width"] == "640"
        assert color_values["height"] == "480"
        assert color_values["stamp"] == "123.000000456"

        node._record("color", camera_info(frame_id=""))
        malformed = status_named(node._sensor_diagnostics(), "Robot/Sensors/Color Camera")
        assert malformed.level == DiagnosticStatus.ERROR
        assert malformed.message == "camera frame ID is empty"

        invalid_dimensions = camera_info(width=0)
        node._record("depth", invalid_dimensions)
        malformed = status_named(node._sensor_diagnostics(), "Robot/Sensors/Depth Camera")
        assert malformed.level == DiagnosticStatus.ERROR
        assert malformed.message == "camera dimensions are invalid"

        zero_stamp = camera_info()
        zero_stamp.header.stamp.sec = 0
        zero_stamp.header.stamp.nanosec = 0
        node._record("depth", zero_stamp)
        malformed = status_named(node._sensor_diagnostics(), "Robot/Sensors/Depth Camera")
        assert malformed.level == DiagnosticStatus.ERROR
        assert malformed.message == "camera timestamp is zero"
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_disabled_color_stream_is_not_reported_as_missing():
    rclpy.init()
    node = RobotMonitor()
    now = [400.0]
    node._now = lambda: now[0]
    try:
        node._monitor_color_camera = False
        node._record("depth", camera_info("camera_depth_optical_frame", 320, 240))

        statuses = node._sensor_diagnostics()
        names = {status.name for status in statuses}
        assert "Robot/Sensors/Color Camera" not in names
        assert status_named(statuses, "Robot/Sensors/Depth Camera").level == DiagnosticStatus.OK
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_hardware_safety_diagnostic_is_fail_closed_and_state_aware():
    rclpy.init()
    node = RobotMonitor()
    node._monitor_hardware_safety = True
    try:
        node._on_joint_state(dynamic_state())
        missing = node._hardware_safety_diagnostic()
        assert missing.level == DiagnosticStatus.ERROR
        assert missing.message == "hardware safety state is missing"

        node._on_joint_state(dynamic_state(safety={}))
        ready = node._hardware_safety_diagnostic()
        assert ready.level == DiagnosticStatus.OK
        assert "ready" in ready.message

        node._on_joint_state(
            dynamic_state(
                safety={
                    "start_active": 0.0,
                    "start_led_on": 1.0,
                    "stop_led_on": 0.0,
                    "motion_enabled": 1.0,
                    "gate_state": 2.0,
                }
            )
        )
        enabled = node._hardware_safety_diagnostic()
        assert enabled.level == DiagnosticStatus.OK
        assert "authorization is active" in enabled.message

        for unsafe_values, expected in (
            ({"input_valid": 0.0, "gate_state": 3.0, "fault_reason": 1.0}, "input read"),
            ({"estop_ok": 0.0, "gate_state": 3.0, "fault_reason": 2.0}, "E-stop"),
            ({"drive_healthy": 0.0, "gate_state": 3.0, "fault_reason": 3.0}, "drive health"),
            ({"gate_state": 3.0, "fault_reason": 4.0}, "fault latched"),
            ({"motion_enabled": 1.0}, "disagree"),
        ):
            node._on_joint_state(dynamic_state(safety=unsafe_values))
            unsafe = node._hardware_safety_diagnostic()
            assert unsafe.level == DiagnosticStatus.ERROR
            assert expected in unsafe.message

        node._on_joint_state(dynamic_state(safety={"stop_ok": 0.0}))
        assert "Stop" in node._hardware_safety_diagnostic().message

        node._on_joint_state(
            dynamic_state(safety={"start_active": 1.0, "gate_state": 0.0})
        )
        waiting = node._hardware_safety_diagnostic()
        assert waiting.level == DiagnosticStatus.WARN
        assert "released" in waiting.message
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_physical_joint_timing_uses_standard_status_and_preserves_stamp():
    rclpy.init()
    node = RobotMonitor()
    node._monitor_hardware_safety = True
    try:
        assert node._timing_diagnostic().level == DiagnosticStatus.WARN
        for offset, level in [(1, DiagnosticStatus.ERROR), (-1, DiagnosticStatus.ERROR),
                              (0, DiagnosticStatus.OK)]:
            msg = dynamic_state()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.stamp.sec += offset
            sent = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            node._on_joint_state(msg)
            status = node._timing_diagnostic()
            assert isinstance(status, DiagnosticStatus)
            assert status.name == "Robot/Compute/Joint timestamps"
            assert status.level == level
            assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == sent
    finally:
        node.destroy_node()
        rclpy.shutdown()
