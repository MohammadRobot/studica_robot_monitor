from control_msgs.msg import DynamicJointState, InterfaceValue
from diagnostic_msgs.msg import DiagnosticStatus
import rclpy
from sensor_msgs.msg import Imu, LaserScan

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
        pid_supported,
        pid_type,
        0.0,
        2.0,
        1.0,
        4.0,
    ]
    message.interface_values.append(titan)
    return message


def status_named(statuses, name):
    return next(status for status in statuses if status.name == name)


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
