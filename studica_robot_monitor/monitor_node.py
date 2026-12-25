"""ROS 2 node that turns robot telemetry into standard diagnostics."""

from __future__ import annotations

import math
import os
import shutil
import time
from typing import Dict, Iterable, Optional

from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ListControllers
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from diagnostic_updater import DiagnosticStatusWrapper, TimeStampStatus, TimeStampStatusParam
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Imu, LaserScan
from tf2_ros import Buffer, TransformListener

from studica_robot_monitor.health import ERROR, OK, STALE, WARN, age_health, motor_health
from studica_robot_monitor.msg import MotorTelemetry, MotorTelemetryArray


SAFETY_GATE_STATES = {
    0: "WAITING_FOR_SAFE_RELEASE",
    1: "READY",
    2: "ENABLED",
    3: "FAULT_LATCHED",
}
SAFETY_FAULT_REASONS = {
    0: "NONE",
    1: "INPUT_INVALID",
    2: "ESTOP_NOT_OK",
    3: "DRIVE_UNHEALTHY",
    4: "TIME_INVALID",
}
SAFETY_INTERFACES = {
    "input_valid",
    "estop_ok",
    "start_active",
    "reset_active",
    "stop_ok",
    "start_led_on",
    "stop_led_on",
    "drive_healthy",
    "motion_enabled",
    "gate_state",
    "fault_reason",
}


def _value(key: str, value: object) -> KeyValue:
    item = KeyValue()
    item.key = key
    item.value = str(value)
    return item


def _finite(values: Iterable[float]) -> bool:
    return all(math.isfinite(value) for value in values)


def camera_info_error(message: CameraInfo) -> Optional[str]:
    """Return a concise reason when camera stream metadata is malformed."""
    stamp = message.header.stamp
    if not message.header.frame_id.strip():
        return "camera frame ID is empty"
    if stamp.sec < 0 or stamp.nanosec < 0 or stamp.nanosec >= 1_000_000_000:
        return "camera timestamp is invalid"
    if stamp.sec == 0 and stamp.nanosec == 0:
        return "camera timestamp is zero"
    if message.width <= 0 or message.height <= 0:
        return "camera dimensions are invalid"
    return None


class RobotMonitor(Node):
    """Monitor motor, sensor, controller, TF, and host-compute health."""

    def __init__(self) -> None:
        super().__init__("studica_robot_monitor")

        self.declare_parameter(
            "wheel_joints",
            [
                "front_left_wheel_joint",
                "front_right_wheel_joint",
                "rear_left_wheel_joint",
                "rear_right_wheel_joint",
            ],
        )
        self.declare_parameter("motor_channels", [2, 0, 3, 1])
        self.declare_parameter(
            "required_controllers",
            ["joint_state_broadcaster", "imu_sensor_broadcaster", "robot_base_controller"],
        )
        self.declare_parameter("feedback_warn_timeout_sec", 0.1)
        self.declare_parameter("feedback_error_timeout_sec", 0.25)
        self.declare_parameter("sensor_warn_timeout_sec", 0.5)
        self.declare_parameter("sensor_error_timeout_sec", 2.0)
        self.declare_parameter("camera_warn_timeout_sec", 1.0)
        self.declare_parameter("camera_error_timeout_sec", 3.0)
        self.declare_parameter("max_wheel_velocity_rad_s", 20.0)
        self.declare_parameter("temperature_warn_c", 70.0)
        self.declare_parameter("temperature_error_c", 80.0)
        self.declare_parameter("temperature_warn_timeout_sec", 1.5)
        self.declare_parameter("temperature_error_timeout_sec", 3.0)
        self.declare_parameter("disk_warn_percent", 85.0)
        self.declare_parameter("disk_error_percent", 95.0)
        self.declare_parameter("memory_warn_percent", 85.0)
        self.declare_parameter("memory_error_percent", 95.0)
        self.declare_parameter("monitor_lidar", True)
        self.declare_parameter("monitor_camera", True)
        self.declare_parameter("monitor_color_camera", True)
        self.declare_parameter("monitor_depth_camera", True)
        self.declare_parameter("monitor_hardware_safety", False)
        self.declare_parameter("imu_topic", "/imu")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("color_info_topic", "/camera/color/camera_info")
        self.declare_parameter("depth_info_topic", "/camera/depth/camera_info")
        self.declare_parameter(
            "required_transforms",
            [
                "odom:base_footprint",
                "base_link:imu_link",
                "base_link:laser_scan_frame",
                "base_link:camera_link",
            ],
        )

        joints = list(self.get_parameter("wheel_joints").value)
        channels = list(self.get_parameter("motor_channels").value)
        if len(joints) != len(channels) or not joints:
            raise ValueError("wheel_joints and motor_channels must be nonempty and equal length")
        self._wheel_channels = dict(zip(joints, channels))
        self._required_controllers = set(self.get_parameter("required_controllers").value)
        self._warn_feedback = float(self.get_parameter("feedback_warn_timeout_sec").value)
        self._error_feedback = float(self.get_parameter("feedback_error_timeout_sec").value)
        self._warn_sensor = float(self.get_parameter("sensor_warn_timeout_sec").value)
        self._error_sensor = float(self.get_parameter("sensor_error_timeout_sec").value)
        self._warn_camera = float(self.get_parameter("camera_warn_timeout_sec").value)
        self._error_camera = float(self.get_parameter("camera_error_timeout_sec").value)
        self._max_wheel_velocity = float(self.get_parameter("max_wheel_velocity_rad_s").value)
        self._temperature_warn = float(self.get_parameter("temperature_warn_c").value)
        self._temperature_error = float(self.get_parameter("temperature_error_c").value)
        self._temperature_warn_timeout = float(
            self.get_parameter("temperature_warn_timeout_sec").value
        )
        self._temperature_error_timeout = float(
            self.get_parameter("temperature_error_timeout_sec").value
        )
        self._monitor_lidar = bool(self.get_parameter("monitor_lidar").value)
        self._monitor_camera = bool(self.get_parameter("monitor_camera").value)
        self._monitor_color_camera = self._monitor_camera and bool(
            self.get_parameter("monitor_color_camera").value
        )
        self._monitor_depth_camera = self._monitor_camera and bool(
            self.get_parameter("monitor_depth_camera").value
        )
        self._monitor_hardware_safety = bool(
            self.get_parameter("monitor_hardware_safety").value
        )

        # Humble TimeStampStatus compares against the host clock. Physical data only.
        self._joint_timing = TimeStampStatus(TimeStampStatusParam(0.0, 0.25))
        self._last_seen: Dict[str, float] = {}
        self._rates: Dict[str, float] = {}
        self._joint_interfaces: Dict[str, Dict[str, float]] = {}
        self._titan_interfaces: Dict[str, float] = {}
        self._hardware_safety_interfaces: Dict[str, float] = {}
        self._last_imu: Optional[Imu] = None
        self._last_scan: Optional[LaserScan] = None
        self._last_odom: Optional[Odometry] = None
        self._last_color: Optional[CameraInfo] = None
        self._last_depth: Optional[CameraInfo] = None
        self._controller_states: Dict[str, str] = {}
        self._controller_query_pending = False
        self._bad_since: Dict[str, float] = {}

        self._motor_publisher = self.create_publisher(MotorTelemetryArray, "/robot_status/motors", 10)
        self._diagnostic_publisher = self.create_publisher(DiagnosticArray, "/diagnostics", 10)

        self.create_subscription(DynamicJointState, "/dynamic_joint_states", self._on_joint_state, 10)
        self.create_subscription(
            Imu,
            str(self.get_parameter("imu_topic").value),
            lambda message: self._record("imu", message),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter("odom_topic").value),
            lambda message: self._record("odom", message),
            qos_profile_sensor_data,
        )
        if self._monitor_lidar:
            self.create_subscription(
                LaserScan,
                str(self.get_parameter("scan_topic").value),
                lambda message: self._record("scan", message),
                qos_profile_sensor_data,
            )
        if self._monitor_color_camera:
            self.create_subscription(
                CameraInfo,
                str(self.get_parameter("color_info_topic").value),
                lambda message: self._record("color", message),
                qos_profile_sensor_data,
            )
        if self._monitor_depth_camera:
            self.create_subscription(
                CameraInfo,
                str(self.get_parameter("depth_info_topic").value),
                lambda message: self._record("depth", message),
                qos_profile_sensor_data,
            )

        self._controller_client = self.create_client(ListControllers, "/controller_manager/list_controllers")
        self._tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.create_timer(0.05, self._publish_motor_status)
        self.create_timer(1.0, self._publish_diagnostics)
        self.create_timer(1.0, self._request_controller_states)
        self.get_logger().info("Robot health monitor started")

    @staticmethod
    def _now() -> float:
        return time.monotonic()

    def _record(self, key: str, message: object) -> None:
        now = self._now()
        previous = self._last_seen.get(key)
        if previous is not None and now > previous:
            instant_rate = 1.0 / (now - previous)
            self._rates[key] = 0.8 * self._rates.get(key, instant_rate) + 0.2 * instant_rate
        self._last_seen[key] = now
        setattr(self, f"_last_{key}", message)

    def _on_joint_state(self, message: DynamicJointState) -> None:
        if self._monitor_hardware_safety and not self.get_clock().ros_time_is_active:
            self._joint_timing.tick(Time.from_msg(message.header.stamp))
        self._record("joints", message)
        parsed: Dict[str, Dict[str, float]] = {}
        for name, interface_values in zip(message.joint_names, message.interface_values):
            parsed[name] = dict(zip(interface_values.interface_names, interface_values.values))
        self._joint_interfaces = parsed
        self._titan_interfaces = parsed.get("titan_controller", {})
        self._hardware_safety_interfaces = parsed.get("hardware_safety", {})

    def _age(self, key: str) -> float:
        stamp = self._last_seen.get(key)
        return math.inf if stamp is None else max(0.0, self._now() - stamp)

    def _request_controller_states(self) -> None:
        if self._controller_query_pending or not self._controller_client.service_is_ready():
            return
        self._controller_query_pending = True
        future = self._controller_client.call_async(ListControllers.Request())
        future.add_done_callback(self._controller_response)

    def _controller_response(self, future: object) -> None:
        self._controller_query_pending = False
        try:
            response = future.result()
        except Exception as exc:  # rclpy service errors are runtime exceptions
            self.get_logger().warn(f"Controller state query failed: {exc}")
            return
        self._controller_states = {controller.name: controller.state for controller in response.controller}
        self._last_seen["controllers"] = self._now()

    @staticmethod
    def _status(level: int, name: str, message: str, values: Iterable[KeyValue] = ()) -> DiagnosticStatus:
        status = DiagnosticStatus()
        # Humble generates uint8 fields as a one-byte ``bytes`` value in Python.
        status.level = bytes((int(level),))
        status.name = name
        status.message = message
        status.hardware_id = "studica-class-4wd"
        status.values = list(values)
        return status

    def _persistent(self, key: str, condition: bool, duration: float) -> bool:
        now = self._now()
        if not condition:
            self._bad_since.pop(key, None)
            return False
        started = self._bad_since.setdefault(key, now)
        return now - started >= duration

    def _motor_message(self, joint_name: str, channel: int) -> MotorTelemetry:
        interfaces = self._joint_interfaces.get(joint_name, {})
        target = interfaces.get("commanded_velocity", math.nan)
        actual = interfaces.get("velocity", math.nan)
        position = interfaces.get("position", math.nan)
        feedback_age = interfaces.get("feedback_age", math.inf)
        fresh = interfaces.get("encoder_fresh", 0.0) >= 0.5
        saturated = interfaces.get("command_saturated", 0.0) >= 0.5
        health = motor_health(
            target,
            actual,
            feedback_age,
            fresh,
            saturated,
            self._warn_feedback,
            self._error_feedback,
        )

        level = health.level
        message = health.message
        moving = math.isfinite(target) and abs(target) > 0.5
        stuck = moving and math.isfinite(actual) and abs(actual) < 0.2
        if self._persistent(f"stuck:{joint_name}", stuck, 0.5):
            level, message = ERROR, "encoder is stuck while wheel is commanded"
        overspeed = math.isfinite(actual) and abs(actual) > self._max_wheel_velocity * 1.05
        if self._persistent(f"overspeed:{joint_name}", overspeed, 0.1):
            level, message = ERROR, "wheel overspeed"

        motor = MotorTelemetry()
        motor.joint_name = joint_name
        motor.motor_channel = int(channel)
        motor.target_velocity_rad_s = target
        motor.measured_velocity_rad_s = actual
        motor.velocity_error_rad_s = target - actual
        motor.position_rad = position
        motor.feedback_age_sec = feedback_age
        motor.encoder_fresh = fresh
        motor.command_saturated = saturated
        motor.health_level = level
        motor.health_message = message
        return motor

    def _publish_motor_status(self) -> None:
        message = MotorTelemetryArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "base_link"
        message.motors = [
            self._motor_message(joint_name, channel)
            for joint_name, channel in self._wheel_channels.items()
        ]
        titan = self._titan_interfaces
        message.controller_temperature_c = titan.get("controller_temperature", math.nan)
        message.temperature_age_sec = titan.get("temperature_age", math.inf)
        message.temperature_safety_enabled = (
            titan.get("temperature_safety_enabled", 1.0) >= 0.5
        )
        message.pid_supported = titan.get("pid_supported", 0.0) >= 0.5
        message.pid_type = max(0, int(titan.get("pid_type", 0.0)))
        message.fault_latched = titan.get("fault_latched", 0.0) >= 0.5
        message.firmware_major = max(0, int(titan.get("firmware_major", 0.0)))
        message.firmware_minor = max(0, int(titan.get("firmware_minor", 0.0)))
        message.firmware_patch = max(0, int(titan.get("firmware_patch", 0.0)))
        self._motor_publisher.publish(message)

    def _motor_diagnostics(self) -> list[DiagnosticStatus]:
        statuses = []
        motors = [self._motor_message(name, channel) for name, channel in self._wheel_channels.items()]
        for motor in motors:
            statuses.append(
                self._status(
                    motor.health_level,
                    f"Robot/Motors/{motor.joint_name}",
                    motor.health_message,
                    [
                        _value("motor_channel", motor.motor_channel),
                        _value("target_rad_s", f"{motor.target_velocity_rad_s:.4f}"),
                        _value("actual_rad_s", f"{motor.measured_velocity_rad_s:.4f}"),
                        _value("error_rad_s", f"{motor.velocity_error_rad_s:.4f}"),
                        _value("feedback_age_sec", f"{motor.feedback_age_sec:.4f}"),
                        _value("encoder_fresh", motor.encoder_fresh),
                        _value("saturated", motor.command_saturated),
                    ],
                )
            )

        for side, front, rear in (
            ("left", "front_left_wheel_joint", "rear_left_wheel_joint"),
            ("right", "front_right_wheel_joint", "rear_right_wheel_joint"),
        ):
            values = {motor.joint_name: motor.measured_velocity_rad_s for motor in motors}
            if front not in values or rear not in values:
                continue
            front_velocity, rear_velocity = values[front], values[rear]
            disagreement = (
                _finite((front_velocity, rear_velocity))
                and max(abs(front_velocity), abs(rear_velocity)) > 0.5
                and abs(front_velocity - rear_velocity)
                > max(0.5, 0.2 * max(abs(front_velocity), abs(rear_velocity)))
            )
            persistent = self._persistent(f"side:{side}", disagreement, 1.0)
            statuses.append(
                self._status(
                    WARN if persistent else OK,
                    f"Robot/Motors/{side}_side_agreement",
                    "wheel velocities disagree" if persistent else "wheel velocities agree",
                    [
                        _value("front_rad_s", f"{front_velocity:.4f}"),
                        _value("rear_rad_s", f"{rear_velocity:.4f}"),
                    ],
                )
            )
        return statuses

    def _titan_diagnostic(self) -> DiagnosticStatus:
        titan = self._titan_interfaces
        if not titan:
            return self._status(STALE, "Robot/Control/Titan", "Titan controller state is missing")
        temperature = titan.get("controller_temperature", math.nan)
        temperature_age = titan.get("temperature_age", math.inf)
        temperature_safety_enabled = titan.get("temperature_safety_enabled", 1.0) >= 0.5
        pid_supported = titan.get("pid_supported", 0.0) >= 0.5
        pid_type = max(0, int(titan.get("pid_type", 0.0)))
        fault_latched = titan.get("fault_latched", 0.0) >= 0.5
        level, message = OK, "Titan controller healthy"
        if fault_latched or (pid_type == 2 and not pid_supported):
            level, message = ERROR, "Titan PID unsupported or fault latched"
        elif not temperature_safety_enabled:
            level, message = WARN, "Titan temperature telemetry is untrusted and not safety-rated"
        elif not math.isfinite(temperature):
            level, message = ERROR, "Titan temperature telemetry is invalid"
        elif temperature >= self._temperature_error:
            level, message = ERROR, "Titan controller overtemperature"
        elif temperature_age > self._temperature_error_timeout:
            level, message = ERROR, "Titan controller temperature telemetry is stale"
        elif temperature >= self._temperature_warn:
            level, message = WARN, "Titan controller temperature is high"
        elif temperature_age > self._temperature_warn_timeout:
            level, message = WARN, "Titan controller temperature telemetry is delayed"
        return self._status(
            level,
            "Robot/Control/Titan",
            message,
            [
                _value("temperature_c", temperature),
                _value("temperature_age_sec", temperature_age),
                _value("temperature_safety_enabled", temperature_safety_enabled),
                _value("pid_supported", pid_supported),
                _value("pid_type", pid_type),
                _value("fault_latched", fault_latched),
                _value(
                    "firmware",
                    f"{int(titan.get('firmware_major', 0))}."
                    f"{int(titan.get('firmware_minor', 0))}."
                    f"{int(titan.get('firmware_patch', 0))}",
                ),
            ],
        )

    def _hardware_safety_diagnostic(self) -> DiagnosticStatus:
        safety = self._hardware_safety_interfaces
        if not safety:
            return self._status(
                ERROR,
                "Robot/Control/HardwareSafety",
                "hardware safety state is missing",
            )

        missing = sorted(SAFETY_INTERFACES - safety.keys())
        if missing:
            return self._status(
                ERROR,
                "Robot/Control/HardwareSafety",
                f"hardware safety interfaces missing: {', '.join(missing)}",
            )
        if not _finite(safety[name] for name in SAFETY_INTERFACES):
            return self._status(
                ERROR,
                "Robot/Control/HardwareSafety",
                "hardware safety state contains non-finite values",
            )

        boolean_names = (
            "input_valid",
            "estop_ok",
            "start_active",
            "reset_active",
            "stop_ok",
            "start_led_on",
            "stop_led_on",
            "drive_healthy",
            "motion_enabled",
        )
        malformed_booleans = sorted(
            name for name in boolean_names if safety[name] not in (0.0, 1.0)
        )
        gate_state_value = safety["gate_state"]
        fault_reason_value = safety["fault_reason"]
        gate_state = int(gate_state_value)
        fault_reason = int(fault_reason_value)
        if (
            malformed_booleans
            or gate_state_value != float(gate_state)
            or gate_state not in SAFETY_GATE_STATES
            or fault_reason_value != float(fault_reason)
            or fault_reason not in SAFETY_FAULT_REASONS
        ):
            return self._status(
                ERROR,
                "Robot/Control/HardwareSafety",
                "hardware safety state encoding is invalid",
            )

        input_valid = safety["input_valid"] == 1.0
        estop_ok = safety["estop_ok"] == 1.0
        start_active = safety["start_active"] == 1.0
        stop_ok = safety["stop_ok"] == 1.0
        drive_healthy = safety["drive_healthy"] == 1.0
        motion_enabled = safety["motion_enabled"] == 1.0
        state_name = SAFETY_GATE_STATES[gate_state]
        fault_name = SAFETY_FAULT_REASONS[fault_reason]
        values = [
            _value("input_valid", input_valid),
            _value("estop_ok", estop_ok),
            _value("start_active", start_active),
            _value("reset_active", safety["reset_active"] == 1.0),
            _value("stop_ok", stop_ok),
            _value("drive_healthy", drive_healthy),
            _value("motion_enabled", motion_enabled),
            _value("gate_state", state_name),
            _value("fault_reason", fault_name),
        ]

        if motion_enabled != (gate_state == 2):
            return self._status(
                ERROR,
                "Robot/Control/HardwareSafety",
                "motion authorization and gate state disagree",
                values,
            )
        if (
            (gate_state == 3) != (fault_reason != 0)
            or safety["start_led_on"] != float(motion_enabled)
            or safety["stop_led_on"] != float(not motion_enabled)
            or (motion_enabled and not (input_valid and estop_ok and stop_ok and drive_healthy))
        ):
            return self._status(
                ERROR, "Robot/Control/HardwareSafety",
                "hardware safety state is inconsistent", values,
            )
        if not input_valid:
            level, message = ERROR, "physical safety input read is invalid"
        elif not estop_ok:
            level, message = ERROR, "physical E-stop status is not OK"
        elif not drive_healthy:
            level, message = ERROR, "drive health blocks local authorization"
        elif gate_state == 3 or fault_reason != 0:
            level, message = ERROR, f"local safety fault latched: {fault_name}"
        elif not stop_ok:
            level, message = WARN, "physical Stop is pressed or its circuit is open"
        elif gate_state == 0:
            level, message = WARN, "waiting for Start and Reset to be released"
        elif gate_state == 1 and start_active:
            level, message = WARN, "Start button debounce is in progress"
        elif gate_state == 1:
            level, message = OK, "hardware safe and ready; waiting for a fresh Start press"
        else:
            level, message = OK, "local hardware motion authorization is active"

        return self._status(
            level,
            "Robot/Control/HardwareSafety",
            message,
            values,
        )

    def _sensor_diagnostics(self) -> list[DiagnosticStatus]:
        statuses = []

        age = self._age("imu")
        age_result = age_health(age, self._warn_sensor, self._error_sensor)
        level, message = age_result.level, age_result.message
        if self._last_imu is not None:
            orientation = self._last_imu.orientation
            values = (orientation.x, orientation.y, orientation.z, orientation.w)
            norm = math.sqrt(sum(value * value for value in values)) if _finite(values) else math.nan
            vectors = (
                self._last_imu.angular_velocity.x,
                self._last_imu.angular_velocity.y,
                self._last_imu.angular_velocity.z,
                self._last_imu.linear_acceleration.x,
                self._last_imu.linear_acceleration.y,
                self._last_imu.linear_acceleration.z,
            )
            if not _finite(values + vectors) or norm < 0.9 or norm > 1.1:
                level, message = ERROR, "invalid IMU quaternion or vector"
        statuses.append(
            self._status(
                level,
                "Robot/Sensors/IMU",
                message,
                [_value("age_sec", age), _value("rate_hz", f"{self._rates.get('imu', 0.0):.2f}")],
            )
        )

        if self._monitor_lidar:
            age = self._age("scan")
            result = age_health(age, self._warn_sensor, self._error_sensor)
            level, message = result.level, result.message
            if self._last_scan is not None:
                valid = (
                    bool(self._last_scan.ranges)
                    and math.isfinite(self._last_scan.range_min)
                    and math.isfinite(self._last_scan.range_max)
                    and self._last_scan.range_min < self._last_scan.range_max
                    and self._last_scan.angle_increment != 0.0
                )
                if not valid:
                    level, message = ERROR, "malformed laser scan"
            statuses.append(
                self._status(
                    level,
                    "Robot/Sensors/LiDAR",
                    message,
                    [_value("age_sec", age), _value("rate_hz", f"{self._rates.get('scan', 0.0):.2f}")],
                )
            )

        camera_streams = []
        if self._monitor_color_camera:
            camera_streams.append(("color", "Color Camera"))
        if self._monitor_depth_camera:
            camera_streams.append(("depth", "Depth Camera"))
        for key, label in camera_streams:
            age = self._age(key)
            result = age_health(age, self._warn_camera, self._error_camera)
            level, message = result.level, result.message
            camera_info = getattr(self, f"_last_{key}")
            values = [
                _value("age_sec", age),
                _value("rate_hz", f"{self._rates.get(key, 0.0):.2f}"),
            ]
            if camera_info is not None:
                metadata_error = camera_info_error(camera_info)
                if metadata_error is not None:
                    level, message = ERROR, metadata_error
                values.extend(
                    [
                        _value("frame_id", camera_info.header.frame_id),
                        _value("width", camera_info.width),
                        _value("height", camera_info.height),
                        _value(
                            "stamp",
                            f"{camera_info.header.stamp.sec}."
                            f"{camera_info.header.stamp.nanosec:09d}",
                        ),
                    ]
                )
            statuses.append(
                self._status(
                    level,
                    f"Robot/Sensors/{label}",
                    message,
                    values,
                )
            )

        age = self._age("odom")
        result = age_health(age, self._warn_sensor, self._error_sensor)
        level, message = result.level, result.message
        if self._last_odom is not None:
            pose = self._last_odom.pose.pose
            twist = self._last_odom.twist.twist
            values = (
                pose.position.x,
                pose.position.y,
                pose.position.z,
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
                twist.linear.x,
                twist.angular.z,
            )
            if not _finite(values):
                level, message = ERROR, "non-finite odometry"
        statuses.append(
            self._status(
                level,
                "Robot/Control/Odometry",
                message,
                [_value("age_sec", age), _value("rate_hz", f"{self._rates.get('odom', 0.0):.2f}")],
            )
        )
        return statuses

    def _controller_diagnostic(self) -> DiagnosticStatus:
        age = self._age("controllers")
        if age > 3.0:
            return self._status(STALE, "Robot/Control/Controllers", "controller manager unavailable")
        missing = sorted(
            controller
            for controller in self._required_controllers
            if self._controller_states.get(controller) != "active"
        )
        return self._status(
            ERROR if missing else OK,
            "Robot/Control/Controllers",
            f"inactive or missing: {', '.join(missing)}" if missing else "required controllers active",
            [_value(name, self._controller_states.get(name, "missing")) for name in sorted(self._required_controllers)],
        )

    def _tf_diagnostic(self) -> DiagnosticStatus:
        missing = []
        configured = self.get_parameter("required_transforms").value
        for transform in configured:
            if ":" not in transform:
                missing.append(f"invalid({transform})")
                continue
            target, source = transform.split(":", 1)
            if not self._tf_buffer.can_transform(target, source, Time(), timeout=Duration(seconds=0.02)):
                missing.append(transform)
        return self._status(
            ERROR if missing else OK,
            "Robot/Control/TF",
            f"missing transforms: {', '.join(missing)}" if missing else "required transforms available",
            [_value("required", ", ".join(configured))],
        )

    @staticmethod
    def _memory_percent() -> float:
        values: Dict[str, int] = {}
        try:
            with open("/proc/meminfo", encoding="utf-8") as stream:
                for line in stream:
                    key, raw = line.split(":", 1)
                    values[key] = int(raw.strip().split()[0])
            total = values["MemTotal"]
            available = values.get("MemAvailable", values.get("MemFree", 0))
            return 100.0 * (total - available) / total
        except (OSError, KeyError, ValueError, ZeroDivisionError):
            return math.nan

    @staticmethod
    def _cpu_temperature() -> float:
        candidates = (
            "/sys/class/thermal/thermal_zone0/temp",
            "/sys/class/hwmon/hwmon0/temp1_input",
        )
        for path in candidates:
            try:
                with open(path, encoding="utf-8") as stream:
                    value = float(stream.read().strip())
                return value / 1000.0 if value > 1000.0 else value
            except (OSError, ValueError):
                continue
        return math.nan

    def _compute_diagnostic(self) -> DiagnosticStatus:
        memory = self._memory_percent()
        disk = shutil.disk_usage("/")
        disk_percent = 100.0 * disk.used / disk.total
        temperature = self._cpu_temperature()
        load_1, load_5, load_15 = os.getloadavg()
        cpu_count = max(1, os.cpu_count() or 1)
        load_percent = 100.0 * load_1 / cpu_count
        memory_warn = float(self.get_parameter("memory_warn_percent").value)
        memory_error = float(self.get_parameter("memory_error_percent").value)
        disk_warn = float(self.get_parameter("disk_warn_percent").value)
        disk_error = float(self.get_parameter("disk_error_percent").value)
        level, message = OK, "compute resources healthy"
        if (
            not math.isfinite(memory)
            or memory >= memory_error
            or disk_percent >= disk_error
            or (math.isfinite(temperature) and temperature >= self._temperature_error)
        ):
            level, message = ERROR, "compute resource limit exceeded"
        elif (
            memory >= memory_warn
            or disk_percent >= disk_warn
            or load_percent >= 100.0
            or (math.isfinite(temperature) and temperature >= self._temperature_warn)
        ):
            level, message = WARN, "compute resource usage is high"
        return self._status(
            level,
            "Robot/Compute/Pi",
            message,
            [
                _value("cpu_load_1m_percent", f"{load_percent:.1f}"),
                _value("load_5m", f"{load_5:.2f}"),
                _value("load_15m", f"{load_15:.2f}"),
                _value("memory_used_percent", f"{memory:.1f}"),
                _value("disk_used_percent", f"{disk_percent:.1f}"),
                _value("cpu_temperature_c", f"{temperature:.1f}"),
            ],
        )

    def _timing_diagnostic(self) -> DiagnosticStatus:
        status = DiagnosticStatusWrapper()
        status.name = "Robot/Compute/Joint timestamps"
        status.hardware_id = "ROS 2 host"
        return self._joint_timing.run(status)

    def _publish_diagnostics(self) -> None:
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.status = self._motor_diagnostics()
        message.status.append(self._titan_diagnostic())
        if self._monitor_hardware_safety:
            message.status.append(self._hardware_safety_diagnostic())
            if not self.get_clock().ros_time_is_active:
                message.status.append(self._timing_diagnostic())
        message.status.extend(self._sensor_diagnostics())
        message.status.append(self._controller_diagnostic())
        message.status.append(self._tf_diagnostic())
        message.status.append(self._compute_diagnostic())
        self._diagnostic_publisher.publish(message)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = RobotMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
