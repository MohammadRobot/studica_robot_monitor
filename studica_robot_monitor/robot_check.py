"""Read-only classroom readiness check for a running Studica robot."""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from enum import IntEnum
import math
import sys
import time
from typing import Dict, Iterable, Optional, Sequence, Tuple

from controller_manager_msgs.srv import ListControllers
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Imu, JointState, LaserScan
from tf2_ros import Buffer, TransformListener

from studica_robot_monitor.msg import MotorTelemetryArray


class CheckLevel(IntEnum):
    """Severity used by the command-line report."""

    PASS = 0
    WARN = 1
    FAIL = 2


@dataclass(frozen=True)
class CheckResult:
    """One row in a robot-check report."""

    name: str
    level: CheckLevel
    detail: str


@dataclass(frozen=True)
class TopicObservation:
    """Graph and sample information for one topic."""

    publishers: int = 0
    subscribers: int = 0
    samples: int = 0
    first_sample: Optional[float] = None
    last_sample: Optional[float] = None

    @property
    def rate_hz(self) -> Optional[float]:
        if (
            self.samples < 2
            or self.first_sample is None
            or self.last_sample is None
            or self.last_sample <= self.first_sample
        ):
            return None
        return (self.samples - 1) / (self.last_sample - self.first_sample)


@dataclass(frozen=True)
class DiagnosticEntry:
    """ROS diagnostic data reduced to fields needed by the checker."""

    name: str
    level: int
    message: str


@dataclass(frozen=True)
class MotorObservation:
    """Read-only per-wheel state used by pure evaluation rules."""

    joint_name: str
    feedback_age_sec: float
    encoder_fresh: bool
    health_level: int
    health_message: str


@dataclass(frozen=True)
class MotorControllerObservation:
    """Titan and wheel state copied from ``/robot_status/motors``."""

    received: bool = False
    motors: Tuple[MotorObservation, ...] = ()
    temperature_c: float = math.nan
    temperature_age_sec: float = math.inf
    temperature_safety_enabled: bool = True
    pid_supported: bool = False
    pid_type: int = 0
    fault_latched: bool = False
    firmware: Tuple[int, int, int] = (0, 0, 0)


@dataclass(frozen=True)
class RobotSnapshot:
    """All observations collected during one read-only sampling window."""

    topics: Dict[str, TopicObservation] = field(default_factory=dict)
    controller_service_responded: bool = False
    controllers: Dict[str, str] = field(default_factory=dict)
    tf_edges: frozenset[Tuple[str, str]] = frozenset()
    diagnostics_received: bool = False
    diagnostics: Tuple[DiagnosticEntry, ...] = ()
    motor: MotorControllerObservation = MotorControllerObservation()


@dataclass
class _MutableTopicObservation:
    samples: int = 0
    first_sample: Optional[float] = None
    last_sample: Optional[float] = None


TOPIC_REQUIREMENTS = (
    ("/cmd_vel", None),
    ("/odom", 2.0),
    ("/imu", 5.0),
    ("/scan", 1.0),
    ("/joint_states", 5.0),
)


REQUIRED_CONTROLLERS = (
    "joint_state_broadcaster",
    "imu_sensor_broadcaster",
    "robot_base_controller",
)

EXPECTED_WHEELS = frozenset(
    (
        "front_left_wheel_joint",
        "front_right_wheel_joint",
        "rear_left_wheel_joint",
        "rear_right_wheel_joint",
    )
)


def _uint8(value: object) -> int:
    """Handle ROS uint8 fields represented as either int or one-byte bytes."""
    if isinstance(value, bytes):
        return value[0] if value else 0
    return int(value)


def _frame(frame: str) -> str:
    return frame.strip().lstrip("/")


def graph_has_path(edges: Iterable[Tuple[str, str]], start: str, goal: str) -> bool:
    """Return whether two frames belong to the same undirected TF tree."""
    start, goal = _frame(start), _frame(goal)
    if not start or not goal:
        return False
    if start == goal:
        return True
    adjacency: Dict[str, set[str]] = {}
    for parent, child in edges:
        parent, child = _frame(parent), _frame(child)
        if not parent or not child:
            continue
        adjacency.setdefault(parent, set()).add(child)
        adjacency.setdefault(child, set()).add(parent)
    pending = [start]
    visited = {start}
    while pending:
        current = pending.pop()
        for neighbor in adjacency.get(current, ()):
            if neighbor == goal:
                return True
            if neighbor not in visited:
                visited.add(neighbor)
                pending.append(neighbor)
    return False


def tf_buffer_edges(buffer: Buffer, check_lidar: bool = True) -> frozenset[Tuple[str, str]]:
    """Return the required connectivity resolved by tf2's dynamic/static buffer."""
    required_pairs = [
        ("odom", "base_footprint"),
        ("odom", "base_link"),
        ("base_link", "imu_link"),
    ]
    if check_lidar:
        required_pairs.append(("base_link", "laser_scan_frame"))

    latest = Time()
    return frozenset(
        (parent, child)
        for parent, child in required_pairs
        if buffer.can_transform(parent, child, latest)
    )


def topic_result(
    topic: str,
    observation: TopicObservation,
    minimum_rate_hz: Optional[float],
) -> CheckResult:
    """Evaluate one standard topic without changing ROS graph state."""
    if topic == "/cmd_vel":
        if observation.subscribers < 1:
            return CheckResult(topic, CheckLevel.FAIL, "no command subscriber")
        return CheckResult(
            topic,
            CheckLevel.PASS,
            f"{observation.subscribers} command subscriber(s); no motion was published",
        )

    if observation.publishers < 1:
        return CheckResult(topic, CheckLevel.FAIL, "no publisher")
    if observation.samples < 1:
        return CheckResult(topic, CheckLevel.FAIL, "publisher exists but no message was received")
    rate = observation.rate_hz
    if rate is None:
        return CheckResult(topic, CheckLevel.WARN, "only one message received; rate not measured")
    if minimum_rate_hz is not None and rate < minimum_rate_hz:
        return CheckResult(
            topic,
            CheckLevel.WARN,
            f"{rate:.1f} Hz (classroom minimum {minimum_rate_hz:.1f} Hz)",
        )
    return CheckResult(topic, CheckLevel.PASS, f"{rate:.1f} Hz")


def controller_result(snapshot: RobotSnapshot) -> CheckResult:
    if not snapshot.controller_service_responded:
        return CheckResult("Controllers", CheckLevel.FAIL, "controller manager did not respond")
    inactive = [
        f"{name}={snapshot.controllers.get(name, 'missing')}"
        for name in REQUIRED_CONTROLLERS
        if snapshot.controllers.get(name) != "active"
    ]
    if inactive:
        return CheckResult("Controllers", CheckLevel.FAIL, ", ".join(inactive))
    return CheckResult("Controllers", CheckLevel.PASS, "required controllers are active")


def tf_result(edges: Iterable[Tuple[str, str]], check_lidar: bool = True) -> CheckResult:
    edges = tuple(edges)
    base_connected = graph_has_path(edges, "odom", "base_footprint") or graph_has_path(
        edges, "odom", "base_link"
    )
    missing = []
    if not base_connected:
        missing.append("odom -> base")
    if not graph_has_path(edges, "base_link", "imu_link"):
        missing.append("base_link -> imu_link")
    if check_lidar and not graph_has_path(edges, "base_link", "laser_scan_frame"):
        missing.append("base_link -> laser_scan_frame")
    if missing:
        return CheckResult("TF", CheckLevel.FAIL, "missing: " + ", ".join(missing))
    detail = (
        "base, IMU, and LiDAR frames are connected"
        if check_lidar
        else "base and IMU frames are connected; LiDAR check skipped"
    )
    return CheckResult("TF", CheckLevel.PASS, detail)


def snapshot_tf_result(snapshot: RobotSnapshot, check_lidar: bool = True) -> CheckResult:
    """Use the long-running monitor as independent TF evidence when replay is late."""
    direct_result = tf_result(snapshot.tf_edges, check_lidar=check_lidar)
    if direct_result.level != CheckLevel.FAIL:
        return direct_result

    monitor_tf = next(
        (entry for entry in snapshot.diagnostics if entry.name == "Robot/Control/TF"),
        None,
    )
    if monitor_tf is None or _uint8(monitor_tf.level) != 0:
        return direct_result

    detail = (
        "base, IMU, and LiDAR frames are connected"
        if check_lidar
        else "base and IMU frames are connected; LiDAR check skipped"
    )
    return CheckResult(
        "TF",
        CheckLevel.PASS,
        detail + " (confirmed by Robot/Control/TF diagnostic)",
    )


def diagnostics_result(
    snapshot: RobotSnapshot, mode: str, check_lidar: bool = True
) -> CheckResult:
    if not snapshot.diagnostics_received:
        return CheckResult("Diagnostics", CheckLevel.FAIL, "no /diagnostics message received")
    entries = [entry for entry in snapshot.diagnostics if entry.name.startswith("Robot/")]
    if not check_lidar:
        entries = [entry for entry in entries if entry.name != "Robot/Sensors/LiDAR"]
    if mode == "simulation":
        entries = [
            entry
            for entry in entries
            if not entry.name.startswith("Robot/Motors/") and entry.name != "Robot/Control/Titan"
        ]
    if not entries:
        return CheckResult("Diagnostics", CheckLevel.FAIL, "robot monitor statuses are missing")
    failures = [entry for entry in entries if _uint8(entry.level) >= 2]
    warnings = [entry for entry in entries if _uint8(entry.level) == 1]
    if failures:
        detail = "; ".join(f"{entry.name}: {entry.message}" for entry in failures[:3])
        if len(failures) > 3:
            detail += f"; +{len(failures) - 3} more"
        return CheckResult("Diagnostics", CheckLevel.FAIL, detail)
    if warnings:
        detail = "; ".join(f"{entry.name}: {entry.message}" for entry in warnings[:3])
        if len(warnings) > 3:
            detail += f"; +{len(warnings) - 3} more"
        return CheckResult("Diagnostics", CheckLevel.WARN, detail)
    return CheckResult("Diagnostics", CheckLevel.PASS, f"{len(entries)} robot status item(s) healthy")


def motor_results(motor: MotorControllerObservation) -> list[CheckResult]:
    """Evaluate class_4wd motor safety state from one telemetry message."""
    if not motor.received:
        return [CheckResult("Motor telemetry", CheckLevel.FAIL, "no /robot_status/motors message")]

    results = []
    names = {item.joint_name for item in motor.motors}
    missing = sorted(EXPECTED_WHEELS - names)
    if missing:
        results.append(CheckResult("Motor telemetry", CheckLevel.FAIL, "missing: " + ", ".join(missing)))
    else:
        results.append(CheckResult("Motor telemetry", CheckLevel.PASS, "all four wheels reported"))

    stale = [
        item.joint_name
        for item in motor.motors
        if not item.encoder_fresh
        or not math.isfinite(item.feedback_age_sec)
        or item.feedback_age_sec > 0.25
    ]
    if stale:
        results.append(CheckResult("Encoders", CheckLevel.FAIL, "stale: " + ", ".join(stale)))
    else:
        results.append(CheckResult("Encoders", CheckLevel.PASS, "all encoder feedback is fresh"))

    failed_health = [item for item in motor.motors if _uint8(item.health_level) >= 2]
    warned_health = [item for item in motor.motors if _uint8(item.health_level) == 1]
    if failed_health:
        results.append(
            CheckResult(
                "Motor health",
                CheckLevel.FAIL,
                "; ".join(f"{item.joint_name}: {item.health_message}" for item in failed_health),
            )
        )
    elif warned_health:
        results.append(
            CheckResult(
                "Motor health",
                CheckLevel.WARN,
                "; ".join(f"{item.joint_name}: {item.health_message}" for item in warned_health),
            )
        )
    else:
        results.append(CheckResult("Motor health", CheckLevel.PASS, "all wheel health levels are OK"))

    if motor.pid_supported and motor.pid_type == 2:
        firmware = ".".join(str(part) for part in motor.firmware)
        results.append(CheckResult("Titan PID", CheckLevel.PASS, f"MCV2 type 2 supported; firmware {firmware}"))
    else:
        results.append(
            CheckResult(
                "Titan PID",
                CheckLevel.FAIL,
                f"MCV2 type 2 unavailable (supported={motor.pid_supported}, type={motor.pid_type})",
            )
        )

    if motor.fault_latched:
        results.append(CheckResult("Fault latch", CheckLevel.FAIL, "Titan safety fault is latched"))
    else:
        results.append(CheckResult("Fault latch", CheckLevel.PASS, "not latched"))

    if not motor.temperature_safety_enabled:
        results.append(
            CheckResult(
                "Titan temperature",
                CheckLevel.WARN,
                "telemetry is untrusted and excluded from the motion safety gate",
            )
        )
    elif not math.isfinite(motor.temperature_c):
        results.append(CheckResult("Titan temperature", CheckLevel.FAIL, "temperature is unavailable"))
    elif not math.isfinite(motor.temperature_age_sec) or motor.temperature_age_sec > 3.0:
        results.append(CheckResult("Titan temperature", CheckLevel.FAIL, "temperature feedback is stale"))
    elif motor.temperature_c >= 80.0:
        results.append(
            CheckResult("Titan temperature", CheckLevel.FAIL, f"{motor.temperature_c:.1f} C (limit 80 C)")
        )
    elif motor.temperature_c >= 70.0 or motor.temperature_age_sec > 1.5:
        results.append(
            CheckResult(
                "Titan temperature",
                CheckLevel.WARN,
                f"{motor.temperature_c:.1f} C, age {motor.temperature_age_sec:.2f} s",
            )
        )
    else:
        results.append(CheckResult("Titan temperature", CheckLevel.PASS, f"{motor.temperature_c:.1f} C"))
    return results


def resolve_mode(requested: str, snapshot: RobotSnapshot) -> str:
    """Resolve auto mode using positive Titan hardware evidence only."""
    if requested != "auto":
        return requested
    motor = snapshot.motor
    titan_status = next(
        (entry for entry in snapshot.diagnostics if entry.name == "Robot/Control/Titan"),
        None,
    )
    titan_diagnostic_present = titan_status is not None and "missing" not in titan_status.message.lower()
    hardware_evidence = motor.received and (
        motor.firmware != (0, 0, 0)
        or motor.pid_type != 0
        or motor.pid_supported
        or math.isfinite(motor.temperature_c)
    )
    return "hardware" if hardware_evidence or titan_diagnostic_present else "simulation"


def evaluate_snapshot(
    snapshot: RobotSnapshot, requested_mode: str, check_lidar: bool = True
) -> tuple[str, list[CheckResult]]:
    """Create a complete report from collected state without any ROS calls."""
    mode = resolve_mode(requested_mode, snapshot)
    results = [controller_result(snapshot)]
    topic_requirements = (
        TOPIC_REQUIREMENTS
        if check_lidar
        else tuple(item for item in TOPIC_REQUIREMENTS if item[0] != "/scan")
    )
    results.extend(
        topic_result(topic, snapshot.topics.get(topic, TopicObservation()), minimum_rate)
        for topic, minimum_rate in topic_requirements
    )
    results.append(snapshot_tf_result(snapshot, check_lidar=check_lidar))
    results.append(diagnostics_result(snapshot, mode, check_lidar=check_lidar))
    if mode == "hardware":
        results.extend(motor_results(snapshot.motor))
    return mode, results


def report_exit_code(results: Iterable[CheckResult], strict: bool = False) -> int:
    levels = {result.level for result in results}
    if CheckLevel.FAIL in levels or (strict and CheckLevel.WARN in levels):
        return 1
    return 0


def format_report(mode: str, timeout: float, results: Sequence[CheckResult]) -> str:
    """Format a stable, terminal-friendly table with no ANSI dependency."""
    status_width = len("STATUS")
    check_width = max((len(result.name) for result in results), default=len("CHECK"))
    rows = [f"Robot check: {mode} mode ({timeout:.1f} s observation)", ""]
    rows.append(f"{'STATUS':<{status_width}}  {'CHECK':<{check_width}}  DETAILS")
    rows.append(f"{'-' * status_width}  {'-' * check_width}  {'-' * 40}")
    for result in results:
        rows.append(f"{result.level.name:<{status_width}}  {result.name:<{check_width}}  {result.detail}")
    counts = {level: sum(result.level == level for result in results) for level in CheckLevel}
    rows.extend(
        (
            "",
            f"Summary: {counts[CheckLevel.PASS]} PASS, "
            f"{counts[CheckLevel.WARN]} WARN, {counts[CheckLevel.FAIL]} FAIL",
        )
    )
    return "\n".join(rows)


class RobotCheckNode(Node):
    """Temporary observer node; intentionally creates no ROS publishers."""

    def __init__(self, check_lidar: bool = True) -> None:
        super().__init__("studica_robot_check")
        self._check_lidar = check_lidar
        topic_requirements = (
            TOPIC_REQUIREMENTS
            if check_lidar
            else tuple(item for item in TOPIC_REQUIREMENTS if item[0] != "/scan")
        )
        self._topic_samples: Dict[str, _MutableTopicObservation] = {
            topic: _MutableTopicObservation() for topic, _minimum_rate in topic_requirements
        }
        self._diagnostics: Dict[str, DiagnosticEntry] = {}
        self._diagnostics_received = False
        self._motor = MotorControllerObservation()
        self._controller_future = None
        self._controller_service_responded = False
        self._controllers: Dict[str, str] = {}

        self.create_subscription(Odometry, "/odom", lambda message: self._sample("/odom"), qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu", lambda message: self._sample("/imu"), qos_profile_sensor_data)
        if self._check_lidar:
            self.create_subscription(
                LaserScan,
                "/scan",
                lambda message: self._sample("/scan"),
                qos_profile_sensor_data,
            )
        self.create_subscription(
            JointState,
            "/joint_states",
            lambda message: self._sample("/joint_states"),
            qos_profile_sensor_data,
        )
        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 10)
        self.create_subscription(MotorTelemetryArray, "/robot_status/motors", self._on_motors, 10)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._controller_client = self.create_client(ListControllers, "/controller_manager/list_controllers")

    def _sample(self, topic: str) -> None:
        now = time.monotonic()
        observation = self._topic_samples[topic]
        observation.samples += 1
        if observation.first_sample is None:
            observation.first_sample = now
        observation.last_sample = now

    def _on_diagnostics(self, message: DiagnosticArray) -> None:
        self._diagnostics_received = True
        for status in message.status:
            self._diagnostics[status.name] = DiagnosticEntry(
                status.name,
                _uint8(status.level),
                status.message,
            )

    def _on_motors(self, message: MotorTelemetryArray) -> None:
        motors = tuple(
            MotorObservation(
                motor.joint_name,
                motor.feedback_age_sec,
                motor.encoder_fresh,
                _uint8(motor.health_level),
                motor.health_message,
            )
            for motor in message.motors
        )
        self._motor = MotorControllerObservation(
            received=True,
            motors=motors,
            temperature_c=message.controller_temperature_c,
            temperature_age_sec=message.temperature_age_sec,
            temperature_safety_enabled=message.temperature_safety_enabled,
            pid_supported=message.pid_supported,
            pid_type=_uint8(message.pid_type),
            fault_latched=message.fault_latched,
            firmware=(
                _uint8(message.firmware_major),
                _uint8(message.firmware_minor),
                _uint8(message.firmware_patch),
            ),
        )

    def request_controllers_if_ready(self) -> None:
        if self._controller_future is not None or not self._controller_client.service_is_ready():
            return
        self._controller_future = self._controller_client.call_async(ListControllers.Request())

    def collect_controller_response(self) -> None:
        future = self._controller_future
        if future is None or not future.done() or self._controller_service_responded:
            return
        try:
            response = future.result()
        except Exception:  # Runtime service failures are reported in the final table.
            return
        self._controllers = {controller.name: controller.state for controller in response.controller}
        self._controller_service_responded = True

    def snapshot(self) -> RobotSnapshot:
        topics = {}
        for topic, observation in self._topic_samples.items():
            topics[topic] = TopicObservation(
                publishers=self.count_publishers(topic),
                subscribers=self.count_subscribers(topic),
                samples=observation.samples,
                first_sample=observation.first_sample,
                last_sample=observation.last_sample,
            )
        return RobotSnapshot(
            topics=topics,
            controller_service_responded=self._controller_service_responded,
            controllers=dict(self._controllers),
            tf_edges=tf_buffer_edges(self._tf_buffer, check_lidar=self._check_lidar),
            diagnostics_received=self._diagnostics_received,
            diagnostics=tuple(self._diagnostics.values()),
            motor=self._motor,
        )


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Read-only readiness check for a Studica class_4wd robot or simulation."
    )
    parser.add_argument(
        "--mode",
        choices=("auto", "simulation", "hardware"),
        default="auto",
        help="environment to validate (default: auto)",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=3.0,
        help="seconds to observe topic rates (default: 3.0)",
    )
    parser.add_argument(
        "--strict",
        action="store_true",
        help="return failure when any check reports WARN",
    )
    parser.add_argument(
        "--skip-lidar",
        action="store_true",
        help="skip /scan, LiDAR TF, and LiDAR diagnostic requirements",
    )
    return parser


def main(args: Optional[list[str]] = None) -> int:
    raw_args = list(sys.argv if args is None else ["robot_check", *args])
    parsed = _parser().parse_args(remove_ros_args(args=raw_args)[1:])
    if not math.isfinite(parsed.timeout) or parsed.timeout < 0.5:
        _parser().error("--timeout must be a finite value of at least 0.5 seconds")

    node = None
    try:
        rclpy.init(args=raw_args)
        node = RobotCheckNode(check_lidar=not parsed.skip_lidar)
        deadline = time.monotonic() + parsed.timeout
        while rclpy.ok() and time.monotonic() < deadline:
            node.request_controllers_if_ready()
            rclpy.spin_once(node, timeout_sec=min(0.1, max(0.0, deadline - time.monotonic())))
            node.collect_controller_response()
        snapshot = node.snapshot()
        mode, results = evaluate_snapshot(
            snapshot,
            parsed.mode,
            check_lidar=not parsed.skip_lidar,
        )
        print(format_report(mode, parsed.timeout, results))
        return report_exit_code(results, parsed.strict)
    except KeyboardInterrupt:
        print("robot_check cancelled", file=sys.stderr)
        return 2
    except Exception as exc:
        print(f"robot_check setup error: {exc}", file=sys.stderr)
        return 2
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
