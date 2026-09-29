"""Guarded, recorded four-wheel direction and velocity validation."""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import math
from pathlib import Path
import signal
import subprocess
import time
from typing import Optional

from builtin_interfaces.msg import Duration as DurationMessage
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ConfigureController, ListControllers, LoadController, SwitchController
from diagnostic_msgs.msg import DiagnosticArray
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import yaml

from studica_robot_monitor.health import diagnostic_blocks_motor_validation
from studica_robot_monitor.msg import MotorTelemetryArray


JOINTS = [
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
]
TELEMETRY_TIMEOUT_SEC = 0.5
HARDWARE_SAFETY_TIMEOUT_SEC = 0.5
POSITION_VELOCITY_ABS_TOLERANCE_RAD = 0.25
POSITION_VELOCITY_REL_TOLERANCE = 0.20
HARDWARE_SAFETY_FIELDS = {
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


def hardware_safety_allows_motion(values: dict[str, float]) -> bool:
    """Return true only for a complete, internally consistent ENABLED gate."""
    if set(values) != HARDWARE_SAFETY_FIELDS:
        return False
    if not all(math.isfinite(value) for value in values.values()):
        return False
    boolean_fields = HARDWARE_SAFETY_FIELDS - {"gate_state", "fault_reason"}
    if any(values[name] not in (0.0, 1.0) for name in boolean_fields):
        return False
    return (
        values["input_valid"] == 1.0
        and values["estop_ok"] == 1.0
        and values["stop_ok"] == 1.0
        and values["start_led_on"] == 1.0
        and values["stop_led_on"] == 0.0
        and values["drive_healthy"] == 1.0
        and values["motion_enabled"] == 1.0
        and values["gate_state"] == 2.0
        and values["fault_reason"] == 0.0
    )


def _write_report(path: Path, report: dict) -> None:
    """Atomically persist the latest report so a later interruption cannot erase trials."""
    temporary_path = path.with_name(f".{path.name}.tmp")
    with temporary_path.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(report, stream, sort_keys=False)
    temporary_path.replace(path)


@dataclass
class TrialResult:
    joint: str
    target_rad_s: float
    samples: int
    all_encoders_fresh: bool
    direction_correct: bool
    max_uncommanded_rad_s: float
    settled_mean_error_rad_s: float
    peak_velocity_rad_s: float
    overshoot_percent: float
    position_delta_rad: float
    integrated_velocity_rad: float
    position_velocity_error_rad: float
    position_velocity_tolerance_rad: float
    position_velocity_consistent: bool
    stopped_within_one_sec: bool
    passed: bool
    failures: list[str]


@dataclass(frozen=True)
class PositionVelocityConsistency:
    """Comparison of encoder position change with integrated RPM velocity."""

    position_delta_rad: float
    integrated_velocity_rad: float
    error_rad: float
    tolerance_rad: float
    consistent: bool


def evaluate_position_velocity_consistency(
    samples: list[dict], joint: str
) -> PositionVelocityConsistency:
    """Reject feedback streams that cannot describe the same wheel motion."""
    points: list[tuple[float, float, float]] = []
    for sample in samples:
        motor = sample.get("motors", {}).get(joint, {})
        captured_at = sample.get("captured_at", math.nan)
        velocity = motor.get("actual", math.nan)
        position = motor.get("position", math.nan)
        if all(math.isfinite(value) for value in (captured_at, velocity, position)):
            points.append((captured_at, velocity, position))

    if len(points) < 2:
        return PositionVelocityConsistency(
            position_delta_rad=math.nan,
            integrated_velocity_rad=math.nan,
            error_rad=math.inf,
            tolerance_rad=POSITION_VELOCITY_ABS_TOLERANCE_RAD,
            consistent=False,
        )

    integrated_velocity = 0.0
    valid_intervals = 0
    for previous, current in zip(points, points[1:]):
        duration = current[0] - previous[0]
        if duration <= 0.0:
            continue
        integrated_velocity += 0.5 * (previous[1] + current[1]) * duration
        valid_intervals += 1

    position_delta = points[-1][2] - points[0][2]
    error = abs(position_delta - integrated_velocity)
    tolerance = max(
        POSITION_VELOCITY_ABS_TOLERANCE_RAD,
        POSITION_VELOCITY_REL_TOLERANCE
        * max(abs(position_delta), abs(integrated_velocity)),
    )
    return PositionVelocityConsistency(
        position_delta_rad=position_delta,
        integrated_velocity_rad=integrated_velocity,
        error_rad=error,
        tolerance_rad=tolerance,
        consistent=valid_intervals > 0 and error <= tolerance,
    )


class MotorValidator(Node):
    """Own the controller switch and keep the zero command path local."""

    def __init__(self, arguments: argparse.Namespace) -> None:
        super().__init__("studica_motor_validator")
        self.arguments = arguments
        self.cancelled = False
        self.latest_telemetry: Optional[MotorTelemetryArray] = None
        self.telemetry_received_at = 0.0
        self.latest_hardware_safety: dict[str, float] = {}
        self.hardware_safety_received_at = 0.0
        self.diagnostic_errors: set[str] = set()
        self.blocking_diagnostic_errors: set[str] = set()
        self.command_publisher = self.create_publisher(
            Float64MultiArray,
            f"/{arguments.test_controller}/commands",
            10,
        )
        self.create_subscription(MotorTelemetryArray, "/robot_status/motors", self._on_telemetry, 10)
        self.create_subscription(
            DynamicJointState,
            "/dynamic_joint_states",
            self._on_dynamic_joint_states,
            10,
        )
        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 10)
        manager = arguments.controller_manager.rstrip("/")
        self.list_client = self.create_client(ListControllers, f"{manager}/list_controllers")
        self.load_client = self.create_client(LoadController, f"{manager}/load_controller")
        self.configure_client = self.create_client(
            ConfigureController,
            f"{manager}/configure_controller",
        )
        self.switch_client = self.create_client(SwitchController, f"{manager}/switch_controller")

    def _on_telemetry(self, message: MotorTelemetryArray) -> None:
        self.latest_telemetry = message
        self.telemetry_received_at = time.monotonic()

    def _on_dynamic_joint_states(self, message: DynamicJointState) -> None:
        self.hardware_safety_received_at = time.monotonic()
        try:
            index = message.joint_names.index("hardware_safety")
            interface_values = message.interface_values[index]
        except (ValueError, IndexError):
            self.latest_hardware_safety = {}
            return
        if len(interface_values.interface_names) != len(interface_values.values):
            self.latest_hardware_safety = {}
            return
        self.latest_hardware_safety = dict(
            zip(interface_values.interface_names, interface_values.values)
        )

    def _on_diagnostics(self, message: DiagnosticArray) -> None:
        for status in message.status:
            level = status.level[0] if isinstance(status.level, (bytes, bytearray)) else int(status.level)
            if level >= 2:
                entry = f"{status.name}: {status.message}"
                self.diagnostic_errors.add(entry)
                if diagnostic_blocks_motor_validation(
                    status.name,
                    status.message,
                    self.arguments.base_controller,
                ):
                    self.blocking_diagnostic_errors.add(entry)

    def wait_for_services(self, timeout: float = 10.0) -> None:
        deadline = time.monotonic() + timeout
        for name, client in (
            ("list_controllers", self.list_client),
            ("load_controller", self.load_client),
            ("configure_controller", self.configure_client),
            ("switch_controller", self.switch_client),
        ):
            remaining = deadline - time.monotonic()
            if remaining <= 0.0 or not client.wait_for_service(timeout_sec=remaining):
                raise RuntimeError(f"controller manager service unavailable: {name}")

    def call(self, client: object, request: object, timeout: float = 10.0) -> object:
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError("controller manager service timed out")
        exception = future.exception()
        if exception is not None:
            raise RuntimeError(str(exception))
        return future.result()

    def controller_states(self) -> dict[str, str]:
        response = self.call(self.list_client, ListControllers.Request())
        return {controller.name: controller.state for controller in response.controller}

    def ensure_test_controller_inactive(self) -> None:
        states = self.controller_states()
        state = states.get(self.arguments.test_controller)
        if state is None:
            request = LoadController.Request()
            request.name = self.arguments.test_controller
            if not self.call(self.load_client, request).ok:
                raise RuntimeError("failed to load motor test controller")
            state = self.controller_states().get(self.arguments.test_controller)
        if state == "unconfigured":
            request = ConfigureController.Request()
            request.name = self.arguments.test_controller
            if not self.call(self.configure_client, request).ok:
                raise RuntimeError("failed to configure motor test controller")
            state = self.controller_states().get(self.arguments.test_controller)
        if state != "inactive":
            raise RuntimeError(f"motor test controller must be inactive, current state is {state!r}")
        if states.get(self.arguments.base_controller) != "active":
            refreshed = self.controller_states()
            if refreshed.get(self.arguments.base_controller) != "active":
                raise RuntimeError("base controller must be active before validation")

    def switch(self, activate: list[str], deactivate: list[str]) -> None:
        request = SwitchController.Request()
        request.activate_controllers = activate
        request.deactivate_controllers = deactivate
        request.strictness = SwitchController.Request.STRICT
        request.activate_asap = True
        request.timeout = DurationMessage(sec=5, nanosec=0)
        if not self.call(self.switch_client, request).ok:
            raise RuntimeError(
                f"atomic controller switch failed (activate={activate}, deactivate={deactivate})"
            )

    def publish_command(self, commands: list[float]) -> None:
        message = Float64MultiArray()
        message.data = [float(value) for value in commands]
        self.command_publisher.publish(message)

    def motion_is_authorized(self) -> bool:
        return (
            time.monotonic() - self.hardware_safety_received_at
            <= HARDWARE_SAFETY_TIMEOUT_SEC
            and hardware_safety_allows_motion(self.latest_hardware_safety)
        )

    def wait_for_motion_authorization(self, timeout: float = 5.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.motion_is_authorized():
                return
        raise RuntimeError(
            "hardware motion gate is not ENABLED; hold the reviewed local enable control"
        )

    def command_for(self, duration: float, commands: list[float], samples: list[dict]) -> None:
        start = time.monotonic()
        while time.monotonic() - start < duration:
            if self.cancelled:
                raise KeyboardInterrupt("validation cancelled")
            rclpy.spin_once(self, timeout_sec=0.02)
            if any(abs(command) > 0.0 for command in commands) and not self.motion_is_authorized():
                raise RuntimeError("hardware motion authorization was lost during validation")
            if self.blocking_diagnostic_errors:
                details = "; ".join(sorted(self.blocking_diagnostic_errors))
                raise RuntimeError(f"blocking diagnostic during validation: {details}")
            self.publish_command(commands)
            if (
                self.latest_telemetry is None
                or time.monotonic() - self.telemetry_received_at > TELEMETRY_TIMEOUT_SEC
            ):
                raise RuntimeError("motor telemetry stopped during validation")
            if self.latest_telemetry is not None:
                captured_at = time.monotonic()
                samples.append(
                    {
                        "elapsed": time.monotonic() - start,
                        "captured_at": captured_at,
                        "motors": {
                            motor.joint_name: {
                                "target": motor.target_velocity_rad_s,
                                "actual": motor.measured_velocity_rad_s,
                                "position": motor.position_rad,
                                "fresh": motor.encoder_fresh,
                            }
                            for motor in self.latest_telemetry.motors
                        },
                    }
                )

    def zero_for(self, duration: float = 1.0, samples: Optional[list[dict]] = None) -> None:
        self.command_for(duration, [0.0] * len(JOINTS), samples if samples is not None else [])

    def wait_for_fresh_telemetry(self, timeout: float = 5.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            message = self.latest_telemetry
            if (
                message is not None
                and len(message.motors) == len(JOINTS)
                and all(motor.encoder_fresh for motor in message.motors)
                and not message.fault_latched
            ):
                return
        raise RuntimeError("fresh, fault-free four-wheel telemetry was not received")

    def run_trial(self, joint_index: int, target: float) -> TrialResult:
        ramp_samples: list[dict] = []
        hold_samples: list[dict] = []
        stop_samples: list[dict] = []
        steps = max(2, int(self.arguments.ramp_seconds * 20.0))
        for step in range(1, steps + 1):
            commands = [0.0] * len(JOINTS)
            commands[joint_index] = target * step / steps
            self.command_for(self.arguments.ramp_seconds / steps, commands, ramp_samples)
        commands = [0.0] * len(JOINTS)
        commands[joint_index] = target
        self.command_for(self.arguments.hold_seconds, commands, hold_samples)
        self.zero_for(self.arguments.stop_seconds, stop_samples)

        failures: list[str] = []
        joint = JOINTS[joint_index]
        all_samples = ramp_samples + hold_samples + stop_samples
        all_encoders_fresh = all(
            motor.get("fresh", False)
            for sample in all_samples
            for motor in sample["motors"].values()
        )
        if not all_encoders_fresh:
            failures.append("one or more encoder samples were stale")

        settled = hold_samples[len(hold_samples) // 2:]
        actuals = [sample["motors"].get(joint, {}).get("actual", math.nan) for sample in settled]
        actuals = [value for value in actuals if math.isfinite(value)]
        direction_correct = bool(actuals) and all(value * target > 0.0 for value in actuals)
        if not direction_correct:
            failures.append("encoder direction did not match the command")
        settled_mean_error = (
            sum(abs(target - value) for value in actuals) / len(actuals) if actuals else math.inf
        )
        tolerance = max(0.3, abs(target) * 0.15)
        if settled_mean_error > tolerance:
            failures.append(f"settled mean error exceeded {tolerance:.3f} rad/s")

        commanded_actuals = [
            abs(sample["motors"].get(joint, {}).get("actual", math.nan))
            for sample in ramp_samples + hold_samples
        ]
        commanded_actuals = [value for value in commanded_actuals if math.isfinite(value)]
        peak_velocity = max(commanded_actuals, default=math.inf)
        overshoot_percent = 100.0 * max(0.0, peak_velocity - abs(target)) / abs(target)
        if overshoot_percent >= 25.0:
            failures.append("overshoot reached or exceeded 25 percent")

        max_uncommanded = 0.0
        for sample in ramp_samples + hold_samples:
            for other_joint, motor in sample["motors"].items():
                if other_joint != joint and math.isfinite(motor.get("actual", math.nan)):
                    max_uncommanded = max(max_uncommanded, abs(motor["actual"]))
        if max_uncommanded >= 0.25:
            failures.append("an uncommanded wheel reached 0.25 rad/s")

        consistency = evaluate_position_velocity_consistency(all_samples, joint)
        if not consistency.consistent:
            failures.append(
                "encoder position and RPM integral differed by "
                f"{consistency.error_rad:.3f} rad "
                f"(limit {consistency.tolerance_rad:.3f} rad)"
            )

        stopped = False
        for sample in stop_samples:
            actual = sample["motors"].get(joint, {}).get("actual", math.inf)
            if sample["elapsed"] <= 1.0 and math.isfinite(actual) and abs(actual) < 0.2:
                stopped = True
                break
        if not stopped:
            failures.append("wheel did not stop below 0.2 rad/s within one second")

        return TrialResult(
            joint=joint,
            target_rad_s=target,
            samples=len(all_samples),
            all_encoders_fresh=all_encoders_fresh,
            direction_correct=direction_correct,
            max_uncommanded_rad_s=max_uncommanded,
            settled_mean_error_rad_s=settled_mean_error,
            peak_velocity_rad_s=peak_velocity,
            overshoot_percent=overshoot_percent,
            position_delta_rad=consistency.position_delta_rad,
            integrated_velocity_rad=consistency.integrated_velocity_rad,
            position_velocity_error_rad=consistency.error_rad,
            position_velocity_tolerance_rad=consistency.tolerance_rad,
            position_velocity_consistent=consistency.consistent,
            stopped_within_one_sec=stopped,
            passed=not failures,
            failures=failures,
        )

    def safe_restore(self) -> None:
        try:
            for _ in range(10):
                self.publish_command([0.0] * len(JOINTS))
                rclpy.spin_once(self, timeout_sec=0.02)
        except Exception as exc:
            self.get_logger().error(f"failed while sending final zero commands: {exc}")
        try:
            states = self.controller_states()
            activate = (
                [self.arguments.base_controller]
                if states.get(self.arguments.base_controller) != "active"
                else []
            )
            deactivate = (
                [self.arguments.test_controller]
                if states.get(self.arguments.test_controller) == "active"
                else []
            )
            if activate or deactivate:
                self.switch(activate, deactivate)
        except Exception as exc:
            self.get_logger().error(f"failed to restore base controller: {exc}")


def _arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Guarded four-wheel Titan velocity validation")
    parser.add_argument("--robot-lifted", action="store_true", help="confirm every wheel is clear of the floor")
    parser.add_argument(
        "--emergency-stop-ready",
        action="store_true",
        help="confirm a reachable physical emergency stop is ready",
    )
    parser.add_argument(
        "--battery-ready",
        action="store_true",
        help="confirm the battery is charged and suitable for the loaded wheel test",
    )
    parser.add_argument("--controller-manager", default="/controller_manager")
    parser.add_argument("--base-controller", default="robot_base_controller")
    parser.add_argument("--test-controller", default="motor_test_controller")
    parser.add_argument("--target-rad-s", type=float, default=2.0)
    parser.add_argument("--ramp-seconds", type=float, default=1.0)
    parser.add_argument("--hold-seconds", type=float, default=2.0)
    parser.add_argument("--stop-seconds", type=float, default=1.0)
    parser.add_argument("--results-directory", default="~/robot_test_results")
    parser.add_argument("--include-camera", action="store_true")
    return parser.parse_args()


def _start_recording(output: Path, include_camera: bool) -> subprocess.Popen:
    topics = [
        "/robot_status/motors",
        "/diagnostics",
        "/diagnostics_agg",
        "/diagnostics_toplevel_state",
        "/dynamic_joint_states",
        "/joint_states",
        "/imu",
        "/scan",
        "/odom",
        "/tf",
        "/tf_static",
        "/rosout",
    ]
    if include_camera:
        topics.extend(
            [
                "/camera/color/image_raw/compressed",
                "/camera/depth/image_raw/compressedDepth",
            ]
        )
    process = subprocess.Popen(
        ["ros2", "bag", "record", "--storage", "mcap", "--output", str(output), *topics],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        text=True,
    )
    time.sleep(0.5)
    if process.poll() is not None:
        error = process.stderr.read().strip() if process.stderr is not None else "unknown rosbag error"
        raise RuntimeError(f"MCAP recording failed to start: {error}")
    return process


def _stop_recording(process: Optional[subprocess.Popen]) -> None:
    if process is None or process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=10.0)
    except subprocess.TimeoutExpired:
        process.terminate()
        try:
            process.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=3.0)


def main() -> None:
    arguments = _arguments()
    if (
        not arguments.robot_lifted
        or not arguments.emergency_stop_ready
        or not arguments.battery_ready
    ):
        raise SystemExit(
            "Refusing motion: pass --robot-lifted, --emergency-stop-ready, and "
            "--battery-ready after physically verifying all three conditions."
        )
    if arguments.target_rad_s <= 0.0 or not math.isfinite(arguments.target_rad_s):
        raise SystemExit("--target-rad-s must be finite and positive")
    if min(arguments.ramp_seconds, arguments.hold_seconds, arguments.stop_seconds) <= 0.0:
        raise SystemExit("ramp, hold, and stop durations must be positive")

    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run_directory = Path(arguments.results_directory).expanduser() / f"motor_validation_{timestamp}"
    run_directory.mkdir(parents=True, exist_ok=False)
    report_path = run_directory / "report.yaml"
    report = {
        "timestamp_utc": timestamp,
        "robot_lifted_confirmed": True,
        "emergency_stop_ready_confirmed": True,
        "battery_ready_confirmed": True,
        "parameters": {
            "target_rad_s": arguments.target_rad_s,
            "ramp_seconds": arguments.ramp_seconds,
            "hold_seconds": arguments.hold_seconds,
            "stop_seconds": arguments.stop_seconds,
            "camera_recorded": arguments.include_camera,
        },
        "trials": [],
        "passed": False,
        "error": "",
        "diagnostic_errors": [],
        "blocking_diagnostic_errors": [],
    }
    _write_report(report_path, report)

    rclpy.init()
    node = MotorValidator(arguments)
    recording: Optional[subprocess.Popen] = None

    def cancel(_signum: int, _frame: object) -> None:
        node.cancelled = True

    previous_sigint = signal.signal(signal.SIGINT, cancel)
    previous_sigterm = signal.signal(signal.SIGTERM, cancel)
    try:
        node.wait_for_services()
        node.ensure_test_controller_inactive()
        recording = _start_recording(run_directory / "telemetry", arguments.include_camera)
        node.wait_for_motion_authorization()
        node.switch([arguments.test_controller], [arguments.base_controller])
        node.wait_for_fresh_telemetry()
        node.zero_for()
        for joint_index in range(len(JOINTS)):
            for target in (arguments.target_rad_s, -arguments.target_rad_s):
                result = node.run_trial(joint_index, target)
                report["trials"].append(asdict(result))
                report["diagnostic_errors"] = sorted(node.diagnostic_errors)
                report["blocking_diagnostic_errors"] = sorted(
                    node.blocking_diagnostic_errors
                )
                _write_report(report_path, report)
                node.get_logger().info(
                    f"{result.joint} {target:+.1f} rad/s: {'PASS' if result.passed else 'FAIL'}"
                )
                if not result.passed:
                    details = "; ".join(result.failures)
                    raise RuntimeError(
                        f"stopping after failed trial {result.joint} "
                        f"{target:+.1f} rad/s: {details}"
                    )
        report["diagnostic_errors"] = sorted(node.diagnostic_errors)
        report["blocking_diagnostic_errors"] = sorted(node.blocking_diagnostic_errors)
        report["passed"] = (
            len(report["trials"]) == len(JOINTS) * 2
            and all(trial["passed"] for trial in report["trials"])
            and not node.blocking_diagnostic_errors
        )
    except BaseException as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
        node.get_logger().error(report["error"])
    finally:
        node.safe_restore()
        _stop_recording(recording)
        report["diagnostic_errors"] = sorted(node.diagnostic_errors)
        report["blocking_diagnostic_errors"] = sorted(node.blocking_diagnostic_errors)
        signal.signal(signal.SIGINT, previous_sigint)
        signal.signal(signal.SIGTERM, previous_sigterm)
        _write_report(report_path, report)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    print(f"Validation report: {report_path}")
    raise SystemExit(0 if report["passed"] else 1)
