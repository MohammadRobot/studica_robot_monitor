import math

from studica_robot_monitor.health import diagnostic_blocks_motor_validation
from studica_robot_monitor.motor_validation import hardware_safety_allows_motion


ENABLED_GATE = {
    "input_valid": 1.0,
    "estop_ok": 1.0,
    "enable_active": 1.0,
    "drive_healthy": 1.0,
    "motion_enabled": 1.0,
    "gate_state": 2.0,
    "fault_reason": 0.0,
}


def test_motor_and_titan_safety_diagnostics_are_blocking():
    assert diagnostic_blocks_motor_validation(
        "Robot/Motors/front_left_wheel_joint",
        "encoder feedback is stale",
    )
    assert diagnostic_blocks_motor_validation(
        "Robot/Control/Titan",
        "Titan controller overtemperature",
    )
    assert diagnostic_blocks_motor_validation(
        "Robot/Compute/Pi",
        "compute resource limit exceeded",
    )


def test_expected_test_mode_diagnostics_are_non_blocking():
    assert not diagnostic_blocks_motor_validation(
        "Robot/Control/Controllers",
        "inactive or missing: robot_base_controller",
    )
    assert not diagnostic_blocks_motor_validation(
        "Robot/Control/Odometry",
        "missing or stale",
    )
    assert not diagnostic_blocks_motor_validation(
        "Robot/Control/TF",
        "missing transforms: base_link:laser_scan_frame",
    )
    assert not diagnostic_blocks_motor_validation(
        "Robot/Sensors/LiDAR",
        "missing or stale",
    )


def test_unexpected_controller_diagnostics_are_blocking():
    assert diagnostic_blocks_motor_validation(
        "Robot/Control/Controllers",
        "controller manager unavailable",
    )
    assert diagnostic_blocks_motor_validation(
        "Robot/Control/Controllers",
        "inactive or missing: joint_state_broadcaster, robot_base_controller",
    )


def test_only_complete_enabled_hardware_gate_allows_validation_motion():
    assert hardware_safety_allows_motion(ENABLED_GATE)

    for field in ENABLED_GATE:
        malformed = dict(ENABLED_GATE)
        malformed[field] = math.nan
        assert not hardware_safety_allows_motion(malformed)

    missing = dict(ENABLED_GATE)
    missing.pop("motion_enabled")
    assert not hardware_safety_allows_motion(missing)

    extra = dict(ENABLED_GATE)
    extra["unexpected"] = 0.0
    assert not hardware_safety_allows_motion(extra)


def test_ready_or_inconsistent_hardware_gate_blocks_validation_motion():
    ready = dict(ENABLED_GATE, enable_active=0.0, motion_enabled=0.0, gate_state=1.0)
    assert not hardware_safety_allows_motion(ready)

    inconsistent = dict(ENABLED_GATE, estop_ok=0.0)
    assert not hardware_safety_allows_motion(inconsistent)
