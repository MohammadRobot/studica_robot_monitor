import math

from studica_robot_monitor.health import diagnostic_blocks_motor_validation
from studica_robot_monitor.motor_validation import (
    evaluate_position_velocity_consistency,
    hardware_safety_allows_motion,
)


ENABLED_GATE = {
    "input_valid": 1.0,
    "estop_ok": 1.0,
    "start_active": 0.0,
    "reset_active": 0.0,
    "stop_ok": 1.0,
    "start_led_on": 1.0,
    "stop_led_on": 0.0,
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
    ready = dict(ENABLED_GATE, start_active=0.0, motion_enabled=0.0, gate_state=1.0,
                 start_led_on=0.0, stop_led_on=1.0)
    assert not hardware_safety_allows_motion(ready)

    inconsistent = dict(ENABLED_GATE, estop_ok=0.0)
    assert not hardware_safety_allows_motion(inconsistent)


def _kinematic_sample(captured_at, position, velocity):
    return {
        "captured_at": captured_at,
        "motors": {
            "front_left_wheel_joint": {
                "position": position,
                "actual": velocity,
            }
        },
    }


def test_position_and_integrated_velocity_must_describe_the_same_motion():
    samples = [
        _kinematic_sample(10.0, 0.0, 1.0),
        _kinematic_sample(11.0, 1.0, 1.0),
        _kinematic_sample(12.0, 2.0, 1.0),
    ]

    result = evaluate_position_velocity_consistency(
        samples, "front_left_wheel_joint"
    )

    assert result.consistent
    assert math.isclose(result.position_delta_rad, 2.0)
    assert math.isclose(result.integrated_velocity_rad, 2.0)
    assert math.isclose(result.error_rad, 0.0)


def test_factor_of_two_rpm_scaling_is_rejected():
    samples = [
        _kinematic_sample(20.0, 0.0, 2.0),
        _kinematic_sample(21.0, 1.0, 2.0),
        _kinematic_sample(22.0, 2.0, 2.0),
    ]

    result = evaluate_position_velocity_consistency(
        samples, "front_left_wheel_joint"
    )

    assert not result.consistent
    assert math.isclose(result.position_delta_rad, 2.0)
    assert math.isclose(result.integrated_velocity_rad, 4.0)
    assert math.isclose(result.error_rad, 2.0)


def test_missing_kinematic_samples_fail_closed():
    result = evaluate_position_velocity_consistency([], "front_left_wheel_joint")

    assert not result.consistent
    assert math.isinf(result.error_rad)


def test_start_release_retains_enable_but_stop_and_invalid_panel_block_motion():
    assert hardware_safety_allows_motion(dict(ENABLED_GATE, start_active=0.0))
    assert hardware_safety_allows_motion(dict(ENABLED_GATE, start_active=1.0))
    for field, value in (("stop_ok", 0.0), ("start_led_on", 0.0),
                         ("stop_led_on", 1.0), ("reset_active", 0.5)):
        assert not hardware_safety_allows_motion(dict(ENABLED_GATE, **{field: value}))
