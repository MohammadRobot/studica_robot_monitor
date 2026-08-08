from studica_robot_monitor.health import diagnostic_blocks_motor_validation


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
