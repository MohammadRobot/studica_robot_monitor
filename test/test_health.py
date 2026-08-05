import math

from studica_robot_monitor.health import (
    ERROR,
    OK,
    STALE,
    WARN,
    age_health,
    motor_health,
    quaternion_health,
)


def test_age_thresholds():
    assert age_health(0.01, 0.1, 0.25).level == OK
    assert age_health(0.15, 0.1, 0.25).level == WARN
    assert age_health(0.5, 0.1, 0.25).level == STALE
    assert age_health(math.inf, 0.1, 0.25).level == STALE


def test_quaternion_validation():
    assert quaternion_health(0.0, 0.0, 0.0, 1.0).level == OK
    assert quaternion_health(0.0, 0.0, 0.0, 0.0).level == ERROR
    assert quaternion_health(math.nan, 0.0, 0.0, 1.0).level == ERROR


def test_motor_reversed_stale_and_tracking_error():
    assert motor_health(2.0, 2.0, 0.01, True, False, 0.1, 0.25).level == OK
    assert motor_health(2.0, -2.0, 0.01, True, False, 0.1, 0.25).level == ERROR
    assert motor_health(2.0, 2.0, 0.3, False, False, 0.1, 0.25).level == ERROR
    assert motor_health(2.0, 1.0, 0.01, True, False, 0.1, 0.25).level == WARN


def test_motor_saturation_and_nonfinite():
    assert motor_health(0.2, 0.2, 0.01, True, True, 0.1, 0.25).level == WARN
    assert motor_health(math.nan, 0.0, 0.01, True, False, 0.1, 0.25).level == ERROR
