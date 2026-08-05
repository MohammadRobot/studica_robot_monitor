"""Pure health-rule helpers used by the live monitor and unit tests."""

from dataclasses import dataclass
import math

OK = 0
WARN = 1
ERROR = 2
STALE = 3


@dataclass(frozen=True)
class Health:
    level: int
    message: str


def worst(*levels: int) -> int:
    return max(levels, default=OK)


def age_health(age: float, warn_after: float, error_after: float) -> Health:
    if not math.isfinite(age) or age > error_after:
        return Health(STALE, "missing or stale")
    if age > warn_after:
        return Health(WARN, "feedback delayed")
    return Health(OK, "fresh")


def quaternion_health(x: float, y: float, z: float, w: float) -> Health:
    values = (x, y, z, w)
    if not all(math.isfinite(value) for value in values):
        return Health(ERROR, "non-finite quaternion")
    norm = math.sqrt(sum(value * value for value in values))
    if norm < 0.9 or norm > 1.1:
        return Health(ERROR, f"invalid quaternion norm {norm:.3f}")
    return Health(OK, "quaternion valid")


def motor_health(
    target: float,
    actual: float,
    feedback_age: float,
    encoder_fresh: bool,
    saturated: bool,
    warn_timeout: float,
    error_timeout: float,
) -> Health:
    if not all(math.isfinite(value) for value in (target, actual, feedback_age)):
        return Health(ERROR, "non-finite motor telemetry")
    if feedback_age > error_timeout or (abs(target) > 0.1 and not encoder_fresh):
        return Health(ERROR, "encoder feedback stale while commanded")
    if feedback_age > warn_timeout or not encoder_fresh:
        return Health(WARN, "encoder feedback delayed")
    if abs(target) > 0.5 and abs(actual) > 0.2 and target * actual < 0.0:
        return Health(ERROR, "encoder direction is reversed")
    error = abs(target - actual)
    tolerance = max(0.3, abs(target) * 0.15)
    if abs(target) > 0.5 and error > tolerance:
        return Health(WARN, "velocity tracking error")
    if saturated:
        return Health(WARN, "command is saturated")
    return Health(OK, "motor healthy")


def diagnostic_blocks_motor_validation(
    name: str,
    message: str,
    base_controller: str = "robot_base_controller",
) -> bool:
    """Classify whether an ERROR diagnostic invalidates motor validation."""
    # Sensor, odometry, and TF failures remain in the report without changing
    # the motor-only result. The base controller being inactive is expected
    # while the test controller owns the wheel command interfaces.
    if name.startswith("Robot/Motors/"):
        return True
    if name in ("Robot/Control/Titan", "Robot/Compute/Pi"):
        return True
    if name == "Robot/Control/Controllers":
        expected = f"inactive or missing: {base_controller}"
        return message != expected
    return False
