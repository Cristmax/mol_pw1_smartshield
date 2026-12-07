import math


MAX_LINEAR_SPEED = 0.5
MAX_ANGULAR_SPEED = 1.0

MAX_ACCELERATION = 0.4
MAX_DECELERATION = 0.8
MAX_ANGULAR_ACCELERATION = 1.5

REACTION_TIME = 0.3
STOP_DISTANCE = 0.12

MAX_MISSING_RATIO = 0.5
MAX_UNCERTAINTY = 0.8


def clamp(value, minimum, maximum):

    return max(minimum, min(maximum, value))


def limit_velocity(linear, angular):

    if not (
        math.isfinite(linear)
        and math.isfinite(angular)
    ):
        return 0.0, 0.0

    # Hátramenet egyelőre nem engedélyezett
    linear = clamp(
        linear,
        0.0,
        MAX_LINEAR_SPEED
    )

    angular = clamp(
        angular,
        -MAX_ANGULAR_SPEED,
        MAX_ANGULAR_SPEED
    )

    return linear, angular


def calculate_braking_distance(speed):

    speed = max(0.0, speed)

    reaction_distance = speed * REACTION_TIME

    braking_distance = (
        speed ** 2
        / (2.0 * MAX_DECELERATION)
    )

    return (
        reaction_distance
        + braking_distance
        + STOP_DISTANCE
    )


def calculate_safe_speed(clearance):

    if math.isnan(clearance):
        return 0.0

    if clearance <= STOP_DISTANCE:
        return 0.0

    if clearance == math.inf:
        return MAX_LINEAR_SPEED

    available = clearance - STOP_DISTANCE

    speed = (
        -MAX_DECELERATION * REACTION_TIME
        + math.sqrt(
            (MAX_DECELERATION * REACTION_TIME) ** 2
            + 2.0 * MAX_DECELERATION * available
        )
    )

    return clamp(
        speed,
        0.0,
        MAX_LINEAR_SPEED
    )


def calculate_risk_speed_limit(
    risk,
    uncertainty
):

    if not (
        math.isfinite(risk)
        and math.isfinite(uncertainty)
    ):
        return 0.0

    risk = clamp(risk, 0.0, 1.0)

    uncertainty = clamp(
        uncertainty,
        0.0,
        1.0
    )

    return (
        MAX_LINEAR_SPEED
        * (1.0 - 0.8 * risk)
        * (1.0 - uncertainty)
    )


def limit_acceleration(
    current,
    target,
    dt,
    acceleration,
    deceleration
):

    if dt <= 0.0:
        return current

    difference = target - current

    rate = (
        acceleration
        if abs(target) > abs(current)
        else deceleration
    )

    max_change = rate * dt

    return current + clamp(
        difference,
        -max_change,
        max_change
    )


def get_forward_clearance(
    ranges,
    angle_min,
    angle_increment,
    range_min,
    range_max,
    robot_radius
):

    corridor_width = robot_radius + 0.05

    clearance = math.inf

    for i, distance in enumerate(ranges):

        if not math.isfinite(distance):
            continue

        if not (
            range_min <= distance <= range_max
        ):
            continue

        if distance >= range_max:
            continue

        angle = (
            angle_min
            + i * angle_increment
        )

        forward = distance * math.cos(angle)
        lateral = distance * math.sin(angle)

        if (
            forward > 0.0
            and abs(lateral) <= corridor_width
        ):

            clearance = min(
                clearance,
                forward - robot_radius
            )

    return clearance


def requires_sensor_stop(
    missing_ratio,
    uncertainty
):

    if not (
        math.isfinite(missing_ratio)
        and math.isfinite(uncertainty)
    ):
        return True

    return (
        missing_ratio >= MAX_MISSING_RATIO
        or uncertainty >= MAX_UNCERTAINTY
    )