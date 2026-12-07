import math
import statistics

from smartshield_sim.world_config import ROBOT_RADIUS


# Kockázati határértékek méterben
CRITICAL_DISTANCE = 0.3
SAFE_DISTANCE = 2.0

# Bizonytalansági referenciaérték
NOISE_REFERENCE = 0.2


def clamp(value):
    return max(0.0, min(1.0, value))


def calculate_distance_risk(distance):

    if distance is None:
        return 1.0

    # Távolság a robot külső felületétől
    clearance = max(0.0, distance - ROBOT_RADIUS)

    if clearance <= CRITICAL_DISTANCE:
        return 1.0

    if clearance >= SAFE_DISTANCE:
        return 0.0

    return clamp(
        (SAFE_DISTANCE - clearance)
        / (SAFE_DISTANCE - CRITICAL_DISTANCE)
    )


def calculate_uncertainty(
    missing_ratio,
    temporal_std
):

    noise_risk = clamp(
        temporal_std / NOISE_REFERENCE
    )

    uncertainty = (
        0.7 * missing_ratio
        + 0.3 * noise_risk
    )

    return clamp(uncertainty)


def calculate_total_risk(
    distance_risk,
    uncertainty
):

    risk = (
        distance_risk
        + 0.8 * uncertainty
        * (1.0 - distance_risk)
    )

    return clamp(risk)


def classify_risk(risk):

    if risk < 0.25:
        return 'BIZTONSAGOS'

    if risk < 0.50:
        return 'FIGYELEM'

    if risk < 0.75:
        return 'VESZELY'

    return 'KRITIKUS'


def is_valid(value, range_min, range_max):

    return (
        math.isfinite(value)
        and range_min <= value <= range_max
    )


def evaluate_sector(
    ranges,
    indices,
    history,
    range_min,
    range_max
):

    values = [
        ranges[i]
        for i in indices
        if is_valid(
            ranges[i],
            range_min,
            range_max
        )
    ]

    total = len(indices)
    valid = len(values)
    missing = total - valid

    missing_ratio = (
        missing / total
        if total > 0 else 1.0
    )

    # Legkisebb érvényes távolság
    min_distance = min(values) if values else None

    # Időbeli mérési ingadozás
    deviations = []

    for i in indices:

        samples = [
            scan[i]
            for scan in history
            if i < len(scan)
            and is_valid(
                scan[i],
                range_min,
                range_max
            )
        ]

        if len(samples) >= 2:
            deviations.append(
                statistics.stdev(samples)
            )

    temporal_std = (
        statistics.mean(deviations)
        if deviations else 0.0
    )

    distance_risk = calculate_distance_risk(
        min_distance
    )

    uncertainty = calculate_uncertainty(
        missing_ratio,
        temporal_std
    )

    risk = calculate_total_risk(
        distance_risk,
        uncertainty
    )

    # Teljes adatkiesés kezelése
    if valid == 0:
        uncertainty = 1.0
        risk = 1.0

    return {
        'min_distance': min_distance,
        'total_measurements': total,
        'valid_measurements': valid,
        'missing_measurements': missing,
        'missing_ratio': missing_ratio,
        'temporal_std': temporal_std,
        'distance_risk': distance_risk,
        'uncertainty': uncertainty,
        'risk': risk,
        'state': classify_risk(risk),
    }