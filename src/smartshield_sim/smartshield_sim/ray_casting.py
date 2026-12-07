import math

from smartshield_sim.world_config import (
    WORLD_WIDTH,
    WORLD_HEIGHT,
    OBSTACLES
)


def ray_segment_distance(x, y, angle, x1, y1, x2, y2):

    # LIDAR sugár irányvektora
    dx = math.cos(angle)
    dy = math.sin(angle)

    # Szakasz irányvektora
    sx = x2 - x1
    sy = y2 - y1

    denominator = dx * sy - dy * sx

    # Párhuzamos egyenesek ellenőrzése
    if abs(denominator) < 1e-10:
        return math.inf

    qx = x1 - x
    qy = y1 - y

    t = (qx * sy - qy * sx) / denominator
    u = (qx * dy - qy * dx) / denominator

    # Érvényes metszéspont ellenőrzése
    if t >= 0.0 and 0.0 <= u <= 1.0:
        return t

    return math.inf


def cast_ray(x, y, angle, max_range=5.0):

    # Pályahatárok szakaszai
    segments = [
        (0.0, 0.0, WORLD_WIDTH, 0.0),
        (WORLD_WIDTH, 0.0, WORLD_WIDTH, WORLD_HEIGHT),
        (WORLD_WIDTH, WORLD_HEIGHT, 0.0, WORLD_HEIGHT),
        (0.0, WORLD_HEIGHT, 0.0, 0.0),
    ]

    # Akadályok oldalainak hozzáadása
    for ox, oy, width, height in OBSTACLES:

        segments.extend([
            (ox, oy, ox + width, oy),
            (ox + width, oy, ox + width, oy + height),
            (ox + width, oy + height, ox, oy + height),
            (ox, oy + height, ox, oy),
        ])

    # Legközelebbi metszéspont keresése
    distance = max_range

    for x1, y1, x2, y2 in segments:

        result = ray_segment_distance(
            x, y, angle, x1, y1, x2, y2
        )

        distance = min(distance, result)

    return distance