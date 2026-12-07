import math
import heapq

from smartshield_sim.world_config import (
    WORLD_WIDTH,
    WORLD_HEIGHT,
    ROBOT_RADIUS,
    OBSTACLES
)


GRID_RESOLUTION = 0.25
SAFETY_MARGIN = 0.25

CLEARANCE = ROBOT_RADIUS + SAFETY_MARGIN


def normalize_angle(angle):

    return math.atan2(
        math.sin(angle),
        math.cos(angle)
    )


def clamp(value, minimum, maximum):

    return max(minimum, min(maximum, value))


def distance_to_goal(x, y, goal_x, goal_y):

    return math.hypot(
        goal_x - x,
        goal_y - y
    )


def is_position_free(x, y):

    # Pályahatárok ellenőrzése
    if not (
        CLEARANCE <= x <= WORLD_WIDTH - CLEARANCE
        and
        CLEARANCE <= y <= WORLD_HEIGHT - CLEARANCE
    ):
        return False

    # Akadályok ellenőrzése
    for ox, oy, width, height in OBSTACLES:

        closest_x = max(
            ox,
            min(x, ox + width)
        )

        closest_y = max(
            oy,
            min(y, oy + height)
        )

        distance = math.hypot(
            x - closest_x,
            y - closest_y
        )

        if distance <= CLEARANCE:
            return False

    return True


def is_segment_free(x1, y1, x2, y2):

    distance = math.hypot(
        x2 - x1,
        y2 - y1
    )

    steps = max(
        1,
        math.ceil(distance / 0.05)
    )

    for i in range(steps + 1):

        ratio = i / steps

        x = x1 + ratio * (x2 - x1)
        y = y1 + ratio * (y2 - y1)

        if not is_position_free(x, y):
            return False

    return True


def world_to_grid(x, y):

    return (
        round(x / GRID_RESOLUTION),
        round(y / GRID_RESOLUTION)
    )


def grid_to_world(point):

    return (
        point[0] * GRID_RESOLUTION,
        point[1] * GRID_RESOLUTION
    )


def heuristic(a, b):

    return math.hypot(
        b[0] - a[0],
        b[1] - a[1]
    )


def reconstruct_path(came_from, current):

    path = [current]

    while current in came_from:

        current = came_from[current]
        path.append(current)

    path.reverse()

    return path


def simplify_path(path):

    if len(path) <= 2:
        return path

    result = [path[0]]
    current = 0

    while current < len(path) - 1:

        next_point = len(path) - 1

        while next_point > current + 1:

            if is_segment_free(
                *path[current],
                *path[next_point]
            ):
                break

            next_point -= 1

        result.append(path[next_point])
        current = next_point

    return result


def plan_path(start_x, start_y, goal_x, goal_y):

    if not is_position_free(start_x, start_y):
        return []

    if not is_position_free(goal_x, goal_y):
        return []

    start = world_to_grid(start_x, start_y)
    goal = world_to_grid(goal_x, goal_y)

    start_grid = grid_to_world(start)
    goal_grid = grid_to_world(goal)

    if not is_segment_free(
        start_x, start_y, *start_grid
    ):
        return []

    if not is_segment_free(
        *goal_grid, goal_x, goal_y
    ):
        return []

    # Lehetséges mozgási irányok
    directions = [
        (1, 0),
        (-1, 0),
        (0, 1),
        (0, -1),
        (1, 1),
        (1, -1),
        (-1, 1),
        (-1, -1),
    ]

    open_set = [
        (heuristic(start, goal), start)
    ]

    came_from = {}
    g_score = {start: 0.0}
    closed_set = set()

    while open_set:

        _, current = heapq.heappop(open_set)

        if current in closed_set:
            continue

        if current == goal:

            grid_path = reconstruct_path(
                came_from,
                current
            )

            path = [
                (start_x, start_y)
            ]

            path.extend(
                grid_to_world(point)
                for point in grid_path
            )

            path.append(
                (goal_x, goal_y)
            )

            return simplify_path(path)

        closed_set.add(current)

        current_world = grid_to_world(current)

        for dx, dy in directions:

            neighbor = (
                current[0] + dx,
                current[1] + dy
            )

            if neighbor in closed_set:
                continue

            neighbor_world = grid_to_world(
                neighbor
            )

            if not is_segment_free(
                *current_world,
                *neighbor_world
            ):
                continue

            tentative_score = (
                g_score[current]
                + math.hypot(dx, dy)
            )

            if tentative_score < g_score.get(
                neighbor,
                math.inf
            ):

                came_from[neighbor] = current
                g_score[neighbor] = tentative_score

                priority = (
                    tentative_score
                    + heuristic(neighbor, goal)
                )

                heapq.heappush(
                    open_set,
                    (priority, neighbor)
                )

    return []


def sector_for_angle(angle):

    degrees = math.degrees(
        normalize_angle(angle)
    )

    if -35.0 <= degrees <= 35.0:
        return 'front'

    if 35.0 < degrees <= 100.0:
        return 'left'

    if -100.0 <= degrees < -35.0:
        return 'right'

    if degrees > 100.0:
        return 'rear_left'

    return 'rear_right'


def direction_cost(
    candidate_angle,
    target_angle,
    risk,
    uncertainty,
    risk_weight=1.5
):

    goal_cost = abs(
        normalize_angle(
            candidate_angle - target_angle
        )
    ) / math.pi

    turn_cost = abs(
        normalize_angle(candidate_angle)
    ) / math.pi

    return (
        3.0 * goal_cost
        + risk_weight * risk
        + 0.5 * uncertainty
        + 0.2 * turn_cost
    )


def choose_direction(
    target_angle,
    sectors,
    risk_weight=1.5
):

    offsets = [
        -30, -15, 0, 15, 30
    ]

    best_angle = None
    best_cost = math.inf

    for offset in offsets:

        candidate = normalize_angle(
            target_angle
            + math.radians(offset)
        )

        sector_name = sector_for_angle(
            candidate
        )

        sector = sectors.get(
            sector_name,
            {}
        )

        risk = float(
            sector.get('risk', 1.0)
        )

        uncertainty = float(
            sector.get('uncertainty', 1.0)
        )

        cost = direction_cost(
            candidate,
            target_angle,
            risk,
            uncertainty,
            risk_weight
        )

        if cost < best_cost:

            best_cost = cost
            best_angle = candidate

    return best_angle