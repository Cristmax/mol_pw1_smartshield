import math
import unittest

from smartshield_sim.navigation_model import (
    normalize_angle,
    distance_to_goal,
    is_position_free,
    is_segment_free,
    plan_path,
    sector_for_angle,
    direction_cost,
    choose_direction
)


class TestNavigation(unittest.TestCase):

    def test_goal_distance(self):

        self.assertAlmostEqual(
            distance_to_goal(0, 0, 3, 4),
            5.0
        )

    def test_normalize_angle(self):

        self.assertAlmostEqual(
            normalize_angle(2 * math.pi),
            0.0
        )

    def test_free_start_position(self):

        self.assertTrue(
            is_position_free(1.0, 1.0)
        )

    def test_obstacle_position(self):

        self.assertFalse(
            is_position_free(4.0, 3.0)
        )

    def test_world_boundary(self):

        self.assertFalse(
            is_position_free(0.1, 0.1)
        )

    def test_safe_margin(self):

        self.assertFalse(
            is_position_free(2.7, 3.0)
        )

    def test_free_segment(self):

        self.assertTrue(
            is_segment_free(
                1.0, 1.0,
                2.0, 1.0
            )
        )

    def test_blocked_segment(self):

        self.assertFalse(
            is_segment_free(
                1.0, 3.0,
                6.0, 3.0
            )
        )

    def test_path_exists(self):

        path = plan_path(
            1.0, 1.0,
            9.0, 9.0
        )

        self.assertGreater(
            len(path),
            1
        )

    def test_path_goal(self):

        path = plan_path(
            1.0, 1.0,
            9.0, 9.0
        )

        self.assertEqual(
            path[-1],
            (9.0, 9.0)
        )

    def test_path_avoids_obstacles(self):

        path = plan_path(
            1.0, 1.0,
            9.0, 9.0
        )

        self.assertGreater(len(path), 1)

        for first, second in zip(
            path,
            path[1:]
        ):

            self.assertTrue(
                is_segment_free(
                    *first,
                    *second
                )
            )

    def test_invalid_goal(self):

        path = plan_path(
            1.0, 1.0,
            4.0, 3.0
        )

        self.assertEqual(path, [])

    def test_front_sector(self):

        self.assertEqual(
            sector_for_angle(0.0),
            'front'
        )

    def test_left_sector(self):

        self.assertEqual(
            sector_for_angle(math.pi / 2),
            'left'
        )

    def test_right_sector(self):

        self.assertEqual(
            sector_for_angle(-math.pi / 2),
            'right'
        )

    def test_risk_increases_cost(self):

        low_risk = direction_cost(
            0.0, 0.0, 0.1, 0.0
        )

        high_risk = direction_cost(
            0.0, 0.0, 0.9, 0.0
        )

        self.assertGreater(
            high_risk,
            low_risk
        )

    def test_uncertainty_increases_cost(self):

        low = direction_cost(
            0.0, 0.0, 0.0, 0.1
        )

        high = direction_cost(
            0.0, 0.0, 0.0, 0.9
        )

        self.assertGreater(high, low)

    def test_safe_direction_selection(self):

        sectors = {
            'front': {
                'risk': 1.0,
                'uncertainty': 0.0
            },
            'left': {
                'risk': 0.0,
                'uncertainty': 0.0
            },
            'right': {
                'risk': 1.0,
                'uncertainty': 0.0
            }
        }

        direction = choose_direction(
            math.radians(20),
            sectors
        )

        self.assertEqual(
            sector_for_angle(direction),
            'left'
        )


if __name__ == '__main__':
    unittest.main(verbosity=2)