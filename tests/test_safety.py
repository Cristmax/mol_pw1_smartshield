import math
import unittest

from smartshield_sim.safety_model import (
    limit_velocity,
    calculate_braking_distance,
    calculate_safe_speed,
    calculate_risk_speed_limit,
    limit_acceleration,
    requires_sensor_stop,
    get_forward_clearance
)


class TestSafety(unittest.TestCase):

    def test_linear_speed_limit(self):

        linear, angular = limit_velocity(
            2.0, 0.0
        )

        self.assertEqual(linear, 0.5)

    def test_angular_speed_limit(self):

        linear, angular = limit_velocity(
            0.0, 3.0
        )

        self.assertEqual(angular, 1.0)

    def test_negative_angular_speed_limit(self):

        linear, angular = limit_velocity(
            0.0, -3.0
        )

        self.assertEqual(angular, -1.0)

    def test_reverse_disabled(self):

        linear, angular = limit_velocity(
            -0.5, 0.0
        )

        self.assertEqual(linear, 0.0)

    def test_invalid_velocity(self):

        self.assertEqual(
            limit_velocity(math.nan, 0.0),
            (0.0, 0.0)
        )

    def test_braking_distance(self):

        self.assertAlmostEqual(
            calculate_braking_distance(0.4),
            0.34
        )

    def test_braking_distance_increases(self):

        self.assertGreater(
            calculate_braking_distance(0.5),
            calculate_braking_distance(0.2)
        )

    def test_close_obstacle(self):

        self.assertEqual(
            calculate_safe_speed(0.1),
            0.0
        )

    def test_safe_distance(self):

        self.assertEqual(
            calculate_safe_speed(5.0),
            0.5
        )

    def test_safe_speed_increases(self):

        self.assertGreater(
            calculate_safe_speed(1.0),
            calculate_safe_speed(0.2)
        )

    def test_safe_speed_invalid_data(self):

        self.assertEqual(
            calculate_safe_speed(math.nan),
            0.0
        )

    def test_risk_reduces_speed(self):

        self.assertGreater(
            calculate_risk_speed_limit(0.1, 0.0),
            calculate_risk_speed_limit(0.9, 0.0)
        )

    def test_uncertainty_reduces_speed(self):

        self.assertGreater(
            calculate_risk_speed_limit(0.0, 0.1),
            calculate_risk_speed_limit(0.0, 0.9)
        )

    def test_acceleration_limit(self):

        result = limit_acceleration(
            0.0, 0.5, 0.1, 0.4, 0.8
        )

        self.assertAlmostEqual(
            result,
            0.04
        )

    def test_deceleration_limit(self):

        result = limit_acceleration(
            0.5, 0.0, 0.1, 0.4, 0.8
        )

        self.assertAlmostEqual(
            result,
            0.42
        )

    def test_normal_sensor(self):

        self.assertFalse(
            requires_sensor_stop(0.05, 0.1)
        )

    def test_missing_sensor_data(self):

        self.assertTrue(
            requires_sensor_stop(0.6, 0.1)
        )

    def test_high_uncertainty(self):

        self.assertTrue(
            requires_sensor_stop(0.1, 0.9)
        )

    def test_complete_dropout(self):

        self.assertTrue(
            requires_sensor_stop(1.0, 1.0)
        )

    def test_forward_clearance(self):

        clearance = get_forward_clearance(
            [1.0],
            0.0,
            0.0,
            0.1,
            5.0,
            0.2
        )

        self.assertAlmostEqual(
            clearance,
            0.8
        )

    def test_side_obstacle(self):

        clearance = get_forward_clearance(
            [1.0],
            math.pi / 2,
            0.0,
            0.1,
            5.0,
            0.2
        )

        self.assertEqual(
            clearance,
            math.inf
        )


if __name__ == '__main__':
    unittest.main(verbosity=2)