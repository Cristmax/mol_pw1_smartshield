import math
import unittest

from smartshield_sim.risk_model import (
    calculate_distance_risk,
    calculate_uncertainty,
    calculate_total_risk,
    classify_risk,
    evaluate_sector
)


class TestRiskModel(unittest.TestCase):

    def test_safe_distance(self):

        risk = calculate_distance_risk(5.0)

        self.assertEqual(risk, 0.0)

    def test_critical_distance(self):

        risk = calculate_distance_risk(0.25)

        self.assertEqual(risk, 1.0)

    def test_missing_distance(self):

        risk = calculate_distance_risk(None)

        self.assertEqual(risk, 1.0)

    def test_no_uncertainty(self):

        uncertainty = calculate_uncertainty(
            0.0,
            0.0
        )

        self.assertEqual(uncertainty, 0.0)

    def test_missing_measurements(self):

        uncertainty = calculate_uncertainty(
            0.5,
            0.0
        )

        self.assertAlmostEqual(
            uncertainty,
            0.35
        )

    def test_measurement_noise(self):

        uncertainty = calculate_uncertainty(
            0.0,
            0.1
        )

        self.assertAlmostEqual(
            uncertainty,
            0.15
        )

    def test_uncertainty_increases_risk(self):

        risk = calculate_total_risk(
            0.2,
            0.5
        )

        self.assertGreater(risk, 0.2)

    def test_critical_risk_preserved(self):

        risk = calculate_total_risk(
            1.0,
            0.0
        )

        self.assertEqual(risk, 1.0)

    def test_risk_classification(self):

        self.assertEqual(
            classify_risk(0.1),
            'BIZTONSAGOS'
        )

        self.assertEqual(
            classify_risk(0.3),
            'FIGYELEM'
        )

        self.assertEqual(
            classify_risk(0.6),
            'VESZELY'
        )

        self.assertEqual(
            classify_risk(0.9),
            'KRITIKUS'
        )

    def test_valid_sector(self):

        ranges = [5.0] * 10

        result = evaluate_sector(
            ranges,
            list(range(10)),
            [ranges],
            0.1,
            5.0
        )

        self.assertEqual(
            result['risk'],
            0.0
        )

    def test_partial_dropout(self):

        ranges = [
            5.0,
            math.nan,
            5.0,
            math.nan
        ]

        result = evaluate_sector(
            ranges,
            list(range(4)),
            [ranges],
            0.1,
            5.0
        )

        self.assertEqual(
            result['valid_measurements'],
            2
        )

        self.assertAlmostEqual(
            result['missing_ratio'],
            0.5
        )

        self.assertGreater(
            result['risk'],
            0.0
        )

    def test_complete_dropout(self):

        ranges = [math.nan] * 10

        result = evaluate_sector(
            ranges,
            list(range(10)),
            [ranges],
            0.1,
            5.0
        )

        self.assertEqual(
            result['risk'],
            1.0
        )

        self.assertEqual(
            result['uncertainty'],
            1.0
        )

        self.assertEqual(
            result['state'],
            'KRITIKUS'
        )

    def test_temporal_noise(self):

        history = [
            [1.0],
            [1.1],
            [0.9],
            [1.05],
            [0.95]
        ]

        result = evaluate_sector(
            history[-1],
            [0],
            history,
            0.1,
            5.0
        )

        self.assertGreater(
            result['temporal_std'],
            0.0
        )

        self.assertGreater(
            result['uncertainty'],
            0.0
        )

    def test_invalid_ranges(self):

        ranges = [
            math.inf,
            math.nan,
            0.01,
            10.0,
            2.0
        ]

        result = evaluate_sector(
            ranges,
            list(range(5)),
            [ranges],
            0.1,
            5.0
        )

        self.assertEqual(
            result['valid_measurements'],
            1
        )


if __name__ == '__main__':
    unittest.main(verbosity=2)