from math import atan, pi, sin, cos
from unittest import TestCase

import numpy as np

from diagnostics.vehicle_geometry import (
    axle_geometry, equivalent_steering, global_to_local, linear_fit, local_to_global,
    read, response_metrics, wheel_heading,
)


class GeometryDiagnosticTests(TestCase):
    def test_coordinate_transforms_use_world_to_local_matrix(self):
        rotation = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]])
        origin = np.array([10, 20, 3])
        points = np.array([[2, -1, 4], [-3, 0, 1]])
        world = local_to_global(points, origin, rotation)
        np.testing.assert_array_equal(world, [[11, 22, 7], [10, 17, 4]])
        np.testing.assert_array_equal(global_to_local(world, origin, rotation), points)

    def test_axle_geometry_uses_longitudinal_and_lateral_projections(self):
        geometry = axle_geometry([(1, 0.8, 0.1), (1, -0.8, 0.2),
                                  (-2, 0.7, 0.2), (-2, -0.7, 0.3)], [-0.5, 0, 0.5])
        np.testing.assert_allclose(geometry["front"], [1, 0, 0.15])
        np.testing.assert_allclose(geometry["rear"], [-2, 0, 0.25])
        self.assertEqual(geometry["wheelbase"], geometry["lf"] + geometry["lr"])
        self.assertAlmostEqual(geometry["front_track"], 1.6)
        self.assertAlmostEqual(geometry["rear_track"], 1.4)

    def test_wheel_heading_uses_spin_axis_and_ignores_axle_sign(self):
        for angle in (-0.2, 0, 0.2):
            axis = np.array([-sin(angle), cos(angle), 0.1])
            self.assertAlmostEqual(wheel_heading(axis, np.eye(3)), angle)
            self.assertAlmostEqual(wheel_heading(-axis, np.eye(3)), angle)
        with self.assertRaisesRegex(ValueError, "lateral component"):
            wheel_heading(np.array([0, 0, 1]), np.eye(3))

    def test_ackermann_conversion_on_synthetic_ideal_geometry(self):
        for curvature in (0.1, -0.1):
            left = atan(3 * curvature / (1 - 0.75 * curvature))
            right = atan(3 * curvature / (1 + 0.75 * curvature))
            angle, individual = equivalent_steering(left, right, 3, 1.5)
            self.assertAlmostEqual(angle, atan(3 * curvature))
            np.testing.assert_allclose(individual, [curvature, curvature])

    def test_invalid_geometry_and_missing_metadata_are_reported(self):
        with self.assertRaisesRegex(ValueError, "Invalid geometry"):
            equivalent_steering(pi / 2, 0.1, 3, 1.5)
        with self.assertRaisesRegex(ValueError, "Invalid geometry"):
            equivalent_steering(0.1, 0.1, float("nan"), 1.5)
        with self.assertRaisesRegex(ValueError, "missing_signal"):
            read(None, {}, ["missing_signal"])

    def test_linear_ratio_and_invalid_fit(self):
        fit = linear_fit([-1, 0, 1], [-0.04, 0.01, 0.06])
        self.assertAlmostEqual(fit["gain"], 0.05)
        self.assertAlmostEqual(fit["offset"], 0.01)
        self.assertAlmostEqual(fit["ratio"], 20)
        self.assertLess(fit["max_error"], 1e-14)
        with self.assertRaisesRegex(ValueError, "distinct commands"):
            linear_fit([0, 0], [0, 0])

    def test_step_metrics_handle_negative_angle_and_no_response(self):
        t = np.arange(25) * 0.01
        metrics = response_metrics(t, [0, -0.1, -0.5, -0.9] + [-1] * 21)
        self.assertAlmostEqual(metrics["rise_10_to_90_s"], 0.02)
        self.assertAlmostEqual(metrics["settling_2_percent_s"], 0.04)
        self.assertEqual(metrics["overshoot_percent"], 0)
        self.assertIsNone(response_metrics(t, np.zeros_like(t)))
