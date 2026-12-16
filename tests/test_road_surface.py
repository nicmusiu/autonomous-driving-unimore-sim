"""Small synthetic CRG grids. No private assets or native library required."""

from importlib.util import find_spec
from unittest import TestCase, skipUnless
from unittest.mock import Mock

import numpy as np

from configuration import GUIConfig
from visualization.road_surface import (
    line_segments,
    mesh,
    overview_bounds,
    sample_surface,
    surface_residual,
    wall_segments,
)


class Plane:
    m = np.array([0, 1.5, -0.2, 0.2, 0.15, 0.1, np.nan, np.nan, 0])
    cp = 1

    def __init__(self):
        self.lib = Mock(
            grid=Mock(side_effect=self.grid), project=Mock(side_effect=self.project)
        )

    @staticmethod
    def grid(cp, n, k, u, v, p):
        p[:, :, 0] = u[:, None]
        p[:, :, 1] = v
        p[:, :, 2] = 9 + u[:, None] * 0.03 - v * 0.02

    @staticmethod
    def project(cp, n, p):
        p[:, 2:4] = p[:, :2]
        p[:, 4] = 9 + p[:, 0] * 0.03 - p[:, 1] * 0.02
        p[:, 5] = 0


class RoadSurfaceTests(TestCase):
    def test_native_sampling_and_relative_color_quantity_preserve_absolute_xyz(self):
        road = Plane()
        result = sample_surface(road, 0.60, 0.10, relative=True)
        xyz = result["vertices"]
        np.testing.assert_allclose(xyz[::5, 0], [0, 0.6, 1.2, 1.5])
        np.testing.assert_allclose(xyz[:, 2], 9 + 0.03 * xyz[:, 0] - 0.02 * xyz[:, 1])
        np.testing.assert_allclose(result["relative"], -0.02 * xyz[:, 1], atol=1e-12)
        self.assertEqual(result["faces"].shape, (24, 3))
        normal = np.array([-0.03, 0.02, 1])
        self.assertTrue(np.allclose(result["normals"], normal / np.linalg.norm(normal)))

    def test_missing_native_sample_eliminates_coarse_cell(self):
        u, v = np.mgrid[:5, :5]
        p = np.stack((u, v, u + v), axis=2).astype(float)
        p[1, 1, 2] = np.nan
        result = mesh(
            p, np.arange(0, 5, 2), np.arange(0, 5, 2), False, reference_z=p[:, 2, 2]
        )
        self.assertEqual(len(result["faces"]), 6)
        self.assertEqual(len(result["relative"]), len(result["vertices"]))
        self.assertTrue(np.isfinite(result["vertices"]).all())

    def test_boundaries_break_at_unsupported_points_and_wall_corners_keep_xy(self):
        road = Plane()
        xy = np.array([[0, 0], [0.1, 0], [0.2, 1], [0.3, 0.1], [0.4, 0.1]])
        box = np.array([[0, 0], [0.1, 0], [0.1, 0.1], [0, 0.1]])
        polygons = np.array([box, box + [0, 1], box - [0, 1]])
        original = polygons.copy()
        with self.assertLogs("visualization.road_surface", level="WARNING"):
            line = line_segments(road, xy, "boundary")
            walls = wall_segments(road, polygons, (0, 4, 1, 5, 2, 6, 3, 7))
        np.testing.assert_equal(line[:, :2], xy[[0, 1, 3, 4]])
        np.testing.assert_equal(original, polygons)
        self.assertEqual(len(walls), 3 * 8)
        xy = polygons.reshape(-1, 2)
        np.testing.assert_equal(walls[::2, :2], xy)
        np.testing.assert_allclose(
            walls[::2, 2], 9 + 0.03 * xy[:, 0] - 0.02 * np.clip(xy[:, 1], -0.2, 0.2)
        )
        np.testing.assert_allclose(walls[1::2, 2] - walls[::2, 2], 1)

    def test_adjacent_walls_share_height_across_lateral_limit(self):
        road = Plane()
        first = np.array([[0, 0.1], [0.3, 0.1], [0.3, 0.3], [0, 0.3]])
        second = first + [0.3, 0]
        with self.assertLogs("visualization.road_surface", level="WARNING"):
            base = wall_segments(road, [first, second], (0, 1, 2, 3)).reshape(2, 4, 3)
        np.testing.assert_equal(base[0, [1, 2]], base[1, [0, 3]])
        self.assertAlmostEqual(base[0, 2, 2], 9 + 0.03 * 0.3 - 0.02 * 0.2)
        self.assertAlmostEqual(base[0, 1, 2], 9 + 0.03 * 0.3 - 0.02 * 0.1)

    def test_invalid_edge_knot_uses_nearest_supported_height(self):
        road = Plane()

        def hole(cp, n, k, u, v, p):
            Plane.grid(cp, n, k, u, v, p)
            p[:, v > 0.15, 2] = np.nan

        road.lib.grid.side_effect = hole
        box = np.array([[0, 0.3], [0.3, 0.3], [0.3, 0.4], [0, 0.4]])
        with self.assertLogs("visualization.road_surface", level="WARNING"):
            base = wall_segments(road, [box], (0, 1, 2, 3))
        np.testing.assert_allclose(base[:, 2], 9 + 0.03 * box[:, 0] - 0.02 * 0.1)

    def test_residual_rejects_grade_and_bank_including_open_edges(self):
        u, v = np.mgrid[:61, :31]
        z = 100 + 0.05 * u - 0.04 * v + 0.001 * u * v
        np.testing.assert_allclose(surface_residual(z, 6, 3, False), 0, atol=1e-12)
        z[15, 10] += 0.04
        z[45, 20] -= 0.03
        z[8, 5] = np.nan
        residual = surface_residual(z, 6, 3, False)
        self.assertGreater(residual[15, 10], 0.035)
        self.assertLess(residual[45, 20], -0.025)
        np.testing.assert_array_equal(np.isnan(residual), np.isnan(z))

    def test_sigma_axes_and_periodic_seam(self):
        z = np.zeros((31, 31))
        z[0, 15] = 0.03
        residual = surface_residual(z, 3, 1, True)
        self.assertAlmostEqual(residual[-1, 15], residual[1, 15])
        self.assertLess(residual[3, 15], residual[0, 18])
        reversed_axes = surface_residual(z, 1, 3, True)
        self.assertGreater(reversed_axes[3, 15], reversed_axes[0, 18])

    def test_residual_computed_before_decimation_and_does_not_move_vertices(self):
        road = Plane()

        def bump(cp, n, k, u, v, p):
            Plane.grid(cp, n, k, u, v, p)
            p[5, 2, 2] += 0.04  # omitted by the 4-row stride

        road.lib.grid.side_effect = bump
        baseline = sample_surface(road, 0.6, 0.1)
        result = sample_surface(road, 0.6, 0.1, residual_scales=(0.3, 0.1))
        for key in ("vertices", "normals", "faces"):
            np.testing.assert_array_equal(baseline[key], result[key])
        self.assertLess(result["residual"][7], 0)
        self.assertNotIn("residual", baseline)

    @skipUnless(
        find_spec("OpenGL") and find_spec("pyqtgraph") and find_spec("PySide6"),
        "GUI dependencies unavailable",
    )
    def test_residual_colors_are_signed_centered_and_saturate(self):
        from visualization.road_item import residual_colors

        values = np.array([-40, -30, -15, 0, 15, 30, 40]) / 1000
        colors = residual_colors(values, 30)
        grey = np.array([1, 1, 0.75, 0.5, 0.25, 0, 0])
        np.testing.assert_equal(
            colors, np.column_stack((grey, grey, grey, np.ones_like(grey)))
        )
        np.testing.assert_equal(colors, residual_colors(values / 2, 15))

    def test_overview_matches_mesh_without_building_one(self):
        road = Plane()
        road.m = road.m.copy()
        road.m[1] = 100
        vertices = sample_surface(road, 0.6, 0.2)["vertices"]
        road.lib.grid.reset_mock()
        low, high = overview_bounds(road, 0.6, 0.2)
        np.testing.assert_array_equal(low, vertices.min(0))
        np.testing.assert_array_equal(high, vertices.max(0))
        self.assertGreater(road.lib.grid.call_count, 1)
        self.assertTrue(all(call.args[1] <= 128 for call in road.lib.grid.call_args_list))

    def test_config(self):
        self.assertFalse(GUIConfig().road_wireframe)
        for mode in ("none", "standard", "absolute", "relative", "residual"):
            self.assertTrue(GUIConfig(road_color=mode, road_wireframe=True).road_wireframe)
        self.assertEqual(GUIConfig().road_color, "standard")
        for options in (
            {"road_color": "invalid"},
            {"road_wireframe": "false"},
            {"road_wireframe": 1},
            {"residual_sigma_u": 0},
            {"residual_sigma_v": -1},
            {"residual_range_mm": float("nan")},
            {"road_spacing_u": 0},
            {"road_spacing_v": -1},
        ):
            with self.assertRaises(ValueError):
                GUIConfig(**options)
