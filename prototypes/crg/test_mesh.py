"""Synthetic checks for the standalone mesher."""

import unittest

import numpy as np
from road import axis, mesh


class MeshTest(unittest.TestCase):
    def setUp(self):
        u, v = np.mgrid[:7, :7]
        self.p = np.stack((u, v, 3 + 0.1 * u - 0.2 * v), axis=-1)

    def test_normal_and_open_ends(self):
        a = axis(7, 4)
        result = mesh(self.p, a, a, True)
        self.assertEqual(len(result["faces"]), 8)
        np.testing.assert_array_equal(result["vertices"][-1], self.p[-1, -1])
        n = np.array([-0.1, 0.2, 1])
        self.assertTrue(np.allclose(result["normals"], n / np.linalg.norm(n)))

    def test_missing_between_knots(self):
        self.p[1, 1, 2] = np.nan
        a = axis(7, 2)
        result = mesh(self.p, a, a, False)
        self.assertEqual(len(result["faces"]), 16)
        self.assertTrue(np.isfinite(result["vertices"]).all())
        self.assertLess(result["faces"].max(), len(result["vertices"]))

    def test_seam(self):
        angle = np.arange(48)[:, None] * 2 * np.pi / 48
        radius = np.array([2.0, 1.9, 1.8])
        p = np.stack(
            (radius * np.cos(angle), radius * np.sin(angle), np.zeros((48, 3))), axis=-1
        )
        a, b = np.arange(48), np.arange(3)
        self.assertEqual(len(mesh(p, a, b, True)["faces"]), 192)
        p[-1, :, 2] += 0.1
        self.assertEqual(len(mesh(p, a, b, True)["faces"]), 188)
