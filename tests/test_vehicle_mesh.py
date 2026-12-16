from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

import numpy as np

from visualization.vehicle_mesh import WHEEL_GROUPS, load_vehicle_mesh


class VehicleMeshTests(TestCase):
    def test_blender_materials_tire_quadrants_and_axes(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "vehicle.obj"
            path.with_suffix(".mtl").write_text(
                "newmtl TYRE\nKd 0 0 0\nnewmtl paint #1\nKd 1 0 0\nd 0.5\n"
            )
            with path.open("w") as stream:
                stream.write("mtllib vehicle.mtl\nvn 0 1 0\no Object001\nusemtl TYRE\n")
                for i, (x, z) in enumerate(((2, 4), (-2, 4), (2, -2), (-2, -2))):
                    for y, dz in ((0, -1), (0, 1), (2, 1), (2, -1)):
                        stream.write(f"v {x} {y} {z + dz}\n")
                    stream.write("f " + " ".join(f"{4*i+j}//1" for j in range(1, 5)) + "\n")
                stream.write("o CAR\nusemtl paint #1\nf 1//1 2//1 3//1\n"
                             "o Plane\nusemtl TYRE\nf 1//1 2//1 3//1\n")
            vertices, parts = load_vehicle_mesh(path, 3, 1.8, 0, -.3)
            self.assertEqual(len(parts), 5)
            for i, wheel in enumerate(WHEEL_GROUPS):
                faces = parts[wheel, "TYRE"].faces
                self.assertEqual(faces.shape, (2, 3))
                points = vertices[faces.ravel()]
                center = (points.min(0) + points.max(0)) / 2
                np.testing.assert_allclose(center, [1.8 if i < 2 else -1.2, (-1)**i, .2])
            paint = parts["CAR", "paint #1"]
            np.testing.assert_allclose(paint.color, [1, 0, 0, .5])
            np.testing.assert_allclose(paint.normals[0, 0], [0, 0, 1])
