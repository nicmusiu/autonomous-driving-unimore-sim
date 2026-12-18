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

    def test_sedan_wheels_and_material_relative_texture(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            path = root / "car body.obj"
            materials = root / "materials"
            textures = materials / "textures"
            textures.mkdir(parents=True)
            image = textures / "rim color.ppm"
            image.write_bytes(b"P6\n1 1\n255\n\xff\x00\x00")
            (materials / image.name).touch()  # A basename match must not override the map.
            (materials / "car body.mtl").write_text(
                "newmtl Tire\nKd 0 0 0\nnewmtl rim\nmap_Kd textures/rim color.ppm\n"
            )
            with path.open("w") as stream:
                stream.write("mtllib materials/car body.mtl\nvn 0 1 0\nvt 0.25 0.75\n")
                for x, z in ((1, 2), (-1, 2), (1, -2), (-1, -2)):
                    stream.write(f"v {x} 0 {z-1}\nv {x} 0 {z+1}\nv {x} 1 {z}\n")
                for obj, material in (("Tire", "Tire"), ("Wheel", "rim")):
                    stream.write(f"o {obj}\nusemtl {material}\n")
                    for i in range(1, 13, 3):
                        stream.write(f"f {i}/1/1 {i+1}/1/1 {i+2}/1/1\n")
            _, parts = load_vehicle_mesh(path, 3, 1.8, 0, -.3)
            for wheel in WHEEL_GROUPS:
                rim = parts[wheel, "rim"]
                self.assertEqual(rim.texture, image)
                np.testing.assert_array_equal(rim.uv[0, 0], [.25, .75])
                np.testing.assert_array_equal(rim.faces, parts[wheel, "TYRE"].faces)
