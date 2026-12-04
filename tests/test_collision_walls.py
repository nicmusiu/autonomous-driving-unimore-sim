import json
from math import hypot, pi
from pathlib import Path
from random import Random
from tempfile import TemporaryDirectory
from unittest import TestCase

from collision_engine import RectangleBody, detect_contact
from configuration import CollisionConfig
from scenarios import load_track
from scenarios.collision_walls import CollisionWalls


class CollisionWallTests(TestCase):
    def _load_track(self, hard_fields):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "track.json"
            path.write_text(json.dumps({
                "X": [0, 10], "Y": [0, 0],
                "Xl": [0, 10], "Yl": [1, 1], "Xr": [0, 10], "Yr": [-1, -1],
                **hard_fields,
            }))
            return load_track(path)

    def test_optional_hard_boundaries_and_inward_contact_forces(self):
        left = {"Xl_hard": [0, 10, 10, 0, 1e-14], "Yl_hard": [2, 2, 8, 8, 2]}
        right = {"Xr_hard": [0, 10, 10, 0], "Yr_hard": [-2, -2, -8, -8]}
        collision = CollisionConfig(enabled=True, stiffness=100, damping=0)
        for has_left, has_right in ((True, True), (True, False), (False, True), (False, False)):
            with self.subTest(left=has_left, right=has_right):
                track = self._load_track({
                    **(left if has_left else {"Xl_hard": [], "Yl_hard": []}),
                    **(right if has_right else {}),
                })
                walls = CollisionWalls.from_track(track, collision)
                self.assertIsNone(CollisionWalls.from_track(track, CollisionConfig(enabled=False)))
                if not (has_left or has_right):
                    self.assertIsNone(walls)
                    continue
                self.assertEqual(len(walls.walls), 4 * (has_left + has_right))
                for present, side in ((has_left, 1), (has_right, -1)):
                    vehicle = RectangleBody((5, side * 1.75), 1, 1)
                    if present:
                        wall, = walls.nearby(vehicle)
                        self.assertEqual(wall.center_of_mass, (5, side * 2.25))
                        self.assertEqual(wall.yaw, 0)
                        loads, = walls.resolve(vehicle)
                        self.assertEqual(loads.force_a, (0, -side * 25))
                    else:
                        self.assertEqual(walls.resolve(vehicle), ())
                self.assertEqual(walls.resolve(RectangleBody((5, 1), 1, 1)), ())

    def test_malformed_hard_pairs_name_the_invalid_fields(self):
        for fields, pattern in (
            ({"Xl_hard": [1, 2, 3]}, "missing Yl_hard"),
            ({"Xr_hard": [], "Yr_hard": [1, 2, 3]}, "Yr_hard has 3 points, expected 0"),
            ({"Xr_hard": [[1]], "Yr_hard": []}, "Xr_hard must be a one-dimensional array"),
            ({"Xl_hard": [1, 2, 3], "Yl_hard": [1, float("inf"), 3]}, "Yl_hard.*finite"),
            ({"Xl_hard": [1, 1, 1], "Yl_hard": [2, 2, 2]}, "three distinct points"),
        ):
            with self.subTest(fields=fields), self.assertRaisesRegex(ValueError, pattern):
                self._load_track(fields)

    def test_friction_parameters_are_validated_and_used_by_wall_response(self):
        for settings in ({"friction_coefficient": -0.1}, {"friction_velocity_epsilon": 0}):
            with self.subTest(settings=settings):
                with self.assertRaises(ValueError):
                    CollisionConfig(**settings)
                with self.assertRaises(ValueError):
                    CollisionWalls([0, 4, 4, 0], [0, 0, 4, 4], **settings)
        walls = CollisionWalls([0, 4, 4, 0], [0, 0, 4, 4], stiffness=100, friction_coefficient=0.3)
        loads, = walls.resolve(RectangleBody((2, 0.25), 1, 1, velocity=(2, 0)))
        self.assertAlmostEqual(loads.force_a[0], -7.5)
        self.assertAlmostEqual(loads.force_a[1], 25)

    def test_outward_position_thickness_and_corner_continuity(self):
        x, y = [0, 4, 4, 0], [0, 0, 4, 4]
        walls = CollisionWalls(x, y, 0.5)
        self.assertEqual(len(walls.walls), 4)
        first = walls.walls[0]
        self.assertEqual(first.center_of_mass, (2, -0.25))
        self.assertEqual(first.yaw, 0)
        self.assertEqual(first.width, 0.5)
        self.assertEqual(first.length, 5)
        self.assertEqual(first.velocity, (0, 0))
        self.assertEqual(first.yaw_rate, 0)
        self.assertEqual(CollisionWalls(x + [0], y + [0]).walls, walls.walls)
        for i, wall in enumerate(walls.walls):
            next_wall = walls.walls[(i + 1) % len(walls.walls)]
            self.assertIsNotNone(detect_contact(wall, next_wall))
        vehicle = RectangleBody((2, 2), 3.99, 3.99)
        self.assertEqual(walls.resolve(vehicle), ())

    def test_clockwise_right_boundary_places_walls_on_the_right(self):
        walls = CollisionWalls([0, 0, 4, 4], [0, 4, 4, 0], 0.75)
        first = walls.walls[0]
        self.assertEqual(first.center_of_mass, (0.375, 2))
        self.assertAlmostEqual(first.yaw, pi / 2)
        self.assertEqual(first.length, 4)
        self.assertEqual(first.width, 0.75)
        self.assertIsNotNone(detect_contact(walls.walls[-1], first))
        self.assertEqual(walls.resolve(RectangleBody((-0.51, 2), 1, 1)), ())

    def test_segment_order_and_exact_inner_faces_with_mixed_turns(self):
        points = [(0, 0), (1, 0), (2, 0), (2, 1), (1, 0.6), (0, 1)]
        walls = CollisionWalls(*zip(*points))
        self.assertEqual(len(walls.walls), len(points))
        for i, polygon in enumerate(walls.polygons):
            x, y = points[i]
            nx, ny = points[(i + 1) % len(points)]
            length = hypot(nx - x, ny - y)
            for corner, expected in zip(polygon, (0, 0, -0.5, -0.5), strict=True):
                distance = ((nx - x) * (corner[1] - y) - (ny - y) * (corner[0] - x)) / length
                self.assertAlmostEqual(distance, expected)

    def test_grid_matches_exhaustive_sat_with_negative_cells_and_rotated_boxes(self):
        points = [(x, -2) for x in range(-8, 8)] + [(7, 6), (-8, 6)]
        walls = CollisionWalls(*zip(*points), cell_size=1.5)
        rng = Random(53)
        for _ in range(250):
            body = RectangleBody((rng.uniform(-11, 11), rng.uniform(-5, 9)), 3.1, 1.7,
                                 yaw=rng.uniform(-pi, pi), center_offset=(0.6, -0.3))
            exhaustive = tuple(wall for wall in walls.walls if detect_contact(body, wall) is not None)
            candidates = walls.nearby(body)
            self.assertEqual(len(set(candidates)), len(candidates))
            self.assertEqual(tuple(wall for wall in candidates if detect_contact(body, wall) is not None),
                             exhaustive)

    def test_static_wall_response_uses_configured_contact_parameters(self):
        walls = CollisionWalls([0, 4, 4, 0], [0, 0, 4, 4], stiffness=100, damping=10)
        vehicle = RectangleBody((2, 0.25), 1, 1, velocity=(0, -2))
        loads, = walls.resolve(vehicle)
        self.assertEqual(loads.force_a, (0, 45))
        self.assertEqual(loads.force_b, (0, -45))
