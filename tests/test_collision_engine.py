from dataclasses import replace
from math import pi, sqrt, tanh
from unittest import TestCase

from collision_engine import CollisionLoads, ContactProperties, RectangleBody, detect_contact, resolve_collision


class CollisionEngineTests(TestCase):
    def test_typed_properties_preserve_legacy_planar_loads_and_report_height_moments(self):
        a = RectangleBody((0, 0), 2, 2, velocity=(1, 0))
        b = RectangleBody((1.5, 0), 2, 2)
        planar = ContactProperties(stiffness=1000, damping=100)
        legacy = resolve_collision(a, b, stiffness=1000, damping=100)
        self.assertEqual(resolve_collision(a, b, properties=planar), legacy)
        loads = resolve_collision(a, b, properties=replace(planar, height_a=.2, height_b=-.1))
        self.assertEqual(loads.force_a, (-600, 0))
        self.assertEqual(loads.moment_a_xyz, (0, -120, 0))
        self.assertEqual(loads.moment_b_xyz, (0, -60, 0))
        self.assertEqual(loads.contact, legacy.contact)

    def test_nonfinite_body_and_contact_inputs_are_rejected(self):
        box = RectangleBody((0, 0), 2, 2)
        for field in ("center_of_mass", "center_offset", "velocity", "yaw", "yaw_rate", "length", "width"):
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, "finite"):
                value = float("nan")
                replace(box, **{field: (value, 0) if isinstance(getattr(box, field), tuple) else value})
        for field in ContactProperties.__dataclass_fields__:
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, "finite"):
                ContactProperties(**{field: float("inf")})

    def test_regularized_friction_opposes_sliding_and_adds_equal_opposite_forces(self):
        body = RectangleBody((0, 0), 4, 2)
        wall = RectangleBody((3.75, 0), 4, 2)
        for speed in (-10, -0.05, 0, 0.05, 10):
            with self.subTest(speed=speed):
                moving = replace(body, velocity=(0, speed))
                loads = resolve_collision(moving, wall, stiffness=100, damping=10,
                                          friction_coefficient=0.3, friction_velocity_epsilon=0.1)
                fy = -0.3 * 25 * tanh(speed / 0.1)
                self.assert_vector(loads.force_a, (-25, fy))
                self.assert_vector(loads.force_b, (25, -fy))
                self.assertLessEqual(loads.force_a[1] * speed, 0)
                self.assertLessEqual(abs(loads.force_a[1]), 0.3 * 25)
                self.assertAlmostEqual(loads.moment_a, 1.875 * fy)
                self.assertAlmostEqual(loads.moment_b, 1.875 * fy)
                swapped = resolve_collision(wall, moving, stiffness=100, damping=10, friction_coefficient=0.3)
                self.assert_vector(swapped.force_a, loads.force_b)
        clamped = resolve_collision(replace(body, velocity=(-3, 10)), wall,
                                    stiffness=100, damping=10, friction_coefficient=0.3)
        self.assertEqual(clamped, CollisionLoads(contact=clamped.contact))
        moving = replace(body, velocity=(0, 2))
        self.assertEqual(resolve_collision(moving, wall),
                         resolve_collision(moving, wall, friction_coefficient=0, friction_velocity_epsilon=0.2))

    def test_rotational_contact_velocity_generates_friction(self):
        body = RectangleBody((0, 0), 4, 2, yaw_rate=1)
        wall = RectangleBody((3.75, 0), 4, 2)
        loads = resolve_collision(body, wall, stiffness=100, friction_coefficient=0.3)
        self.assertLess(loads.force_a[1], 0)
        self.assertLess(loads.moment_a, 0)

    def assert_vector(self, actual, expected):
        for component, target in zip(actual, expected, strict=True):
            self.assertAlmostEqual(component, target)

    def test_separated_and_edge_touching_rectangles_have_no_loads(self):
        a = RectangleBody((0, 0), 4, 2, velocity=(100, 0))
        for b in (RectangleBody((0, 4), 4, 2, yaw=pi / 4),
                  RectangleBody((4, 0), 4, 2), RectangleBody((4, 2), 4, 2)):
            self.assertIsNone(detect_contact(a, b))
            self.assertEqual(resolve_collision(a, b), CollisionLoads())

    def test_rotated_separation_with_overlapping_axis_aligned_bounds(self):
        a = RectangleBody((0, 0), 4, 1, yaw=pi / 4)
        b = replace(a, center_of_mass=(-0.8, 0.8))
        self.assertIsNone(detect_contact(a, b))

    def test_frontal_collision_uses_relative_speed_and_default_parameters(self):
        a = RectangleBody((0, 0), 4, 2, velocity=(10, 0))
        b = RectangleBody((3.75, 0), 4, 2, velocity=(-5, 0))
        loads = resolve_collision(a, b)
        self.assert_vector(loads.contact.point, (1.875, 0))
        self.assert_vector(loads.contact.normal, (1, 0))
        self.assertEqual(loads.contact.penetration, 0.25)
        self.assert_vector(loads.force_a, (-400_000, 0))
        self.assert_vector(loads.force_b, (400_000, 0))
        self.assertEqual((loads.moment_a, loads.moment_b), (0, 0))

    def test_lateral_contact_uses_rotational_velocity_and_com_moments(self):
        a = RectangleBody((0, 0), 4, 2, velocity=(0, 1), yaw_rate=2)
        b = RectangleBody((1, 1.5), 4, 2, yaw_rate=1)
        loads = resolve_collision(a, b, stiffness=100, damping=10)
        self.assert_vector(loads.contact.normal, (0, 1))
        self.assert_vector(loads.contact.point, (0.5, 0.75))
        self.assertAlmostEqual(loads.contact.penetration, 0.5)
        self.assert_vector(loads.force_a, (0, -75))
        self.assert_vector(loads.force_b, (0, 75))
        self.assertAlmostEqual(loads.moment_a, -37.5)
        self.assertAlmostEqual(loads.moment_b, -37.5)
        # Summing both moments about the global origin cancels the contact pair.
        self.assertAlmostEqual(loads.moment_a + loads.moment_b + loads.force_b[1], 0)
        swapped = resolve_collision(b, a, stiffness=100, damping=10)
        self.assert_vector(swapped.force_a, loads.force_b)
        self.assert_vector(swapped.force_b, loads.force_a)

    def test_oblique_collision_with_static_wall_has_triangular_intersection(self):
        vehicle = RectangleBody((0, 0), 2, 2, yaw=pi / 4, velocity=(3, 4))
        wall = RectangleBody((2, 0), 2, 10)
        loads = resolve_collision(vehicle, wall, stiffness=100, damping=10)
        depth = sqrt(2) - 1
        self.assertAlmostEqual(loads.contact.penetration, depth)
        self.assert_vector(loads.contact.normal, (1, 0))
        self.assert_vector(loads.contact.point, ((2 + sqrt(2)) / 3, 0))
        self.assert_vector(loads.force_a, (-100 * depth - 30, 0))
        self.assert_vector(loads.force_b, (100 * depth + 30, 0))

    def test_rotated_boxes_and_local_center_offset(self):
        a = RectangleBody((10, 20), 4, 2, yaw=pi / 2, center_offset=(1, 0.5))
        b = RectangleBody((9.5, 24.5), 4, 2, yaw=pi / 2)
        contact = detect_contact(a, b)
        self.assert_vector(contact.normal, (0, 1))
        self.assertAlmostEqual(contact.penetration, 0.5)
        self.assert_vector(contact.point, (9.5, 22.75))
        loads = resolve_collision(a, b, stiffness=100, damping=0)
        self.assertAlmostEqual(loads.moment_a, 25)
        self.assertAlmostEqual(loads.moment_b, 0)

    def test_containment_uses_distance_to_exit_and_inner_centroid(self):
        outer = RectangleBody((0, 0), 8, 8)
        inner = RectangleBody((2, 0), 2, 2)
        for a, b, normal in ((outer, inner, (1, 0)), (inner, outer, (-1, 0))):
            contact = detect_contact(a, b)
            self.assert_vector(contact.normal, normal)
            self.assert_vector(contact.point, (2, 0))
            self.assertEqual(contact.penetration, 3)
        centered = detect_contact(outer, replace(inner, center_of_mass=(0, 0), yaw=pi / 4))
        self.assert_vector(centered.point, (0, 0))
        self.assertAlmostEqual(centered.penetration, 4 + sqrt(2))

    def test_separation_reduces_force_and_never_causes_attraction(self):
        a = RectangleBody((0, 0), 4, 2)
        b = RectangleBody((3.75, 0), 4, 2, velocity=(1, 0))
        loads = resolve_collision(a, b, stiffness=100, damping=10)
        self.assert_vector(loads.force_b, (15, 0))
        loads = resolve_collision(a, replace(b, velocity=(3, 0)), stiffness=100, damping=10)
        self.assertIsNotNone(loads.contact)
        self.assertEqual(loads, CollisionLoads(contact=loads.contact))
