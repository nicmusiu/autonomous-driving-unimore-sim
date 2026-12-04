from dataclasses import replace
from importlib.util import find_spec
from math import cos, pi, radians, remainder, sin
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase, skipUnless
from unittest.mock import Mock

import numpy as np

from communication.messages import FRONT_WHEEL_STEERING, POSE_HEIGHT, POSE_ROTATION, TelemetrySample, decode_telemetry, encode_state
from models import load_model
from simulator.vehicle_run import _POSE_3D


@skipUnless(all(find_spec(name) for name in ("PySide6", "pyqtgraph", "OpenGL")), "OpenGL GUI dependencies unavailable")
class Scene3DTests(TestCase):
    def setUp(self):
        from pyqtgraph import mkQApp
        from visualization.scene_3d import Scene3D

        self.app = mkQApp()
        self.model = load_model(Path(__file__).resolve().parents[1] / "config/models/example/model.yaml")
        from visualization.vehicle_mesh import BODY_GROUPS, FRONT_WHEELS, REAR_WHEELS

        fixture = TemporaryDirectory()
        self.addCleanup(fixture.cleanup)
        self.mesh_path = Path(fixture.name) / "vehicle.obj"
        with self.mesh_path.open("w") as stream:
            for index, (name, x, z) in enumerate((
                (BODY_GROUPS[0], 10, 0), (BODY_GROUPS[1], 0, 0),
                (FRONT_WHEELS[0], 8, 3), (FRONT_WHEELS[1], 8, -3),
                (REAR_WHEELS[0], -2, 3), (REAR_WHEELS[1], -2, -3),
            )):
                stream.write(f"v {x - 1} 0 {z - 1}\nv {x + 1} 2 {z + 1}\nv {x} 3 {z}\n")
                first = 3 * index + 1
                stream.write(f"g {name}\nf {first} {first + 1} {first + 2}\n")
        self.scene = Scene3D(None, None, self.model, 1.2, mesh_path=self.mesh_path,
                             show_collision_box=True)
        self.addCleanup(self.scene.close)

    def sample(self, rotation, position=(10, 20, 3)):
        # Build telemetry the same way as the vehicle adapter from the FMI matrix.
        t = tuple(zip(*rotation))
        outputs = {f"vehicle.motion.chassisFrame.R.T[{i + 1},{j + 1}]": t[i][j]
                   for i in range(3) for j in range(3)}
        outputs["totalMass.r_cm_0[3]"] = position[2]
        signals = {key: outputs[name] for key, name in _POSE_3D.items()}
        sample = TelemetrySample(0, 0, 0, 1, (0,) * 4, position_x=position[0], position_y=position[1],
                                 additional_signals=signals)
        packet = encode_state(sample)
        decoded = decode_telemetry(packet)
        self.assertEqual(decoded.additional_signals[POSE_HEIGHT], position[2])
        self.assertEqual(tuple(decoded.additional_signals[key] for key in POSE_ROTATION),
                         sum(rotation, ()))
        return decoded

    def test_world_translation_and_right_hand_roll_pitch_yaw(self):
        from PySide6.QtGui import QVector3D

        for rotation, axis, endpoint in (
            (((1, 0, 0), (0, 0, -1), (0, 1, 0)), (0, 1, 0), (10, 20, 4)),
            (((0, 0, 1), (0, 1, 0), (-1, 0, 0)), (1, 0, 0), (10, 20, 2)),
            (((0, -1, 0), (1, 0, 0), (0, 0, 1)), (1, 0, 0), (10, 21, 3)),
        ):
            with self.subTest(rotation=rotation):
                self.assertTrue(self.scene.place_vehicle(self.sample(rotation)))
                transform = self.scene._vehicle.transform()
                self.assertEqual(transform.map(QVector3D()), QVector3D(10, 20, 3))
                self.assertEqual(transform.map(QVector3D(*axis)), QVector3D(*endpoint))
    def test_mesh_registration_and_independent_collision_outline(self):
        from pyqtgraph.opengl import GLLinePlotItem, GLMeshItem

        children = self.scene._vehicle.childItems()
        meshes = [child for child in children if isinstance(child, GLMeshItem)]
        outline, = (child for child in children if isinstance(child, GLLinePlotItem))
        self.assertEqual(len(meshes), 6)
        self.assertEqual(sum(item.opts["meshdata"].faces().shape[0] for item in meshes), 6)
        np.testing.assert_allclose(meshes[0].opts["color"], np.array([245, 107, 36, 255]) / 255)
        np.testing.assert_allclose(meshes[2].opts["color"], np.array([37, 37, 37, 255]) / 255)

        def points(item):
            mesh = item.opts["meshdata"]
            return mesh.vertexes()[mesh.faces()[0]]

        front, rear = points(meshes[2]), points(meshes[4])
        self.assertAlmostEqual((front[:, 0].max() + front[:, 0].min()) / 2, 1.8, places=6)
        self.assertAlmostEqual((rear[:, 0].max() + rear[:, 0].min()) / 2, -1.3, places=6)
        self.assertTrue((front[:, 1] < 0).all())
        self.assertTrue((points(meshes[3])[:, 1] > 0).all())
        self.assertAlmostEqual(front[:, 2].min(), -.25)
        self.assertAlmostEqual(front[:, 2].max() - front[:, 2].min(), .93, places=6)

        box = self.model.collision_box
        np.testing.assert_allclose(np.ptp(outline.pos, axis=0), [box.length, box.width, 1.2])
        np.testing.assert_allclose(((outline.pos.max(axis=0) + outline.pos.min(axis=0)) / 2)[:2],
                                   [box.offset_x, box.offset_y])

    def test_wheel_animation_consumes_all_samples_and_resets(self):
        from PySide6.QtGui import QVector3D
        from visualization.dashboard import TelemetryDashboard
        from visualization.telemetry_buffer import TelemetryBuffer

        identity = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
        initial = self.sample(identity)
        middle = replace(initial, sim_time=.5, wheel_angular_velocities=(pi, -pi, 2 * pi, 0))
        left, right = FRONT_WHEEL_STEERING
        last = replace(initial, sim_time=1, additional_signals={
            **initial.additional_signals, left: pi / 2, right: -pi / 4,
        })
        subscriber = Mock()
        subscriber.receive_sample.side_effect = [initial, middle, last, None, initial, None]
        dashboard = TelemetryDashboard(subscriber, TelemetryBuffer(capacity=1), model=self.model,
                                       view_mode="3D", mesh_path=self.mesh_path)
        dashboard._timer.stop()
        self.addCleanup(dashboard.close)
        dashboard._refresh()
        scene = dashboard._scene_3d
        np.testing.assert_allclose(scene._wheel_spin, [pi / 2, -pi / 2, pi, 0])
        axes = [(0, 0, -1), (0, 0, 1), (-1, 0, 0), (1, 0, 0)]
        for (item, pivot, mount), expected in zip(scene._wheels, axes, strict=True):
            transform = item.viewTransform()
            np.testing.assert_allclose(transform.map(pivot).toTuple(),
                                       (mount + QVector3D(10, 20, 3)).toTuple(), atol=2e-6)
            np.testing.assert_allclose(transform.mapVector(QVector3D(1, 0, 0)).toTuple(),
                                       expected, atol=2e-6)
        for index, expected in enumerate(((-1, 0, 0), (2**-.5, 2**-.5, 0))):
            item = scene._wheels[index][0]
            np.testing.assert_allclose(item.transform().mapVector(QVector3D(0, 1, 0)).toTuple(),
                                       expected, atol=2e-6)
        for index, width in ((0, self.model.geometry.front_track), (2, self.model.geometry.rear_track)):
            left_mount, right_mount = (wheel[2] for wheel in scene._wheels[index:index + 2])
            self.assertAlmostEqual(left_mount.y() - right_mount.y(), width, places=6)
        dashboard._refresh()
        self.assertEqual(scene._wheel_spin, [0.0] * 4)
        for item, _, _ in scene._wheels:
            self.assertEqual(item.transform().mapVector(QVector3D(1, 0, 0)), QVector3D(1, 0, 0))

    def test_both_viewports_use_the_generated_wall_geometry(self):
        from PySide6.QtWidgets import QGraphicsPathItem

        from configuration import CollisionConfig
        from scenarios import TrackData
        from scenarios.collision_walls import CollisionWalls
        from visualization.dashboard import TelemetryDashboard
        from visualization.telemetry_buffer import TelemetryBuffer

        x = np.array([0, 8])
        y = np.array([0, 0])
        base = TrackData(x, y, x, y + 1, x, y - 1)
        for left, right in ((True, True), (True, False), (False, True), (False, False)):
            track = replace(
                base, hard_left=([0, 8, 8], [2, 2, 4]) if left else None,
                hard_right=([0, 8, 8], [-2, -2, -4]) if right else None,
            )
            walls = CollisionWalls.from_track(track, CollisionConfig(enabled=True))
            for mode in ("2D", "3D"):
                with self.subTest(left=left, right=right, mode=mode):
                    dashboard = TelemetryDashboard(
                        Mock(), TelemetryBuffer(), track=track, walls=walls,
                        view_mode=mode, mesh_path=self.mesh_path,
                    )
                    dashboard._timer.stop()
                    self.addCleanup(dashboard.close)
                    if mode == "2D":
                        outlines = [item.path() for item in dashboard._world_items
                                    if isinstance(item, QGraphicsPathItem)]
                        self.assertEqual(len(outlines), int(left or right))
                        if walls is not None:
                            self.assertEqual(outlines[0].elementCount(), 5 * len(walls.polygons))
                            for index, polygon in enumerate(walls.polygons):
                                for corner, (x, y) in enumerate(polygon):
                                    point = outlines[0].elementAt(index * 5 + corner)
                                    self.assertEqual((point.x, point.y), (x, y))
                    else:
                        scene = dashboard._scene_3d
                        self.assertEqual(len(scene.items), 5 + int(left or right))
                        if walls is not None:
                            edges = scene.items[3].pos.reshape(-1, 24, 3)
                            self.assertEqual(len(edges), len(walls.polygons))
                            np.testing.assert_allclose(edges[:, [0, 1, 3, 5], :2], walls.polygons,
                                                       atol=1e-6)

    def test_follow_retains_orbit_pan_and_zoom_and_hides_missing_pose(self):
        from PySide6.QtGui import QVector3D

        identity = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
        self.scene.set_camera("follow")
        initial = self.sample(identity)
        self.scene.place_vehicle(initial)
        self.scene.setCameraPosition(pos=QVector3D(12, 19, 3), elevation=27, azimuth=63, distance=35)
        self.scene.place_vehicle(self.sample(identity, (11, 22, 4)))
        self.assertEqual(self.scene.opts["center"], QVector3D(13, 21, 4))
        self.assertEqual((self.scene.opts["elevation"], self.scene.opts["azimuth"], self.scene.opts["distance"]),
                         (27, 63, 35))
        self.assertFalse(self.scene.place_vehicle(replace(initial, additional_signals=None)))
        self.assertFalse(self.scene._vehicle.visible())

    def test_ego_orbit_is_relative_to_heading_through_wrap_spins_and_reverse(self):
        from PySide6.QtGui import QVector3D

        def pose(yaw, xyz):
            c, s = cos(radians(yaw)), sin(radians(yaw))
            # Include roll and pitch in the orientation while retaining the specified heading.
            rotation = ((.8*c, .36*c - .8*s, .48*c + .6*s),
                        (.8*s, .36*s + .8*c, .48*s - .6*c),
                        (-.6, .48, .64))
            return self.sample(rotation, xyz)

        self.scene.set_camera("ego")
        self.scene.place_vehicle(pose(165, (0, 0, 1)))
        self.assertAlmostEqual(remainder(self.scene.opts["azimuth"] - 165, 360), 180)
        self.scene.orbit(35, -20)
        self.scene.setCameraPosition(distance=12)
        for heading, position in ((179, (1, 0, 1)), (-179, (1, 1, 2)), (-90, (1, 1, 2)),
                                  (0, (1, 1, 2)), (90, (1, 1, 2)), (90, (1, 0, 2))):
            with self.subTest(heading=heading, position=position):
                self.scene.place_vehicle(pose(heading, position))
                self.assertEqual(self.scene.opts["center"], QVector3D(*position))
                self.assertAlmostEqual(remainder(self.scene.opts["azimuth"] - heading, 360), -145)
                self.assertEqual((self.scene.opts["elevation"], self.scene.opts["distance"]), (35, 12))

    def test_dashboard_trajectory_grows_in_3d_and_breaks_at_reset_and_gaps(self):
        from visualization.dashboard import TelemetryDashboard
        from visualization.telemetry_buffer import TelemetryBuffer

        history = TelemetryBuffer(capacity=4)
        dashboard = TelemetryDashboard(Mock(), history, model=self.model, view_mode="3D",
                                       mesh_path=self.mesh_path)
        dashboard._timer.stop()
        self.addCleanup(dashboard.close)
        identity = ((1, 0, 0), (0, 1, 0), (0, 0, 1))

        def draw(time, position, missing_z=False):
            sample = self.sample(identity, position)
            if missing_z:
                sample.additional_signals.pop(POSE_HEIGHT)
            history.append(replace(sample, sim_time=time), 0)
            dashboard._draw_pose(history.samples)
            return dashboard._scene_3d._trajectory.pos

        self.assertEqual(draw(0, (1, 2, 3)).shape, (0, 3))
        np.testing.assert_array_equal(draw(1, (2, 2, 4)), [(1, 2, 3), (2, 2, 4)])
        np.testing.assert_array_equal(draw(0, (8, 8, 2)), [(1, 2, 3), (2, 2, 4)])
        np.testing.assert_array_equal(draw(1, (9, 8, 5)), [(1, 2, 3), (2, 2, 4), (8, 8, 2), (9, 8, 5)])
        np.testing.assert_array_equal(draw(2, (10, 8, 6), missing_z=True), [(8, 8, 2), (9, 8, 5)])
        np.testing.assert_array_equal(draw(3, (11, 8, 7)), [(8, 8, 2), (9, 8, 5)])
        dashboard._ego_button.click()
        self.assertEqual(dashboard._scene_3d._camera_mode, "ego")
        dashboard._reset_view_button.click()
        self.assertTrue(dashboard._overview_button.isChecked())
        np.testing.assert_array_equal(dashboard._scene_3d._trajectory.pos, [(8, 8, 2), (9, 8, 5)])
