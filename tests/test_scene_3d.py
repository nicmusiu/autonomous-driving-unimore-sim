from dataclasses import replace
from importlib.util import find_spec
from math import cos, pi, radians, remainder, sin
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase, skipUnless
from unittest.mock import Mock, patch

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
        self.model = load_model(Path(__file__).resolve().parents[1] / "config/models/a2rl/model.yaml")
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

    def test_cabin_wheel_follows_command_then_road_angles(self):
        from PySide6.QtGui import QVector3D
        from communication.messages import CommandSample
        from visualization.scene_3d import Scene3D
        from visualization.vehicle_mesh import MeshPart, load_vehicle_mesh

        vertices, groups = load_vehicle_mesh(self.mesh_path, 3, 1, 0, 0)
        center = np.array([1., .4, .9])
        up = np.array([.6, 0, .8])
        angles = np.arange(64) * (2 * pi / 64)
        rim = center + .2 * (np.outer(np.cos(angles), up) + np.outer(np.sin(angles), [0, 1, 0]))
        ids = np.arange(64, dtype=np.uint32) + len(vertices)
        faces = np.column_stack((ids, np.roll(ids, 1), np.roll(ids, 2)))
        groups["Steering_Wheel", "rim"] = MeshPart(faces[:32])
        groups["Steering_Wheel", "trim"] = MeshPart(faces[32:])
        groups["Steering_Column", "fixed"] = MeshPart(faces[:1])
        with patch("visualization.scene_3d.load_vehicle_mesh", return_value=(np.vstack((vertices, rim)), groups)):
            scene = Scene3D(None, None, self.model, 1.2, mesh_path=self.mesh_path)
        self.addCleanup(scene.close)
        for part in ("rim", "trim"):
            self.assertIs(scene._vehicle_mesh["Steering_Wheel", part].parentItem(), scene._steering_wheel)
        self.assertIs(scene._vehicle_mesh["Steering_Column", "fixed"].parentItem(), scene._vehicle)
        sample = self.sample(((1, 0, 0), (0, 1, 0), (0, 0, 1)))
        ratio = self.model.steering.ratio
        for command, road, angle in ((pi / 2, [-.1, -.2], pi / 2), (0, [.1, .2], 0),
                                     (None, [-.1, -.2], -.15 * ratio), (None, [.1], .1 * ratio),
                                     (None, [], 0)):
            signals = {**sample.additional_signals, **dict(zip(FRONT_WHEEL_STEERING, road))}
            applied = None if command is None else CommandSample(0, 0, command)
            scene.place_vehicle(replace(sample, applied_command=applied, additional_signals=signals))
            transform = scene._steering_wheel.transform()
            np.testing.assert_allclose(transform.map(QVector3D(*center)).toTuple(), center, atol=1e-6)
            np.testing.assert_allclose(transform.mapVector(QVector3D(*up)).toTuple(),
                                       up * cos(angle) + [0, sin(angle), 0], atol=1e-6)

    def test_educational_track_only_moves_wheels_laterally(self):
        from visualization.scene_3d import Scene3D

        baseline = load_model(Path(__file__).resolve().parents[1] / "config/models/educational/model.yaml")
        model = replace(baseline, visualization=replace(baseline.visualization, mesh_front_track=1.78,
                                                        mesh_rear_track=1.79))
        scenes = []
        for profile in (baseline, model):
            scene = Scene3D(None, None, profile, 1.1, mesh_path=self.mesh_path)
            self.addCleanup(scene.close)
            scenes.append(scene)
        scene._wheel_spin = [1.2] * 4
        scene._place_wheels(dict(zip(FRONT_WHEEL_STEERING, (.45, -.45))))
        for i, (item, pivot, mount) in enumerate(scene._wheels):
            _, old_pivot, old_mount = scenes[0]._wheels[i]
            self.assertEqual(pivot, old_pivot)
            self.assertEqual((mount.x(), mount.z()), (old_mount.x(), old_mount.z()))
            center_y = model.reference_points.front_axle[1] - model.reference_points.center_of_mass[1]
            self.assertAlmostEqual(mount.y() - center_y, (.89 if i < 2 else .895) * (-1)**i, places=6)
            np.testing.assert_allclose(item.transform().map(pivot).toTuple(), mount.toTuple(), atol=1e-6)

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

    def test_opponents_share_mesh_and_buffers_with_stable_colors_and_optional_outlines(self):
        from pyqtgraph import glColor
        from pyqtgraph.opengl import GLLinePlotItem
        from PySide6.QtGui import QVector3D

        from visualization.scene_3d import Scene3D
        from visualization.vehicle_mesh import BODY_GROUPS, WHEEL_GROUPS

        box = self.model.collision_box
        corners = [(box.offset_x + sx * box.length / 2, box.offset_y + sy * box.width / 2)
                   for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
        for show_box in (False, True):
            with self.subTest(show_box=show_box):
                scene = Scene3D(None, None, self.model, 1.2, mesh_path=self.mesh_path,
                                mesh_ground_offset=.31, opponent_corners=corners, show_collision_box=show_box)
                self.addCleanup(scene.close)
                poses = {"0": (1, 2, 0), "1": (6, 3, pi / 2)}
                with patch("visualization.scene_3d.uniform", side_effect=[.3, .65]) as random_hue:
                    scene.place_opponents(poses)
                    roots = tuple(scene._opponents.values())
                    colors = []
                    for root in roots:
                        mesh = next(child for child in root.childItems() if not isinstance(child, GLLinePlotItem))
                        outlines = [child for child in root.childItems() if isinstance(child, GLLinePlotItem)]
                        self.assertEqual(len(outlines), int(show_box))
                        if outlines:
                            np.testing.assert_allclose(np.ptp(outlines[0].pos, axis=0), [box.length, box.width, 1.2])
                        self.assertAlmostEqual(mesh.transform().map(QVector3D()).z(), .31)
                        parts = tuple(mesh.childItems())
                        for part, (name, ego) in zip(parts, scene._vehicle_mesh.items(), strict=True):
                            self.assertIs(part.opts["meshdata"], ego.opts["meshdata"])
                            self.assertIs(part.m_vbo_position, ego.m_vbo_position)
                            self.assertIs(part.m_vbo_normal, ego.m_vbo_normal)
                            if name in WHEEL_GROUPS:
                                self.assertEqual(part.opts["color"], glColor("#252525"))
                                self.assertEqual(part.transform(), ego.transform())
                            elif name in BODY_GROUPS:
                                self.assertEqual(ego.opts["color"], glColor("#f56b24"))
                        body_colors = [part.opts["color"] for part, name in
                                       zip(parts, scene._vehicle_mesh, strict=True) if name in BODY_GROUPS]
                        self.assertEqual(body_colors[0], body_colors[1])
                        colors.append(body_colors[0])
                    self.assertNotEqual(*colors)
                    scene.place_opponents({})
                    self.assertFalse(any(root.visible() for root in roots))
                    scene.place_opponents(poses)
                    self.assertTrue(all(root.visible() for root in roots))
                    self.assertEqual(tuple(scene._opponents.values()), roots)
                    self.assertEqual(random_hue.call_count, 2)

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
        scene = dashboard._scene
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

    def test_sound_control_in_both_viewports(self):
        from visualization.dashboard import TelemetryDashboard
        from visualization.telemetry_buffer import TelemetryBuffer

        for mode in ("2D", "3D"):
            with self.subTest(mode=mode):
                audio = Mock()
                window = TelemetryDashboard(Mock(), TelemetryBuffer(), view_mode=mode,
                                            mesh_path=self.mesh_path, audio=audio)
                self.addCleanup(window.close)
                window._timer.stop()
                self.assertFalse(window._sound_checkbox.isChecked())
                window._sound_checkbox.click()
                audio.set_enabled.assert_called_once_with(True)
                window._sound_checkbox.click()
                audio.set_enabled.assert_called_with(False)

    def test_position_reset_button_and_pose_history_in_both_viewports(self):
        from communication.opponent_control import FMU_WAITING, RESET_ATTEMPT, RESET_FAILED
        from visualization.dashboard import TelemetryDashboard
        from visualization.telemetry_buffer import TelemetryBuffer

        rotation = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
        base = self.sample(rotation)

        def sample(time, position, attempt, generation=None, *, failed=False, waiting=False):
            return replace(
                base, sim_time=time, position_x=position, wheel_angular_velocities=(1,) * 4,
                reset_generation=generation,
                additional_signals={**base.additional_signals, RESET_ATTEMPT: attempt,
                                    RESET_FAILED: failed, FMU_WAITING: waiting},
            )

        for mode in ("2D", "3D"):
            with self.subTest(mode=mode):
                subscriber = Mock()
                client = Mock(send_reset=Mock(return_value=True))
                dashboard = TelemetryDashboard(
                    subscriber, TelemetryBuffer(), view_mode=mode, mesh_path=self.mesh_path,
                    model=self.model, opponent_control=client,
                )
                dashboard._timer.stop()
                self.addCleanup(dashboard.close)
                scene = dashboard._scene
                draw = Mock(wraps=scene._trajectory.setData if mode == "2D" else scene.set_trajectory)
                if mode == "2D":
                    scene._trajectory.setData = draw
                else:
                    scene.set_trajectory = draw

                def refresh(*messages):
                    subscriber.receive_sample.side_effect = [*messages, None]
                    dashboard._refresh()

                refresh(sample(0, 1, 0), sample(1, 2, 0, waiting=True))
                button = dashboard._reset_position_button
                self.assertTrue(button.isEnabled())
                self.assertIn("FMU stopped", dashboard._reset_position_status.text())
                if mode == "3D":
                    self.assertEqual(scene._wheel_spin, [1.] * 4)
                button.click()
                client.send_reset.assert_called_once()
                self.assertFalse(button.isEnabled())
                refresh(sample(1, 2, 1, failed=True, waiting=True))
                self.assertTrue(button.isEnabled())
                self.assertIn("Reset failed", dashboard._reset_position_status.text())
                button.click()
                self.assertEqual(client.send_reset.call_count, 2)
                refresh(sample(1, 100, 2, generation=1))
                self.assertTrue(button.isEnabled())
                self.assertEqual(dashboard._reset_position_status.text(), "")
                if mode == "2D":
                    self.assertEqual(draw.call_args.kwargs["connect"].tolist(), [True, True, False, False])
                else:
                    self.assertEqual(draw.call_args.args[1].tolist(), [True, True, False])
                    self.assertEqual(scene._wheel_spin, [0.] * 4)
                dashboard.close()

    def test_opponent_checkbox_and_visibility_in_both_viewports(self):
        from PySide6.QtGui import QVector3D
        from time import monotonic, sleep

        from communication.opponent_control import OpponentControl, OPPONENTS_ENABLED, opponent_pose_keys
        from communication.telemetry_publisher import TelemetryPublisher
        from communication.telemetry_subscriber import TelemetrySubscriber
        from visualization.dashboard import TelemetryDashboard
        from visualization.telemetry_buffer import TelemetryBuffer

        sample = TelemetrySample(0, 0, 0, 1, (0,) * 4, position_x=0, position_y=0, yaw=0)
        disabled = replace(sample, additional_signals={OPPONENTS_ENABLED: False})
        initial_poses = ((12, 4, pi / 2), (25, -2, 0), (40, 8, pi))
        later_poses = ((13, 5, pi), (28, -3, pi / 2), (45, 9, 0))

        def enabled_sample(poses):
            signals = {OPPONENTS_ENABLED: True}
            for index, pose in enumerate(poses):
                signals.update(zip(opponent_pose_keys(index), pose, strict=True))
            return replace(sample, additional_signals=signals)

        for mode in ("2D", "3D"):
            with (self.subTest(mode=mode), OpponentControl("tcp://127.0.0.1:*", simulator=True) as server,
                  OpponentControl(server.endpoint) as client,
                  TelemetryPublisher("tcp://127.0.0.1:*") as publisher,
                  TelemetrySubscriber(publisher.endpoint) as subscriber):
                history = TelemetryBuffer(capacity=1)
                dashboard = TelemetryDashboard(
                    subscriber, history, model=self.model, view_mode=mode,
                    mesh_path=self.mesh_path,
                    opponent_control=client,
                )
                self.addCleanup(dashboard.close)
                dashboard._timer.stop()
                checkbox = dashboard._opponent_checkbox
                def items():
                    return (dashboard._scene._opponent_items if mode == "2D" else dashboard._scene._opponents).values()

                def visible(item):
                    return item.isVisible() if mode == "2D" else item.visible()

                def check_poses(poses):
                    self.assertEqual(len(items()), len(poses))
                    for item, (x, y, yaw) in zip(items(), poses, strict=True):
                        self.assertTrue(visible(item))
                        transform = item.transform()
                        if mode == "2D":
                            self.assertEqual(transform.map(0, 0), (x, y))
                            tip = transform.map(1, 0)
                        else:
                            self.assertEqual(transform.map(QVector3D()), QVector3D(x, y, 0))
                            tip = transform.map(QVector3D(1, 0, 0)).toTuple()[:2]
                        np.testing.assert_allclose(tip, (x + cos(yaw), y + sin(yaw)), atol=1e-6)

                def refresh(message):
                    time = 0 if history.latest is None else history.latest.sim_time + 1
                    deadline = monotonic() + 1
                    while monotonic() < deadline:
                        publisher.publish(replace(message, sim_time=time))
                        dashboard._refresh()
                        if history.latest is not None and history.latest.sim_time == time:
                            return
                        sleep(.005)
                    self.fail("Dashboard did not receive loopback telemetry")

                def toggle(before, after):
                    checkbox.click()
                    self.assertFalse(checkbox.isEnabled())
                    deadline = monotonic() + 1
                    state = before
                    while state is before and monotonic() < deadline:
                        dashboard._refresh()
                        state = server.receive(state)
                        if state is before:
                            sleep(.005)
                    self.assertIs(state, after)

                refresh(disabled)
                self.assertTrue(checkbox.isEnabled())
                self.assertFalse(any(map(visible, items())))
                toggle(False, True)
                refresh(enabled_sample(initial_poses))
                self.assertTrue(checkbox.isChecked())
                check_poses(initial_poses)
                original_items = tuple(items())
                partial = enabled_sample(initial_poses)
                for key in opponent_pose_keys(1):
                    del partial.additional_signals[key]
                refresh(partial)
                self.assertEqual(list(map(visible, items())), [True, False, True])
                toggle(True, False)
                refresh(disabled)
                self.assertFalse(checkbox.isChecked())
                self.assertFalse(any(map(visible, items())))
                toggle(False, True)
                refresh(enabled_sample(later_poses))
                self.assertTrue(checkbox.isChecked())
                self.assertEqual(tuple(items()), original_items)
                check_poses(later_poses)
                dashboard.close()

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
                        outlines = [item.path() for item in dashboard._scene._world_items
                                    if isinstance(item, QGraphicsPathItem)]
                        self.assertEqual(len(outlines), int(left or right))
                        if walls is not None:
                            self.assertEqual(outlines[0].elementCount(), 5 * len(walls.polygons))
                            for index, polygon in enumerate(walls.polygons):
                                for corner, (x, y) in enumerate(polygon):
                                    point = outlines[0].elementAt(index * 5 + corner)
                                    self.assertEqual((point.x, point.y), (x, y))
                    else:
                        scene = dashboard._scene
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
            return dashboard._scene._trajectory.pos

        self.assertEqual(draw(0, (1, 2, 3)).shape, (0, 3))
        np.testing.assert_array_equal(draw(1, (2, 2, 4)), [(1, 2, 3), (2, 2, 4)])
        np.testing.assert_array_equal(draw(0, (8, 8, 2)), [(1, 2, 3), (2, 2, 4)])
        np.testing.assert_array_equal(draw(1, (9, 8, 5)), [(1, 2, 3), (2, 2, 4), (8, 8, 2), (9, 8, 5)])
        np.testing.assert_array_equal(draw(2, (10, 8, 6), missing_z=True), [(8, 8, 2), (9, 8, 5)])
        np.testing.assert_array_equal(draw(3, (11, 8, 7)), [(8, 8, 2), (9, 8, 5)])
        dashboard._ego_button.click()
        self.assertEqual(dashboard._scene._camera_mode, "ego")
        dashboard._reset_view_button.click()
        self.assertTrue(dashboard._overview_button.isChecked())
        np.testing.assert_array_equal(dashboard._scene._trajectory.pos, [(8, 8, 2), (9, 8, 5)])

    def test_hidden_crg_keeps_projection_and_camera_without_surface(self):
        from visualization.scene_3d import Scene3D

        road = Mock()
        xy = np.array([0., 1.])
        track = Mock(x=xy, y=xy, x_left=xy, y_left=xy, x_right=xy, y_right=xy)
        walls = Mock(polygons=[np.zeros((4, 2))])
        points = np.array([[0., 0., 8.], [1., 1., 9.]])
        with (patch("visualization.scene_3d.sample_surface") as build,
              patch("visualization.scene_3d.overview_bounds", return_value=points),
              patch("visualization.scene_3d.line_segments", return_value=points) as lines,
              patch("visualization.scene_3d.wall_segments", return_value=points) as boxes):
            scene = Scene3D(track, walls, self.model, 1.2, mesh_path=self.mesh_path,
                            road=road, road_color="none", road_wireframe=True)
            self.addCleanup(scene.close)
            build.assert_not_called()
            self.assertIsNone(scene._surface)
            self.assertEqual(lines.call_count, 3)
            self.assertTrue(all(c.args[0] is road for c in lines.call_args_list))
            boxes.assert_called_once()
            self.assertIs(boxes.call_args.args[0], road)
            self.assertEqual(scene.opts["center"].z(), 8.5)
            scene.set_camera("ego")
            scene.place_vehicle(self.sample(((1, 0, 0), (0, 1, 0), (0, 0, 1)), position=(1, 1, 8.45)))
            self.assertAlmostEqual(scene.opts["center"].z(), 8.45, places=5)

    def test_wireframe_reuses_fill_buffers_and_restores_state(self):
        from visualization.road_item import RoadItem
        from visualization.road_surface import mesh
        from unittest.mock import MagicMock

        u, v = np.mgrid[:3, :3]
        p = np.stack((u, v, u * .04 + v * .06), axis=2)
        data = mesh(p, np.arange(3), np.arange(3), False,
                    reference_z=p[:, 1, 2], residual_sigmas=(1, 1))
        for mode in ("standard", "absolute", "relative", "residual"):
            item = RoadItem(data, mode, wireframe=True)
            item.parseMeshData()
            with (patch("visualization.road_item.GL") as gl,
                  patch("visualization.road_item.QOpenGLContext"),
                  patch("visualization.road_item.shaders.getShaderProgram", return_value=MagicMock()),
                  patch("visualization.road_item.GLMeshItem.paint") as fill,
                  patch.object(item, "mvpMatrix"),
                  patch.object(item, "m_vbo_position") as positions,
                  patch.object(item, "m_ibo_faces") as faces,
                  patch.object(item, "upload_vertex_buffers") as upload):
                item.initializeGL()
                item.paint()
                fill.assert_called_once()
                positions.bind.assert_called_once()
                faces.bind.assert_called_once()
                gl.glDrawElements.assert_called_once_with(gl.GL_TRIANGLES, data["faces"].size,
                                                         gl.GL_UNSIGNED_INT, None)
                gl.glPolygonMode.assert_called_with(gl.GL_FRONT_AND_BACK, gl.GL_FILL)
                gl.glDepthMask.assert_called_with(True)
                upload.assert_not_called()

    def test_crg_scene_uses_absolute_pose_and_one_static_surface(self):
        from PySide6.QtGui import QVector3D
        from visualization.scene_3d import Scene3D
        from visualization.road_surface import mesh

        u, v = np.mgrid[:3, :3]
        p = np.stack((u, v, 8.0 + u * .04 + v * .06), axis=2)
        data = mesh(p, np.arange(3), np.arange(3), False, reference_z=p[:, 1, 2])
        road = Mock()
        road.frame.return_value = (1, 0, 8.1, 0, .04, .06, np.array([-.04, -.06, 1.]) / np.sqrt(1.0052))
        with patch("visualization.scene_3d.sample_surface", return_value=data) as build:
            scene = Scene3D(None, None, self.model, 1.2, mesh_path=self.mesh_path, road=road,
                            road_color="relative", mesh_com_z=.294)
            self.addCleanup(scene.close)
            self.assertAlmostEqual(scene.opts["center"].z(), 8.1, places=5)
            self.assertAlmostEqual(scene._wheels[0][2].z(), self.model.crg_calibration.front_hub[2] - .294)
            self.assertAlmostEqual(scene._wheels[2][2].z(), self.model.crg_calibration.rear_hub[2] - .294)
            scene.set_camera("ego")
            sample = self.sample(((1, 0, 0), (0, 1, 0), (0, 0, 1)), position=(1, 1, 8.45))
            for generation in (0, 0, 1):
                scene.place_vehicle(replace(sample, reset_generation=generation))
                self.assertEqual(scene._vehicle.transform().map(QVector3D()), QVector3D(1, 1, 8.45))
                self.assertEqual(scene.opts["center"], QVector3D(1, 1, 8.45))
            build.assert_called_once_with(road, .60, .10, relative=True, residual_scales=None)
            road.frame.assert_not_called()
            scene.place_opponents({0: (1, 1, 0)})
            root = scene._opponents[0]
            self.assertEqual(root.transform().map(QVector3D()), QVector3D(1, 1, 8.1))
            np.testing.assert_allclose(root.transform().mapVector(QVector3D(0, 0, 1)).toTuple(),
                                       road.frame.return_value[-1], atol=1e-6)
            road.frame.side_effect = ValueError("outside")
            scene.place_opponents({0: (1, 99, 0)})
            self.assertFalse(root.visible())
