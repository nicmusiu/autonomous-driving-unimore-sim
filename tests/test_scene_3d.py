from dataclasses import replace
from importlib.util import find_spec
from math import cos, radians, remainder, sin
from pathlib import Path
from unittest import TestCase, skipUnless
from unittest.mock import Mock

import numpy as np

from communication.messages import POSE_HEIGHT, POSE_ROTATION, TelemetrySample, decode_telemetry, encode_state
from models import load_model
from simulator.vehicle_run import _POSE_3D


@skipUnless(all(find_spec(name) for name in ("PySide6", "pyqtgraph", "OpenGL")), "OpenGL GUI dependencies unavailable")
class Scene3DTests(TestCase):
    def setUp(self):
        from pyqtgraph import mkQApp
        from visualization.scene_3d import Scene3D

        self.app = mkQApp()
        self.model = load_model(Path(__file__).resolve().parents[1] / "config/models/example/model.yaml")
        self.scene = Scene3D(None, None, self.model, 1.2)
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
        bounds = self.scene._vehicle.opts["meshdata"].vertexes()
        center = (bounds.max(axis=0) + bounds.min(axis=0)) / 2
        self.assertAlmostEqual(center[0], self.model.collision_box.offset_x, places=6)
        self.assertAlmostEqual(center[1], self.model.collision_box.offset_y, places=6)
        self.assertAlmostEqual(bounds[:, 2].max() - bounds[:, 2].min(), 1.2, places=6)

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
        dashboard = TelemetryDashboard(Mock(), history, model=self.model, view_mode="3D")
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
