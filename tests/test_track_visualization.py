import json
from contextlib import ExitStack, redirect_stderr
from importlib.util import find_spec
from io import StringIO
from math import pi
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase, skipUnless
from unittest.mock import Mock, patch

import numpy as np
import yaml

import run_gui
from communication.messages import CommandSample, TelemetrySample
from models import load_model
from scenarios import load_track
from visualization.telemetry_buffer import TelemetryBuffer


class TrackVisualizationTests(TestCase):
    def setUp(self):
        self.directory = Path(self.enterContext(TemporaryDirectory()))
        self.track_path = self.directory / "synthetic.json"
        self.track_path.write_text(json.dumps({
            "X": [400, 500, 600], "Y": [800, 820, 800],
            "Xl": [395, 500, 605], "Yl": [805, 825, 805],
            "Xr": [395, 500, 605], "Yr": [795, 815, 795],
        }), encoding="utf-8")

    def test_launcher_loads_configured_track_once(self):
        model_path = Path(__file__).resolve().parents[1] / "config/models/a2rl/model.yaml"
        config = self.directory / "config.yaml"
        config.write_text(yaml.safe_dump({
            "scenario": {"track_file": self.track_path.name},
            "model": {"model_file": str(model_path)},
        }), encoding="utf-8")
        app = Mock(return_value=Mock(exec=Mock(return_value=0)))
        dashboard = Mock()
        with (
            patch("sys.argv", ["run_gui.py", "--config", str(config)]),
            patch("run_gui.load_track", wraps=load_track) as loader,
            patch("run_gui.TelemetrySubscriber"),
            patch.dict("sys.modules", {
                "PySide6": SimpleNamespace(),
                "PySide6.QtWidgets": SimpleNamespace(QApplication=app),
                "visualization.dashboard": SimpleNamespace(TelemetryDashboard=dashboard),
            }),
        ):
            self.assertEqual(run_gui.main(), 0)
        loader.assert_called_once_with(self.track_path, yaw_unit=None)
        np.testing.assert_array_equal(dashboard.call_args.kwargs["track"].x, [400, 500, 600])
        self.assertEqual(dashboard.call_args.kwargs["model"], load_model(model_path))

    def test_launcher_without_scenario_skips_track_loader(self):
        app = Mock(return_value=Mock(exec=Mock(return_value=0)))
        dashboard = Mock()
        with (
            patch("sys.argv", ["run_gui.py"]),
            patch("run_gui.load_track") as loader,
            patch("run_gui.TelemetrySubscriber"),
            patch.dict("sys.modules", {
                "PySide6": SimpleNamespace(),
                "PySide6.QtWidgets": SimpleNamespace(QApplication=app),
                "visualization.dashboard": SimpleNamespace(TelemetryDashboard=dashboard),
            }),
        ):
            self.assertEqual(run_gui.main(), 0)
        loader.assert_not_called()
        self.assertIsNone(dashboard.call_args.kwargs["track"])

    def test_invalid_track_reports_path_before_opening_subscriber(self):
        config = self.directory / "config.yaml"
        config.write_text(yaml.safe_dump({"scenario": {"track_file": "broken.json"}}), encoding="utf-8")
        (self.directory / "broken.json").write_text("{broken", encoding="utf-8")
        with (
            patch("sys.argv", ["run_gui.py", "--config", str(config)]),
            patch("run_gui.TelemetrySubscriber") as subscriber,
            redirect_stderr(StringIO()) as output,
            self.assertRaises(SystemExit) as error,
        ):
            run_gui.main()
        self.assertEqual(error.exception.code, 2)
        self.assertIn("Invalid track", output.getvalue())
        self.assertIn("broken.json", output.getvalue())
        subscriber.assert_not_called()

    @skipUnless(find_spec("PySide6") and find_spec("pyqtgraph"), "Optional GUI dependencies are unavailable")
    def test_static_geometry_modes_and_bounded_telemetry_offscreen(self):
        with patch.dict("os.environ", {"QT_QPA_PLATFORM": "offscreen"}):
            from PySide6.QtCore import QPointF
            from pyqtgraph import mkQApp
            from visualization.dashboard import TelemetryDashboard

            app = mkQApp()
        track = load_track(self.track_path)
        subscriber = Mock()
        window = TelemetryDashboard(subscriber, TelemetryBuffer(capacity=2), track=track)
        window._timer.stop()
        self.addCleanup(window.close)
        window.show()
        app.processEvents()

        view = window._scene.getViewBox()
        items = {item.name(): item for item in window._scene.listDataItems()}
        static = {
            "Left boundary": (track.x_left, track.y_left),
            "Right boundary": (track.x_right, track.y_right),
            "Reference": (track.x, track.y),
            "Reference start": (track.x[:1], track.y[:1]),
        }
        self.assertEqual(window._status.text(), "Waiting for telemetry")
        self.assertEqual(window._lateral_error_value.text(), "N/A")
        self.assertEqual(window._heading_error_value.text(), "N/A")
        self.assertFalse(window._scene._marker.isVisible())
        self.assertTrue(window._overview_button.isChecked())
        overview = view.viewRect()
        self.assertLess(overview.left(), min(track.x_left))
        self.assertGreater(overview.right(), max(track.x_right))
        self.assertLess(overview.top(), min(track.y_right))
        self.assertGreater(overview.bottom(), max(track.y_left))
        for name, expected in static.items():
            np.testing.assert_array_equal(items[name].getData(), expected)

        window.resize(960, 810)
        app.processEvents()
        origin = view.mapViewToScene(QPointF(400, 800))
        right = view.mapViewToScene(QPointF(410, 800))
        above = view.mapViewToScene(QPointF(400, 810))
        self.assertAlmostEqual(right.x() - origin.x(), origin.y() - above.y())

        def publish(time, x, y, yaw=pi / 2):
            subscriber.receive_sample.side_effect = [
                TelemetrySample(time, 10, 20, 2, (1, 2, 3, 4), position_x=x, position_y=y, yaw=yaw,
                                applied_command=CommandSample(0.6, 0.1, 0.2),
                                lateral_error=-1.25 if time == 1 else None,
                                heading_error=pi / 4 if time == 1 else None),
                None,
            ]
            with patch("visualization.dashboard.monotonic", return_value=time):
                window._refresh()

        with ExitStack() as stack:
            setters = [stack.enter_context(patch.object(items[name], "setData")) for name in static]
            view.scaleBy((0.75, 0.75))
            overview_zoom = view.viewRect()
            publish(1, 410, 800)
            self.assertEqual(view.viewRect(), overview_zoom)
            self.assertEqual(window._speed_value.text(), "36.0")
            self.assertEqual(window._gear_value.text(), "2")
            self.assertEqual(window._lateral_error_value.text(), "-1.25")
            self.assertEqual(window._heading_error_value.text(), "+45.00")
            self.assertEqual(window._driver_inputs._throttle[0].value(), 60)
            self.assertTrue(window._scene._marker.isVisible())
            self.assertAlmostEqual(window._scene._marker.mapToParent(QPointF(2.25, 0)).x(), 410)

            window._follow_button.click()
            self.assertAlmostEqual(view.viewRect().width(), 100, delta=1)
            self.assertAlmostEqual(view.viewRect().center().x(), 410)
            view.scaleBy((0.5, 0.5))
            zoomed = view.viewRect()
            publish(2, 420, 805)
            publish(3, 430, 810)
            self.assertEqual(window._lateral_error_value.text(), "N/A")
            self.assertEqual(window._heading_error_value.text(), "N/A")
            self.assertAlmostEqual(view.viewRect().width(), zoomed.width())
            self.assertAlmostEqual(view.viewRect().center().x(), 430)
            self.assertAlmostEqual(view.viewRect().center().y(), 810)
            np.testing.assert_array_equal(window._scene._trajectory.getData(), ([420, 430], [805, 810]))

            window._ego_button.click()
            self.assertAlmostEqual(view.viewRect().width(), zoomed.width())
            self.assertAlmostEqual(view.viewRect().center().x(), 0)
            self.assertAlmostEqual(view.viewRect().center().y(), 0)
            view.scaleBy((0.8, 0.8))
            ego_width = view.viewRect().width()
            publish(3.1, 430, 810, pi - 0.01)
            before_wrap = items["Reference"].mapToParent(QPointF(400, 800))
            publish(3.2, 430, 810, -pi + 0.01)
            after_wrap = items["Reference"].mapToParent(QPointF(400, 800))
            self.assertLess((after_wrap - before_wrap).manhattanLength(), 1)
            nose = window._scene._marker.mapToParent(QPointF(2.25, 0))
            self.assertAlmostEqual(nose.x(), 0)
            self.assertGreater(nose.y(), 0)
            self.assertEqual(items["Left boundary"].transform(), window._scene._trajectory.transform())
            self.assertAlmostEqual(view.viewRect().width(), ego_width)
            publish(3.3, 430, 810, None)
            self.assertFalse(window._scene._marker.isVisible())
            self.assertEqual(items["Reference"].mapToParent(QPointF(400, 800)), after_wrap)
            window._follow_button.click()
            self.assertTrue(items["Reference"].transform().isIdentity())
            self.assertAlmostEqual(view.viewRect().width(), ego_width)
            self.assertAlmostEqual(view.viewRect().center().x(), 430)

            window._reset_view_button.click()
            self.assertTrue(window._overview_button.isChecked())
            self.assertLess(view.viewRect().left(), min(track.x_left))
            self.assertGreater(view.viewRect().right(), max(track.x_right))
            subscriber.receive_sample.side_effect = None
            subscriber.receive_sample.return_value = None
            with patch("visualization.dashboard.monotonic", return_value=5):
                window._refresh()
            self.assertEqual(window._status.text(), "No recent telemetry")
            for setter in setters:
                setter.assert_not_called()
        for name, expected in static.items():
            np.testing.assert_array_equal(items[name].getData(), expected)

    @skipUnless(find_spec("PySide6") and find_spec("pyqtgraph"), "Optional GUI dependencies are unavailable")
    def test_collision_overlay_uses_engine_geometry_and_camera_transform(self):
        from math import pi
        from types import SimpleNamespace

        from pyqtgraph import mkQApp

        from collision_engine import RectangleBody
        from scenarios.collision_walls import CollisionWalls
        from visualization.dashboard import TelemetryDashboard
        from visualization.telemetry_buffer import TelemetryBuffer

        app = mkQApp()
        walls = CollisionWalls([0, 4, 4, 0], [0, 0, 4, 4])
        model = load_model(Path(__file__).resolve().parents[1] / "config/models/a2rl/model.yaml")
        window = TelemetryDashboard(Mock(), TelemetryBuffer(), model=model, walls=walls, show_collision_box=True)
        window._timer.stop()
        self.addCleanup(window.close)
        wall_item = window._scene._world_items[-1]
        vertex = wall_item.path().elementAt(0)
        self.assertEqual((vertex.x, vertex.y), walls.polygons[0][0])
        sample = SimpleNamespace(position_x=10, position_y=12, yaw=pi / 3)
        window._scene.place_vehicle(sample)
        box = model.collision_box
        body = RectangleBody((10, 12), box.length, box.width, yaw=sample.yaw,
                             center_offset=(box.offset_x, box.offset_y))
        item = window._scene._collision_box_item
        vertex = item.path().elementAt(0)
        from PySide6.QtCore import QPointF
        np.testing.assert_allclose(item.mapToParent(QPointF(vertex.x, vertex.y)).toTuple(), body.corners()[0])
        window._set_camera("ego")
        window._scene.place_vehicle(sample)
        self.assertEqual(wall_item.transform(), window._scene._world_transform)
        window._scene.place_vehicle(None)
        self.assertFalse(item.isVisible())
        app.processEvents()

    @skipUnless(find_spec("PySide6") and find_spec("pyqtgraph"), "Optional GUI dependencies are unavailable")
    def test_sprite_geometry_and_com_anchor(self):
        from PySide6.QtCore import QPointF
        from PySide6.QtGui import QImage, QTransform
        from pyqtgraph import mkQApp
        from models.model import CollisionBox, Visualization
        from visualization.vehicle_item import VehicleItem

        app = mkQApp()
        path = self.directory / "vehicle_top.png"
        image = QImage(500, 200, QImage.Format_RGBA8888)
        image.fill(0)
        image.setText("meters_per_pixel", "0.01")
        image.setText("com_x_px", "217")
        image.setText("com_y_px", "105")
        self.assertTrue(image.save(str(path)))
        model = SimpleNamespace(visualization=Visualization(sprite_path=path),
                                collision_box=CollisionBox(5, 2, .25))
        item = VehicleItem(model)
        path.unlink()
        key = item._image.cacheKey()
        camera = QTransform().translate(3, -2)
        for yaw, forward, left in ((0, (1, 0), (0, 1)), (pi / 2, (0, 1), (-1, 0)),
                                   (-pi / 2, (0, -1), (1, 0))):
            item.place(11, 23, yaw, camera)
            anchor = item.mapToParent(QPointF(217, 105))
            np.testing.assert_allclose(anchor.toTuple(), (14, 21))
            for pixel, expected in ((QPointF(317, 105), forward), (QPointF(217, 5), left)):
                np.testing.assert_allclose((item.mapToParent(pixel) - anchor).toTuple(),
                                           expected, atol=1e-12)
            self.assertEqual(item._image.cacheKey(), key)
        model.visualization = Visualization()
        fallback = VehicleItem(model)
        self.assertIsNone(fallback._image)
        self.assertEqual(fallback.boundingRect().center().toTuple(), (.25, 0))
        app.processEvents()
