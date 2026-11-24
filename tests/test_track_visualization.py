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

import run_gui
from communication.messages import CommandSample, TelemetrySample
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

    def test_launcher_loads_configured_track_once_and_ignores_speed_selection(self):
        config = self.directory / "config.json"
        config.write_text(json.dumps({
            "scenario": {"track_file": self.track_path.name, "speed_profile": "not-needed-by-gui"},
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
        loader.assert_called_once_with(self.track_path)
        np.testing.assert_array_equal(dashboard.call_args.kwargs["track"].x, [400, 500, 600])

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
        config = self.directory / "config.json"
        config.write_text(json.dumps({"scenario": {"track_file": "broken.json"}}), encoding="utf-8")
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
            from PySide6.QtWidgets import QApplication
            from visualization.dashboard import TelemetryDashboard

            app = QApplication.instance() or QApplication([])
        track = load_track(self.track_path)
        subscriber = Mock()
        window = TelemetryDashboard(subscriber, TelemetryBuffer(capacity=2), track=track)
        window._timer.stop()
        self.addCleanup(window.close)
        window.show()
        app.processEvents()

        view = window._pose_plot.getViewBox()
        items = {item.name(): item for item in window._pose_plot.listDataItems()}
        static = {
            "Left boundary": (track.x_left, track.y_left),
            "Right boundary": (track.x_right, track.y_right),
            "Reference": (track.x, track.y),
            "Reference start": (track.x[:1], track.y[:1]),
        }
        self.assertEqual(window._status.text(), "Waiting for telemetry")
        self.assertIsNone(window._marker.getData()[0])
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

        def publish(time, x, y):
            subscriber.receive_sample.side_effect = [
                TelemetrySample(time, 10, 20, 2, (1, 2, 3, 4), position_x=x, position_y=y, yaw=pi / 2,
                                applied_command=CommandSample(0.6, 0.1, 0.2)),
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
            self.assertEqual(window._driver_inputs._throttle[0].value(), 60)
            np.testing.assert_allclose([axis[0] for axis in window._marker.getData()], [410, 802.3])

            window._follow_button.click()
            self.assertAlmostEqual(view.viewRect().width(), 100, delta=1)
            self.assertAlmostEqual(view.viewRect().center().x(), 410)
            view.scaleBy((0.5, 0.5))
            zoomed = view.viewRect()
            publish(2, 420, 805)
            publish(3, 430, 810)
            self.assertAlmostEqual(view.viewRect().width(), zoomed.width())
            self.assertAlmostEqual(view.viewRect().center().x(), 430)
            self.assertAlmostEqual(view.viewRect().center().y(), 810)
            np.testing.assert_array_equal(window._trajectory.getData(), ([420, 430], [805, 810]))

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
