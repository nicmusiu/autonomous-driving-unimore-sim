from csv import DictReader
from math import isclose, pi
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np

from communication.messages import decode_telemetry, encode_state
from controllers import VehicleCommand
from scenarios.projection import TrackProjection, project_to_track
from scenarios.track import TrackData
from simulator.csv_logging import load_logging_config
from simulator.vehicle_run import run_vehicle, state_variables


def make_track(points):
    x, y = np.asarray(points, dtype=float).T
    return TrackData(x, y, x, y, x, y)


class ProjectionTests(TestCase):
    def test_straight_segment_interior_and_signed_errors(self):
        track = make_track([(0, 0), (20, 0)])
        for sign in (-1, 1):
            result = project_to_track(track, 4, sign * 3, sign * 0.2)
            self.assertEqual((result.s, result.lateral_error), (4, sign * 3))
            self.assertAlmostEqual(result.heading_error, sign * 0.2)
        self.assertEqual(project_to_track(track, 22, 3, 0).s, 20)

    def test_closest_segment_and_cumulative_arc_length_on_a_bend(self):
        track = make_track([(0, 0), (10, 0), (10, 12)])
        result = project_to_track(track, 9, 5, 0)
        self.assertEqual((result.s, result.lateral_error, result.heading_error), (15, 1, -pi / 2))

    def test_closed_seam_duplicates_and_wrapping(self):
        project = TrackProjection(make_track([(0, 0), (2, 0), (2, 0), (2, 2), (0, 2), (0, 0)]))
        self.assertEqual(project(-1, 0.5, -pi / 2).s, 7.5)
        self.assertEqual(project(0, 0, 0).s, 0)
        self.assertAlmostEqual(project(1, -0.2, 2 * pi - 0.1).heading_error, -0.1)
        self.assertEqual(project(1, 0, pi).heading_error, -pi)
        with self.assertRaisesRegex(ValueError, "nonzero-length"):
            TrackProjection(make_track([(0, 0), (0, 0)]))

    def test_tracking_grid_csv_telemetry_and_headless_integration(self):
        track = make_track([(0, 0), (20, 0)])
        samples = []
        for publish in (False, True):
            with self.subTest(publish=publish), TemporaryDirectory() as directory:
                fmu = Mock()
                fmu.step.return_value = 0.1

                def read(names):
                    index = fmu.step.call_count
                    values = {
                        state_variables["position_x"]: index,
                        state_variables["position_y"]: -2,
                        state_variables["yaw_matrix"][0]: 1,
                        state_variables["yaw_matrix"][1]: 0,
                    }
                    return {name: values.get(name, 0) for name in names}

                fmu.get_outputs.side_effect = read
                controller = Mock()
                controller.compute.return_value = VehicleCommand(0.5, 0, 0)
                projection = Mock(wraps=TrackProjection(track))
                path = Path(directory) / "tracking.csv"
                settings = path.with_suffix(".yaml")
                settings.write_text("sample_period: 0.002\n", encoding="utf-8")
                with patch("simulator.vehicle_run.FMUWrapper", return_value=fmu):
                    run_vehicle(
                        controller, path, archive="unused.fmu", duration=0.006, fmu_step=0.001,
                        controller_period=0.003, logging=load_logging_config(settings, 0.001),
                        tracking_projection=projection,
                        telemetry_callback=samples.append if publish else None,
                    )
                self.assertEqual([call.args for call in projection.call_args_list],
                                 [(0, -2, 0), (2, -2, 0), (4, -2, 0), (6, -2, 0)])
                self.assertEqual(fmu.step.call_count, 6)
                self.assertTrue(all(call.args[1].lateral_error is None
                                    for call in controller.compute.call_args_list))
                with path.open() as stream:
                    rows = list(DictReader(stream))
                self.assertEqual(len(rows), 4)
                for index, row in zip((0, 2, 4, 6), rows, strict=True):
                    self.assertTrue(isclose(float(row["t [s]"]), index * 0.001))
                    self.assertEqual(float(row["x [m]"]), index)
                    self.assertEqual(float(row["s [m]"]), index)
                    self.assertEqual(float(row["ey [m]"]), -2)
                    self.assertEqual(float(row["epsi [rad]"]), 0)
                    self.assertEqual(float(row["throttle [1]"]), 0.5)
                    self.assertEqual(row["tat [ms]"], "0.1" if index else "")
        self.assertEqual(len(samples), 4)
        decoded = decode_telemetry(encode_state(samples[-1]))
        self.assertEqual((decoded.sim_time, decoded.tracking_s, decoded.lateral_error, decoded.heading_error),
                         (0.006, 6, -2, 0))
