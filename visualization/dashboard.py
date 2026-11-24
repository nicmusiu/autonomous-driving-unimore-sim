from math import degrees
from time import monotonic

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, QTimer
from PySide6.QtWidgets import (
    QFrame, QGridLayout, QHBoxLayout, QLabel, QPushButton, QRadioButton, QVBoxLayout, QWidget,
)

import pyqtgraph as pg

from communication.telemetry_subscriber import TelemetrySubscriber
from scenarios import TrackData
from .driver_inputs import DriverInputs
from .dynamics import acceleration_g, engine_rpm, speed_kmh, valid, vehicle_outline
from .telemetry_buffer import TelemetryBuffer, TelemetryStatus


class TelemetryDashboard(QWidget):
    _MAX_SAMPLES_PER_FRAME = 256
    _STATUS_COLORS = {
        TelemetryStatus.WAITING: "#a8b4c6",
        TelemetryStatus.RECEIVING: "#73d5a3",
        TelemetryStatus.STALE: "#efbc78",
    }

    def __init__(
        self, subscriber: TelemetrySubscriber, history: TelemetryBuffer, *,
        refresh_rate=30.0, track: TrackData | None = None,
    ):
        super().__init__()
        self._subscriber = subscriber
        self._history = history
        self._last_status = None
        self.setObjectName("telemetryDashboard")
        self.setWindowTitle("Vehicle Dynamics Monitor")
        self.resize(1120, 900)
        self.setMinimumSize(780, 735)
        self.setStyleSheet("""
            QWidget#telemetryDashboard { background: #101723; }
            QLabel { color: #e9eef7; }
            QLabel#dashboardTitle { font-size: 22px; font-weight: 600; }
            QLabel#sectionTitle { font-size: 16px; font-weight: 600; }
            QFrame#metric { background: #1a2434; border-radius: 7px; }
            QLabel#metricName { color: #b3c1d4; }
            QLabel#metricValue { font-size: 19px; font-weight: 600; }
            QRadioButton { color: #e9eef7; }
            QPushButton { color: #e9eef7; background: #263246; border-radius: 4px; padding: 4px 8px; }
            QPushButton:hover, QPushButton:focus { background: #3a4a63; }
        """)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 18, 20, 20)
        layout.setSpacing(12)
        header = QHBoxLayout()
        title = QLabel("Vehicle Dynamics Monitor")
        title.setObjectName("dashboardTitle")
        self._status = QLabel()
        header.addWidget(title)
        header.addStretch()
        header.addWidget(self._status)
        layout.addLayout(header)

        overview = QHBoxLayout()
        layout.addLayout(overview, stretch=3)
        position = QVBoxLayout()
        overview.addLayout(position, stretch=2)
        position.addWidget(self._section("Vehicle Position"))
        self._pose_plot = pg.PlotWidget(background="#151e2b")
        self._pose_plot.setAspectLocked(True)
        self._pose_plot.invertY(False)
        if track is None:
            self._pose_plot.setLabel("bottom", "Global X", units="m")
            self._pose_plot.setLabel("left", "Global Y", units="m")
        else:
            self._pose_plot.setLabel("bottom", "X [m]")
            self._pose_plot.setLabel("left", "Y [m]")
            # Keep the viewport size stable when panning changes the tick labels.
            self._pose_plot.getAxis("left").setWidth(64)
            self._pose_plot.getAxis("bottom").setHeight(22)
        for axis in ("bottom", "left"):
            self._pose_plot.getAxis(axis).enableAutoSIPrefix(False)
            self._pose_plot.getAxis(axis).setTextPen("#b3c1d4")
        self._pose_plot.showGrid(x=True, y=True, alpha=0.25)
        self._pose_plot.setMouseEnabled(x=track is not None, y=track is not None)
        self._pose_plot.setMenuEnabled(False)
        self._track_extent = None
        self._follow_pending = False
        if track is not None:
            self._add_track(position, track)
        self._trajectory = self._pose_plot.plot(
            pen=pg.mkPen("#63c9f1", width=2), name="Vehicle path" if track is not None else None,
        )
        self._marker = self._pose_plot.plot(
            pen=pg.mkPen("#f4b775", width=3), name="Vehicle" if track is not None else None,
        )
        self._position_dot = self._pose_plot.plot(
            pen=None, symbol="o", symbolSize=5, symbolPen=None, symbolBrush="#f4b775",
        )
        self._follow_center = None
        position.addWidget(self._pose_plot, stretch=1)
        self._pose_value = QLabel("X — m     Y — m     Heading —°")
        position.addWidget(self._pose_value)

        driver = QVBoxLayout()
        overview.addLayout(driver, stretch=1)
        driver.addWidget(self._section("Driver Inputs"))
        self._driver_inputs = DriverInputs()
        driver.addWidget(self._driver_inputs, stretch=1)

        layout.addWidget(self._section("Vehicle Dynamics"))
        metrics = QGridLayout()
        metrics.setSpacing(8)
        layout.addLayout(metrics)
        self._speed_value = self._add_metric(metrics, 0, 0, "Vehicle speed [km/h]")
        self._rpm_value = self._add_metric(metrics, 0, 1, "Engine speed [RPM]")
        self._gear_value = self._add_metric(metrics, 0, 2, "Current gear")
        self._time_value = self._add_metric(metrics, 0, 3, "Simulation time [s]")
        self._dynamics_values = [
            self._add_metric(metrics, 1, index, name)
            for index, name in enumerate(("Lateral velocity [m/s]", "Yaw rate [deg/s]",
                                          "Longitudinal accel. [g]", "Lateral accel. [g]"))
        ]
        self._wheel_values = [
            self._add_metric(metrics, 2, index, f"Wheel {index + 1} [rad/s]")
            for index in range(4)
        ]

        plots = QHBoxLayout()
        plots.setSpacing(12)
        layout.addLayout(plots, stretch=2)
        speed_plot, self._speed_curve = self._make_plot("Vehicle speed", "km/h", "#63c9f1")
        rpm_plot, self._rpm_curve = self._make_plot("Engine speed", "RPM", "#f4b775")
        rpm_plot.setXLink(speed_plot)
        plots.addWidget(speed_plot)
        plots.addWidget(rpm_plot)

        self._update_status()
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._refresh)
        self._timer.start(round(1000 / refresh_rate))

    def _add_track(self, layout, track):
        controls = QHBoxLayout()
        self._overview_button = QRadioButton("Track Overview")
        self._follow_button = QRadioButton("Follow Vehicle")
        self._reset_view_button = QPushButton("Reset View")
        self._overview_button.clicked.connect(self._reset_track_view)
        self._follow_button.toggled.connect(self._start_follow)
        self._reset_view_button.clicked.connect(self._reset_track_view)
        for control in (self._overview_button, self._follow_button, self._reset_view_button):
            controls.addWidget(control)
        controls.addStretch()
        layout.addLayout(controls)

        self._pose_plot.addLegend(colCount=2, labelTextSize="8pt", brush="#151e2b")
        boundary_pen = pg.mkPen("#bbc4d1", width=1.5)
        self._pose_plot.plot(track.x_left, track.y_left, name="Left boundary", pen=boundary_pen)
        self._pose_plot.plot(track.x_right, track.y_right, name="Right boundary", pen=boundary_pen)
        self._pose_plot.plot(
            track.x, track.y, name="Reference",
            pen=pg.mkPen("#73d5a3", width=2, style=Qt.PenStyle.DashLine),
        )
        self._pose_plot.plot(
            track.x[:1], track.y[:1], name="Reference start",
            pen=None, symbol="d", symbolSize=10, symbolBrush="#e9eef7", symbolPen="#101723",
        )

        xs = track.x, track.x_left, track.x_right
        ys = track.y, track.y_left, track.y_right
        x_min, x_max = min(x.min() for x in xs), max(x.max() for x in xs)
        y_min, y_max = min(y.min() for y in ys), max(y.max() for y in ys)
        margin = 0.04 * max(x_max - x_min, y_max - y_min, 1)
        self._track_extent = QRectF(
            x_min - margin, y_min - margin, x_max - x_min + 2 * margin, y_max - y_min + 2 * margin,
        )
        self._reset_track_view()

    def _reset_track_view(self):
        self._overview_button.setChecked(True)
        self._pose_plot.setRange(rect=self._track_extent, padding=0)

    def _start_follow(self, checked):
        self._follow_pending = checked
        sample = self._history.latest
        if checked and sample is not None and valid(sample.position_x, sample.position_y):
            self._center_track_view(sample.position_x, sample.position_y)

    def _center_track_view(self, x, y):
        view = self._pose_plot.getViewBox()
        if self._follow_pending:
            height = 100 * max(view.height(), 1) / max(view.width(), 1)
            visible = QRectF(0, 0, 100, height)
            self._follow_pending = False
        else:
            visible = view.viewRect()
        visible.moveCenter(QPointF(x, y))
        view.setRange(rect=visible, padding=0)

    @staticmethod
    def _section(name):
        label = QLabel(name)
        label.setObjectName("sectionTitle")
        return label

    @staticmethod
    def _add_metric(layout, row, column, name):
        card = QFrame()
        card.setObjectName("metric")
        content = QVBoxLayout(card)
        content.setContentsMargins(12, 5, 12, 5)
        label = QLabel(name)
        label.setObjectName("metricName")
        value = QLabel("—")
        value.setObjectName("metricValue")
        content.addWidget(label)
        content.addWidget(value)
        layout.addWidget(card, row, column)
        return value

    @staticmethod
    def _make_plot(name, unit, color):
        plot = pg.PlotWidget(background="#151e2b")
        plot.setTitle(name, color="#e9eef7", size="11pt")
        plot.setLabel("bottom", "Simulation time", units="s")
        plot.setLabel("left", unit)
        for axis in ("left", "bottom"):
            plot.getAxis(axis).setTextPen("#b3c1d4")
        plot.showGrid(x=True, y=True, alpha=0.25)
        curve = plot.plot(
            pen=pg.mkPen(color, width=2),
            symbol="o",
            symbolSize=3,
            symbolPen=None,
            symbolBrush=color,
        )
        return plot, curve

    def _refresh(self):
        updated = False
        for _ in range(self._MAX_SAMPLES_PER_FRAME):
            try:
                sample = self._subscriber.receive_sample(timeout_ms=0)
            except (ValueError, TypeError, OverflowError):
                continue
            if sample is None:
                break
            self._history.append(sample, monotonic())
            updated = True
        if updated:
            self._draw_samples()
        self._update_status()

    def _draw_samples(self):
        samples = self._history.samples
        times = np.fromiter((sample.sim_time for sample in samples), dtype=float)
        speed = speed_kmh(np.fromiter((sample.longitudinal_velocity for sample in samples), dtype=float))
        rpm = engine_rpm(np.fromiter((sample.engine_speed for sample in samples), dtype=float))
        # Preserve earlier samples but break the line when simulation time resets.
        connect = np.append(times[1:] >= times[:-1], False)
        self._speed_curve.setData(times, speed, connect=connect)
        self._rpm_curve.setData(times, rpm, connect=connect)

        latest = samples[-1]
        self._speed_value.setText(f"{speed[-1]:.1f}")
        self._rpm_value.setText(f"{rpm[-1]:.0f}")
        self._gear_value.setText(str(latest.current_gear))
        self._time_value.setText(f"{latest.sim_time:.3f}")
        for label, velocity in zip(self._wheel_values, latest.wheel_angular_velocities, strict=True):
            label.setText(f"{velocity:.2f}")
        dynamics = (
            (latest.lateral_velocity, float), (latest.yaw_rate, degrees),
            (latest.longitudinal_acceleration, acceleration_g), (latest.lateral_acceleration, acceleration_g),
        )
        for label, (value, convert) in zip(self._dynamics_values, dynamics, strict=True):
            label.setText(f"{convert(value):.2f}" if valid(value) else "—")
        self._driver_inputs.set_command(latest.applied_command)
        self._draw_pose(samples, connect)

    def _draw_pose(self, samples, connect):
        x = np.fromiter((sample.position_x for sample in samples), dtype=float)
        y = np.fromiter((sample.position_y for sample in samples), dtype=float)
        finite = np.isfinite(x) & np.isfinite(y)
        pose_connect = connect & (finite & np.append(finite[1:], False))
        self._trajectory.setData(x, y, connect=pose_connect)

        latest = samples[-1]
        position_x, position_y, yaw = latest.position_x, latest.position_y, latest.yaw
        fields = (
            f"X {position_x:.2f} m" if valid(position_x) else "X — m",
            f"Y {position_y:.2f} m" if valid(position_y) else "Y — m",
            f"Heading {degrees(yaw):+.1f}°" if valid(yaw) else "Heading —°",
        )
        self._pose_value.setText("     ".join(fields))
        if valid(position_x, position_y, yaw):
            points = vehicle_outline(position_x, position_y, yaw)
            self._marker.setData(points[:, 0], points[:, 1])
        else:
            self._marker.clear()
        if valid(position_x, position_y):
            self._position_dot.setData([position_x], [position_y])
            if self._track_extent is not None:
                if self._follow_button.isChecked():
                    self._center_track_view(position_x, position_y)
            else:
                center = self._follow_center
                if center is None or abs(position_x - center[0]) > 10 or abs(position_y - center[1]) > 10:
                    self._follow_center = (position_x, position_y)
                    self._pose_plot.setRange(
                        xRange=(position_x - 16, position_x + 16),
                        yRange=(position_y - 16, position_y + 16), padding=0,
                    )
        else:
            self._position_dot.clear()

    def _update_status(self):
        status = self._history.status(monotonic())
        if status != self._last_status:
            self._status.setText(status.value)
            self._status.setStyleSheet(f"color: {self._STATUS_COLORS[status]}; font-weight: 600;")
            self._last_status = status

    def closeEvent(self, event):
        self._timer.stop()
        super().closeEvent(event)
