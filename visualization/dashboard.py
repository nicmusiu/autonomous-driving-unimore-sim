from math import degrees, remainder, tau
from time import monotonic

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, QTimer
from PySide6.QtGui import QPainterPath, QTransform
from PySide6.QtWidgets import (
    QFrame, QGraphicsPathItem, QGridLayout, QHBoxLayout, QLabel, QPushButton, QRadioButton, QVBoxLayout, QWidget,
)

import pyqtgraph as pg

from collision_engine import RectangleBody
from communication.messages import POSE_HEIGHT
from communication.telemetry_subscriber import TelemetrySubscriber
from models import ModelData
from scenarios import TrackData
from scenarios.collision_walls import CollisionWalls
from .driver_inputs import DriverInputs
from .dynamics import acceleration_g, engine_rpm, speed_kmh, valid
from .telemetry_buffer import TelemetryBuffer, TelemetryStatus
from .vehicle_item import VehicleItem


def _polygon_path(polygons):
    path = QPainterPath()
    path.setFillRule(Qt.FillRule.WindingFill)
    for polygon in polygons:
        path.moveTo(*polygon[0])
        for vertex in polygon[1:]:
            path.lineTo(*vertex)
        path.closeSubpath()
    return path


class TelemetryDashboard(QWidget):
    _MAX_SAMPLES_PER_FRAME = 256
    _STATUS_COLORS = {
        TelemetryStatus.WAITING: "#a8b4c6",
        TelemetryStatus.RECEIVING: "#73d5a3",
        TelemetryStatus.STALE: "#efbc78",
    }

    def __init__(
        self, subscriber: TelemetrySubscriber, history: TelemetryBuffer, *,
        refresh_rate=30.0, track: TrackData | None = None, model: ModelData | None = None,
        walls: CollisionWalls | None = None, show_collision_box: bool = False,
        view_mode: str = "2D", vehicle_height: float = 1.1, mesh_path=None,
        mesh_wheelbase=None, mesh_front_axle_x=None, mesh_ground_offset=None,
    ):
        super().__init__()
        self._subscriber = subscriber
        self._history = history
        self._last_status = None
        self.setObjectName("telemetryDashboard")
        self.setWindowTitle("Vehicle Dynamics Monitor")
        self.resize(1180, 800)
        self.setMinimumSize(780, 620)
        self.setStyleSheet("""
            QWidget#telemetryDashboard { background: #101723; }
            QLabel { color: #e9eef7; font-size: 12px; }
            QLabel#dashboardTitle { font-size: 22px; font-weight: 600; }
            QLabel#sectionTitle { font-size: 14px; font-weight: 600; }
            QFrame#metric { background: #1a2434; border-radius: 7px; }
            QLabel#metricName { color: #b3c1d4; }
            QLabel#metricValue { font-size: 17px; font-weight: 600; }
            QRadioButton { color: #e9eef7; padding: 3px 5px; }
            QRadioButton:checked { background: #273b51; border-radius: 4px; }
            QPushButton { color: #e9eef7; background: #263246; border-radius: 4px; padding: 4px 8px; }
            QPushButton:hover, QPushButton:focus { background: #3a4a63; }
        """)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 12, 16, 12)
        layout.setSpacing(8)
        header = QHBoxLayout()
        title = QLabel("Vehicle Dynamics Monitor")
        title.setObjectName("dashboardTitle")
        self._status = QLabel()
        header.addWidget(title)
        header.addStretch()
        header.addWidget(self._status)
        layout.addLayout(header)

        overview = QHBoxLayout()
        layout.addLayout(overview, stretch=1)
        position = QVBoxLayout()
        overview.addLayout(position, stretch=4)
        position.addWidget(self._section("Vehicle Position"))
        self._add_camera_controls(position)
        self._scene_3d = None
        if view_mode == "3D":
            from .scene_3d import Scene3D

            self._scene_3d = Scene3D(
                track, walls, model, vehicle_height, show_collision_box=show_collision_box,
                mesh_path=mesh_path, mesh_wheelbase=mesh_wheelbase,
                mesh_front_axle_x=mesh_front_axle_x, mesh_ground_offset=mesh_ground_offset,
            )
            position.addWidget(self._scene_3d, stretch=1)
        else:
            self._init_2d(position, track, walls, model, show_collision_box)
        self._pose_value = QLabel("X — m     Y — m     Heading —°")
        position.addWidget(self._pose_value)

        driver = QVBoxLayout()
        overview.addLayout(driver, stretch=1)
        driver.addWidget(self._section("Driver Inputs"))
        self._driver_inputs = DriverInputs()
        driver.addWidget(self._driver_inputs, stretch=1)

        layout.addWidget(self._section("Vehicle Dynamics"))
        metrics = QGridLayout()
        metrics.setSpacing(6)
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
        self._lateral_error_value = self._add_metric(metrics, 0, 4, "Lateral Error [m]")
        self._heading_error_value = self._add_metric(metrics, 1, 4, "Heading Error [deg]")
        self._lateral_error_value.setText("N/A")
        self._heading_error_value.setText("N/A")

        self._set_camera("overview" if track is not None else "follow")
        self._update_status()
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._refresh)
        self._timer.start(round(1000 / refresh_rate))

    def _init_2d(self, position, track, walls, model, show_collision_box):
        self._pose_plot = pg.PlotWidget(background="#151e2b")
        self._pose_plot.setAspectLocked(True)
        self._pose_plot.invertY(False)
        # Keep the viewport stable when panning changes tick labels.
        self._pose_plot.getAxis("left").setWidth(65)
        self._pose_plot.getAxis("bottom").setHeight(38)
        for axis in ("bottom", "left"):
            self._pose_plot.getAxis(axis).enableAutoSIPrefix(False)
            self._pose_plot.getAxis(axis).setTextPen("#b3c1d4")
        self._pose_plot.showGrid(x=True, y=True, alpha=0.25)
        self._pose_plot.setMenuEnabled(False)
        self._track_extent = None
        self._camera_mode = None
        self._world_transform = QTransform()
        self._follow_size = None
        self._follow_pending = False
        if track is not None:
            self._add_track(track)
        self._trajectory = self._pose_plot.plot(
            pen=pg.mkPen("#63c9f1", width=2), name="Vehicle path" if track is not None else None,
        )
        self._position_dot = self._pose_plot.plot(
            pen=None, symbol="o", symbolSize=5, symbolPen=None, symbolBrush="#f4b775",
            name="Vehicle CoM" if track is not None else None,
        )
        self._world_items = self._pose_plot.listDataItems()
        if walls is not None and walls.polygons:
            wall_item = QGraphicsPathItem(_polygon_path(walls.polygons))
            wall_item.setBrush(pg.mkBrush("#858991"))
            wall_item.setPen(pg.mkPen(None))
            wall_item.setZValue(-1)
            self._pose_plot.addItem(wall_item)
            self._world_items.append(wall_item)
        self._marker = VehicleItem(model)
        self._pose_plot.addItem(self._marker, ignoreBounds=True)
        self._collision_box_item = None
        if show_collision_box and model is not None and (box := model.collision_box) is not None:
            body = RectangleBody((0, 0), box.length, box.width, center_offset=(box.offset_x, box.offset_y))
            self._collision_box_item = QGraphicsPathItem(_polygon_path((body.corners(),)))
            self._collision_box_item.setPen(pg.mkPen("#ffd166", width=1.5))
            self._collision_box_item.setZValue(11)
            self._collision_box_item.hide()
            self._pose_plot.addItem(self._collision_box_item, ignoreBounds=True)
        position.addWidget(self._pose_plot, stretch=1)

    def _add_camera_controls(self, layout):
        controls = QHBoxLayout()
        self._overview_button = QRadioButton("Track Overview")
        self._follow_button = QRadioButton("Follow Vehicle")
        self._ego_button = QRadioButton("Ego-centric")
        self._reset_view_button = QPushButton("Reset View")
        for button in (self._overview_button, self._follow_button, self._ego_button):
            button.clicked.connect(self._camera_clicked)
        self._reset_view_button.clicked.connect(self._reset_track_view)
        for control in (self._overview_button, self._follow_button, self._ego_button, self._reset_view_button):
            controls.addWidget(control)
        controls.addStretch()
        layout.addLayout(controls)

    def _camera_clicked(self):
        modes = {self._overview_button: "overview", self._follow_button: "follow", self._ego_button: "ego"}
        self._set_camera(modes[self.sender()])

    def _add_track(self, track):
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
    def _reset_track_view(self):
        self._set_camera("overview")

    def _set_camera(self, mode):
        {"overview": self._overview_button, "follow": self._follow_button,
         "ego": self._ego_button}[mode].setChecked(True)
        if self._scene_3d is not None:
            self._scene_3d.set_camera(mode)
            if self._history.latest is not None:
                self._scene_3d.place_vehicle(self._history.latest)
            return
        view = self._pose_plot.getViewBox()
        if self._camera_mode in ("follow", "ego") and not view.state["autoRange"][0]:
            self._follow_size = view.viewRect().width()
        self._camera_mode = mode
        self._follow_pending = mode != "overview"
        self._pose_plot.setLabel("bottom", "Right [m]" if mode == "ego" else "Global X [m]")
        self._pose_plot.setLabel("left", "Forward [m]" if mode == "ego" else "Global Y [m]")
        self._set_world_transform(QTransform())
        self._update_camera(self._history.latest)
        if mode == "overview":
            if self._track_extent is not None:
                self._pose_plot.setRange(rect=self._track_extent, padding=0)
            else:
                view.autoRange()

    def _set_world_transform(self, transform):
        if transform != self._world_transform:
            for item in self._world_items:
                item.setTransform(transform)
            self._world_transform = transform

    def _update_camera(self, sample):
        if sample is None or not valid(sample.position_x, sample.position_y):
            self._marker.hide()
            if self._collision_box_item is not None:
                self._collision_box_item.hide()
            return
        x, y, yaw = sample.position_x, sample.position_y, sample.yaw
        if self._camera_mode == "ego" and valid(yaw):
            transform = QTransform()
            transform.rotate(90 - degrees(remainder(yaw, tau)))
            transform.translate(-x, -y)
            self._set_world_transform(transform)
        if self._camera_mode != "overview" and (self._camera_mode != "ego" or valid(yaw)):
            self._center_track_view(self._world_transform.map(QPointF(x, y)))
        if valid(yaw):
            self._marker.place(x, y, yaw, self._world_transform)
        else:
            self._marker.hide()
        if self._collision_box_item is not None:
            if valid(yaw):
                pose = QTransform()
                pose.translate(x, y)
                pose.rotate(degrees(remainder(yaw, tau)))
                self._collision_box_item.setTransform(pose * self._world_transform)
            self._collision_box_item.setVisible(valid(yaw))

    def _center_track_view(self, center):
        view = self._pose_plot.getViewBox()
        if self._follow_pending:
            width = self._follow_size or (100 if self._track_extent is not None else 32)
            visible = QRectF(0, 0, width, width * max(view.height(), 1) / max(view.width(), 1))
            self._follow_pending = False
        else:
            visible = view.viewRect()
        visible.moveCenter(center)
        view.setRange(rect=visible, padding=0)
        self._follow_size = view.viewRect().width()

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
            if self._scene_3d is not None:
                self._scene_3d.advance_wheels(sample)
            updated = True
        if updated:
            self._draw_samples()
        self._update_status()

    def _draw_samples(self):
        samples = self._history.samples
        latest = samples[-1]
        self._speed_value.setText(f"{speed_kmh(latest.longitudinal_velocity):.1f}")
        self._rpm_value.setText(f"{engine_rpm(latest.engine_speed):.0f}")
        self._gear_value.setText(str(latest.current_gear))
        self._time_value.setText(f"{latest.sim_time:.3f}")
        dynamics = (
            (latest.lateral_velocity, float), (latest.yaw_rate, degrees),
            (latest.longitudinal_acceleration, acceleration_g), (latest.lateral_acceleration, acceleration_g),
        )
        for label, (value, convert) in zip(self._dynamics_values, dynamics, strict=True):
            label.setText(f"{convert(value):.2f}" if valid(value) else "—")
        lateral, heading = latest.lateral_error, latest.heading_error
        self._lateral_error_value.setText(f"{lateral:+.2f}" if valid(lateral) else "N/A")
        self._heading_error_value.setText(f"{degrees(heading):+.2f}" if valid(heading) else "N/A")
        self._driver_inputs.set_command(latest.applied_command)
        self._draw_pose(samples)

    def _draw_pose(self, samples):
        latest = samples[-1]
        position_x, position_y, yaw = latest.position_x, latest.position_y, latest.yaw
        fields = (
            f"X {position_x:.2f} m" if valid(position_x) else "X — m",
            f"Y {position_y:.2f} m" if valid(position_y) else "Y — m",
            f"Heading {degrees(yaw):+.1f}°" if valid(yaw) else "Heading —°",
        )
        times = np.fromiter((sample.sim_time for sample in samples), dtype=float)
        x = np.fromiter((sample.position_x for sample in samples), dtype=float)
        y = np.fromiter((sample.position_y for sample in samples), dtype=float)
        finite = np.isfinite(x) & np.isfinite(y)
        # A reset or a missing position breaks the line in either viewport.
        continuous = times[1:] >= times[:-1]
        if self._scene_3d is not None:
            z_history = np.fromiter(((sample.additional_signals or {}).get(POSE_HEIGHT) for sample in samples),
                                    dtype=float)
            finite &= np.isfinite(z_history)
            self._scene_3d.set_trajectory(np.column_stack((x, y, z_history)),
                                          continuous & finite[:-1] & finite[1:])
            if self._scene_3d.place_vehicle(latest):
                z = latest.additional_signals[POSE_HEIGHT]
                self._pose_value.setText("     ".join((*fields, f"Z {z:.2f} m")))
            else:
                self._pose_value.setText("Waiting for 3D pose telemetry")
            return

        pose_connect = np.append(continuous & finite[:-1] & finite[1:], False)
        self._trajectory.setData(x, y, connect=pose_connect)

        self._pose_value.setText("     ".join(fields))
        if valid(position_x, position_y):
            self._position_dot.setData([position_x], [position_y])
        else:
            self._position_dot.clear()
        self._update_camera(latest)

    def _update_status(self):
        status = self._history.status(monotonic())
        if status != self._last_status:
            self._status.setText(status.value)
            self._status.setStyleSheet(f"color: {self._STATUS_COLORS[status]}; font-weight: 600;")
            self._last_status = status

    def closeEvent(self, event):
        self._timer.stop()
        super().closeEvent(event)
