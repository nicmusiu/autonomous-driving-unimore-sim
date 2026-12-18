from math import degrees
import re
from time import monotonic

import numpy as np
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (
    QCheckBox, QFrame, QGridLayout, QHBoxLayout, QLabel, QPushButton, QRadioButton, QVBoxLayout, QWidget,
)

from collision_engine import RectangleBody
from communication.messages import POSE_HEIGHT
from communication.runtime_control import (
    FMU_WAITING, OPPONENTS_ENABLED, RESET_ATTEMPT, RESET_FAILED, opponent_pose_keys,
)
from communication.telemetry_subscriber import TelemetrySubscriber
from models import ModelData
from scenarios import TrackData
from scenarios.collision_walls import CollisionWalls, WallGeometry
from .driver_inputs import DriverInputs
from .dynamics import acceleration_g, engine_rpm, speed_kmh, valid
from .telemetry_buffer import TelemetryBuffer, TelemetryStatus
from .scene_2d import Scene2D


_OPPONENT_X_KEY = re.compile(r"opponents\.([0-9]+)\.x")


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
        walls: WallGeometry | CollisionWalls | None = None, show_collision_box: bool = False,
        view_mode: str = "2D", vehicle_height: float = 1.1, mesh_path=None,
        mesh_wheelbase=None, mesh_front_axle_x=None, mesh_ground_offset=None,
        audio=None, audio_enabled=False,
        opponent_control=None, road=None, road_color="standard", road_spacing=(0.60, 0.10),
        mesh_com_z=None, residual_scales=(1.5, 0.40), residual_range_mm=30.0, road_wireframe=False,
    ):
        super().__init__()
        self._subscriber = subscriber
        self._history = history
        self._last_status = None
        self._opponent_control = opponent_control
        self._opponent_request = None
        self._opponent_request_sent = False
        self._reset_pending = None
        self._reset_sent = False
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
            QRadioButton, QCheckBox { color: #e9eef7; padding: 3px 5px; }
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
        self._audio = audio
        self._sound_checkbox = QCheckBox("Engine sound")
        self._sound_checkbox.setEnabled(audio is not None)
        self._sound_checkbox.toggled.connect(self._toggle_sound)
        self._sound_checkbox.setChecked(audio is not None and audio_enabled)
        header.addWidget(self._sound_checkbox)
        header.addWidget(self._status)
        layout.addLayout(header)

        overview = QHBoxLayout()
        layout.addLayout(overview, stretch=1)
        position = QVBoxLayout()
        overview.addLayout(position, stretch=4)
        position.addWidget(self._section("Vehicle Position"))
        self._add_camera_controls(position)
        self._opponent_checkbox = QCheckBox("Enable opponents")
        self._opponent_checkbox.setEnabled(False)
        self._opponent_checkbox.clicked.connect(self._request_opponents)
        reset_controls = QHBoxLayout()
        self._reset_position_button = QPushButton("Reset position")
        self._reset_position_button.clicked.connect(self._request_position_reset)
        self._reset_position_button.hide()
        self._reset_position_status = QLabel()
        reset_controls.addWidget(self._reset_position_button)
        reset_controls.addWidget(self._reset_position_status)
        reset_controls.addStretch()
        position.addLayout(reset_controls)
        position.addWidget(self._opponent_checkbox)
        self._opponent_checkbox.hide()
        box = model.collision_box if model is not None else None
        corners = (RectangleBody((0, 0), box.length, box.width,
                                 center_offset=(box.offset_x, box.offset_y)).corners()
                   if box is not None else ())
        self._is_3d = view_mode == "3D"
        if self._is_3d:
            from .scene_3d import Scene3D

            self._scene = Scene3D(
                track, walls, model, vehicle_height, show_collision_box=show_collision_box,
                mesh_path=mesh_path, mesh_wheelbase=mesh_wheelbase,
                mesh_front_axle_x=mesh_front_axle_x, mesh_ground_offset=mesh_ground_offset,
                opponent_corners=corners, road=road, road_color=road_color, road_wireframe=road_wireframe,
                road_spacing=road_spacing, mesh_com_z=mesh_com_z,
                residual_scales=residual_scales, residual_range_mm=residual_range_mm,
            )
        else:
            self._scene = Scene2D(track, walls, model, show_collision_box=show_collision_box,
                                  opponent_corners=corners)
        position.addWidget(self._scene, stretch=1)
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

    def _reset_track_view(self):
        self._set_camera("overview")

    def _set_camera(self, mode):
        {"overview": self._overview_button, "follow": self._follow_button,
         "ego": self._ego_button}[mode].setChecked(True)
        latest = self._history.latest
        if self._is_3d:
            self._scene.set_camera(mode)
            if latest is not None:
                self._scene.place_vehicle(latest)
        else:
            self._scene.set_camera(mode, latest)
            if latest is not None:
                self._draw_opponents(latest)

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

    def _request_position_reset(self):
        signals = self._history.latest.additional_signals or {}
        self._reset_pending = signals[RESET_ATTEMPT]
        self._reset_sent = False
        self._update_position_reset(signals)
        self._send_position_reset()

    def _send_position_reset(self):
        if self._reset_pending is not None and not self._reset_sent:
            self._reset_sent = self._opponent_control.send_reset()

    def _update_position_reset(self, signals):
        attempt = signals.get(RESET_ATTEMPT)
        available = type(attempt) is int and self._opponent_control is not None
        if available and self._reset_pending is not None and attempt != self._reset_pending:
            self._reset_pending = None
        self._reset_position_button.setVisible(available)
        self._reset_position_button.setEnabled(available and self._reset_pending is None)
        if self._reset_pending is not None:
            message = "Reset requested"
        elif signals.get(RESET_FAILED):
            message = "Reset failed. See simulator output."
        elif signals.get(FMU_WAITING):
            message = "FMU stopped. Reset position to resume."
        else:
            message = ""
        self._reset_position_status.setText(message)
        self._reset_position_status.setVisible(bool(message))

    def _request_opponents(self, enabled):
        self._opponent_request = enabled
        self._opponent_request_sent = False
        self._opponent_checkbox.setEnabled(False)
        self._send_opponent_request()

    def _send_opponent_request(self):
        if self._opponent_request is not None and not self._opponent_request_sent:
            self._opponent_request_sent = self._opponent_control.send(self._opponent_request)

    def _draw_opponents(self, sample):
        signals = sample.additional_signals or {}
        enabled = signals.get(OPPONENTS_ENABLED)
        self._opponent_checkbox.setVisible(type(enabled) is bool)
        if enabled is self._opponent_request:
            self._opponent_request = None
        if self._opponent_request is None:
            self._opponent_checkbox.setChecked(enabled is True)
            self._opponent_checkbox.setEnabled(type(enabled) is bool and self._opponent_control is not None)
        poses = {}
        if enabled is True:
            for key in signals:
                if match := _OPPONENT_X_KEY.fullmatch(key):
                    index = match[1]
                    pose = tuple(signals.get(channel) for channel in opponent_pose_keys(index))
                    if valid(*pose):
                        poses[index] = pose
        self._scene.place_opponents(poses)

    def _toggle_sound(self, enabled):
        if self._audio is not None and not self._audio.set_enabled(enabled):
            self._sound_checkbox.setChecked(False)
            self._sound_checkbox.setEnabled(False)
            self._sound_checkbox.setToolTip("Engine sound unavailable. See dashboard log.")

    def _refresh(self):
        self._send_opponent_request()
        self._send_position_reset()
        updated = False
        for _ in range(self._MAX_SAMPLES_PER_FRAME):
            try:
                sample = self._subscriber.receive_sample(timeout_ms=0)
            except (ValueError, TypeError, OverflowError):
                continue
            if sample is None:
                break
            self._history.append(sample, monotonic())
            if self._is_3d:
                self._scene.advance_wheels(sample)
            updated = True
        if updated:
            self._draw_samples()
        self._update_status()

    def _draw_samples(self):
        samples = self._history.samples
        latest = samples[-1]
        self._speed_value.setText(f"{speed_kmh(latest.longitudinal_velocity):.1f}")
        rpm = engine_rpm(latest.engine_speed)
        self._rpm_value.setText(f"{rpm:.0f}")
        if self._audio is not None:
            self._audio.update(rpm, latest.sim_time, latest.reset_generation,
                               paused=bool((latest.additional_signals or {}).get(FMU_WAITING)))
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
        self._draw_opponents(latest)
        self._update_position_reset(latest.additional_signals or {})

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
        generations = np.fromiter((sample.reset_generation or 0 for sample in samples), dtype=int)
        continuous = (times[1:] >= times[:-1]) & (generations[1:] == generations[:-1])
        if self._is_3d:
            z_history = np.fromiter(((sample.additional_signals or {}).get(POSE_HEIGHT) for sample in samples),
                                    dtype=float)
            finite &= np.isfinite(z_history)
            self._scene.set_trajectory(np.column_stack((x, y, z_history)),
                                          continuous & finite[:-1] & finite[1:])
            if self._scene.place_vehicle(latest):
                z = latest.additional_signals[POSE_HEIGHT]
                self._pose_value.setText("     ".join((*fields, f"Z {z:.2f} m")))
            else:
                self._pose_value.setText("Waiting for 3D pose telemetry")
            return

        self._scene.set_trajectory(np.column_stack((x, y)), continuous & finite[:-1] & finite[1:])
        self._scene.place_vehicle(latest)
        self._pose_value.setText("     ".join(fields))

    def _update_status(self):
        status = self._history.status(monotonic())
        if status != self._last_status:
            self._status.setText(status.value)
            self._status.setStyleSheet(f"color: {self._STATUS_COLORS[status]}; font-weight: 600;")
            self._last_status = status

    def closeEvent(self, event):
        self._timer.stop()
        super().closeEvent(event)
