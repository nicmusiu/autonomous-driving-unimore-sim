"""OpenGL track and vehicle view driven by the dashboard's telemetry refresh."""

from math import atan2, degrees, remainder

import numpy as np
from PySide6.QtGui import QMatrix4x4, QVector3D
from pyqtgraph import glColor
from pyqtgraph.opengl import GLLinePlotItem, GLMeshItem, GLViewWidget

from communication.messages import POSE_HEIGHT, POSE_ROTATION
from .dynamics import valid

_BOX_EDGES = (0, 1, 1, 2, 2, 3, 3, 0, 4, 5, 5, 6, 6, 7, 7, 4, 0, 4, 1, 5, 2, 6, 3, 7)
_BOX_FACES = (
    (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
    (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7),
)


def _box_vertices(corners, bottom, top):
    return np.asarray([(x, y, z) for z in (bottom, top) for x, y in corners], dtype=np.float32)


class Scene3D(GLViewWidget):
    def __init__(self, track, walls, model, vehicle_height):
        super().__init__()
        self.setBackgroundColor("#151e2b")
        self._overview_center = QVector3D()
        self._overview_distance = 35
        if track is not None:
            for x, y, color in (
                (track.x_left, track.y_left, (0.72, 0.77, 0.83, 1)),
                (track.x_right, track.y_right, (0.72, 0.77, 0.83, 1)),
                (track.x, track.y, (0.45, 0.84, 0.64, 1)),
            ):
                self.addItem(GLLinePlotItem(pos=np.column_stack((x, y, np.zeros_like(x))), color=color))
            left = min(track.x.min(), track.x_left.min(), track.x_right.min())
            right = max(track.x.max(), track.x_left.max(), track.x_right.max())
            bottom = min(track.y.min(), track.y_left.min(), track.y_right.min())
            top = max(track.y.max(), track.y_left.max(), track.y_right.max())
            self._overview_center = QVector3D((left + right) / 2, (bottom + top) / 2, 0)
            self._overview_distance = max(right - left, top - bottom, 10) * 1.8
        if walls is not None:
            vertices = np.concatenate([_box_vertices(box, 0, 1)[list(_BOX_EDGES)] for box in walls.polygons])
            self.addItem(GLLinePlotItem(pos=vertices, mode="lines", color=(0.52, 0.54, 0.57, 1)))
        self._trajectory = GLLinePlotItem(pos=np.empty((0, 3), dtype=np.float32), mode="lines",
                                          color=glColor("#63c9f1"), width=2, antialias=True)
        self.addItem(self._trajectory)

        box = model.collision_box if model is not None else None
        if box is not None:
            length, width, dx, dy = box.length, box.width, box.offset_x, box.offset_y
        elif model is not None:
            length = model.geometry.wheelbase
            width = (model.geometry.front_track + model.geometry.rear_track) / 2
            points = model.reference_points
            dx, dy = ((points.front_axle[i] + points.rear_axle[i]) / 2 - points.center_of_mass[i]
                      for i in (0, 1))
        else:
            length, width, dx, dy = 3.115, 1.65, 0.0, 0.0
        bottom = (model.reference_points.chassis_origin[2] - model.reference_points.center_of_mass[2]
                  if model is not None else -vehicle_height / 2)
        corners = [(dx + length / 2, dy + width / 2), (dx - length / 2, dy + width / 2),
                   (dx - length / 2, dy - width / 2), (dx + length / 2, dy - width / 2)]
        colors = np.tile((0.93, 0.42, 0.15, 1), (len(_BOX_FACES), 1))
        colors[-2:] = (0.99, 0.78, 0.35, 1)  # Body +X face
        self._vehicle = GLMeshItem(
            vertexes=_box_vertices(corners, bottom, bottom + vehicle_height),
            faces=np.asarray(_BOX_FACES), faceColors=colors, smooth=False,
            drawEdges=True, edgeColor=(0.25, 0.14, 0.08, 1),
        )
        self.addItem(self._vehicle)
        self._vehicle.hide()
        self._camera_mode = "overview"
        self.set_camera("overview")

    def set_camera(self, mode):
        previous = self._camera_mode
        self._camera_mode = mode
        self._last_center = None
        self._last_heading = None
        if mode == "overview":
            self.setCameraPosition(pos=self._overview_center, distance=self._overview_distance,
                                   elevation=55, azimuth=-45)
        elif previous == "overview":
            self.setCameraPosition(distance=22)

    def set_trajectory(self, points, connect):
        segments = np.stack((points[:-1][connect], points[1:][connect]), axis=1)
        self._trajectory.setData(pos=segments.reshape(-1, 3))

    def place_vehicle(self, sample):
        signals = sample.additional_signals or {}
        position = (sample.position_x, sample.position_y, signals.get(POSE_HEIGHT))
        rotation = tuple(signals.get(key) for key in POSE_ROTATION)
        if not valid(*position, *rotation):
            self._vehicle.hide()
            return False
        x, y, z = position
        self._vehicle.setTransform(QMatrix4x4(
            *rotation[:3], x, *rotation[3:6], y, *rotation[6:], z, 0, 0, 0, 1,
        ))
        self._vehicle.show()
        if self._camera_mode == "follow":
            center = QVector3D(x, y, z)
            target = center if self._last_center is None else self.opts["center"] + center - self._last_center
            self.setCameraPosition(pos=target)
            self._last_center = center
        elif self._camera_mode == "ego":
            heading = degrees(atan2(rotation[3], rotation[0]))
            if self._last_heading is None:
                azimuth = heading + 180
            else:
                # Retain mouse orbit by applying only the change in vehicle heading.
                turn = remainder(heading - self._last_heading, 360)
                azimuth = remainder(self.opts["azimuth"] + turn, 360)
            self.setCameraPosition(pos=QVector3D(x, y, z), azimuth=azimuth)
            self._last_heading = heading
        return True
