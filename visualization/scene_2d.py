"""2D track, vehicle and camera driven by dashboard telemetry."""

from math import degrees, remainder, tau

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QPainterPath, QTransform
from PySide6.QtWidgets import QGraphicsPathItem
import pyqtgraph as pg

from .dynamics import valid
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


class Scene2D(pg.PlotWidget):
    def __init__(self, track, walls, model, *, show_collision_box=False, opponent_corners=()):
        super().__init__(background="#151e2b")
        self._opponent_items = {}
        self._opponent_path = _polygon_path((opponent_corners,)) if opponent_corners else None
        self.setAspectLocked(True)
        self.invertY(False)
        # Keep the viewport stable when panning changes tick labels.
        self.getAxis("left").setWidth(65)
        self.getAxis("bottom").setHeight(38)
        for axis in ("bottom", "left"):
            self.getAxis(axis).enableAutoSIPrefix(False)
            self.getAxis(axis).setTextPen("#b3c1d4")
        self.showGrid(x=True, y=True, alpha=0.25)
        self.setMenuEnabled(False)
        self._track_extent = None
        self._camera_mode = None
        self._world_transform = QTransform()
        self._follow_size = None
        self._follow_pending = False
        if track is not None:
            self._add_track(track)
        self._trajectory = self.plot(
            pen=pg.mkPen("#63c9f1", width=2), name="Vehicle path" if track is not None else None,
        )
        self._position_dot = self.plot(
            pen=None, symbol="o", symbolSize=5, symbolPen=None, symbolBrush="#f4b775",
            name="Vehicle CoM" if track is not None else None,
        )
        self._world_items = self.listDataItems()
        if walls is not None and walls.polygons:
            wall_item = QGraphicsPathItem(_polygon_path(walls.polygons))
            wall_item.setBrush(pg.mkBrush("#858991"))
            wall_item.setPen(pg.mkPen(None))
            wall_item.setZValue(-1)
            self.addItem(wall_item)
            self._world_items.append(wall_item)
        self._marker = VehicleItem(model)
        self.addItem(self._marker, ignoreBounds=True)
        self._collision_box_item = None
        if show_collision_box and opponent_corners:
            self._collision_box_item = QGraphicsPathItem(_polygon_path((opponent_corners,)))
            self._collision_box_item.setPen(pg.mkPen("#ffd166", width=1.5))
            self._collision_box_item.setZValue(11)
            self._collision_box_item.hide()
            self.addItem(self._collision_box_item, ignoreBounds=True)


    def _add_track(self, track):
        self.addLegend(colCount=2, labelTextSize="8pt", brush="#151e2b")
        boundary_pen = pg.mkPen("#bbc4d1", width=1.5)
        self.plot(track.x_left, track.y_left, name="Left boundary", pen=boundary_pen)
        self.plot(track.x_right, track.y_right, name="Right boundary", pen=boundary_pen)
        self.plot(
            track.x, track.y, name="Reference",
            pen=pg.mkPen("#73d5a3", width=2, style=Qt.PenStyle.DashLine),
        )
        self.plot(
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

    def set_camera(self, mode, sample=None):
        view = self.getViewBox()
        if self._camera_mode in ("follow", "ego") and not view.state["autoRange"][0]:
            self._follow_size = view.viewRect().width()
        self._camera_mode = mode
        self._follow_pending = mode != "overview"
        self.setLabel("bottom", "Right [m]" if mode == "ego" else "Global X [m]")
        self.setLabel("left", "Forward [m]" if mode == "ego" else "Global Y [m]")
        self._set_world_transform(QTransform())
        self.place_vehicle(sample)
        if mode == "overview":
            if self._track_extent is not None:
                self.setRange(rect=self._track_extent, padding=0)
            else:
                view.autoRange()

    def _set_world_transform(self, transform):
        if transform != self._world_transform:
            for item in self._world_items:
                item.setTransform(transform)
            self._world_transform = transform

    def place_vehicle(self, sample):
        if sample is not None and valid(sample.position_x, sample.position_y):
            self._position_dot.setData([sample.position_x], [sample.position_y])
        else:
            self._position_dot.clear()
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
        view = self.getViewBox()
        if self._follow_pending:
            width = self._follow_size or (100 if self._track_extent is not None else 32)
            visible = QRectF(0, 0, width, width * max(view.height(), 1) / max(view.width(), 1))
            self._follow_pending = False
        else:
            visible = view.viewRect()
        visible.moveCenter(center)
        view.setRange(rect=visible, padding=0)
        self._follow_size = view.viewRect().width()

    def place_opponents(self, poses):
        if self._opponent_path is None:
            return
        for index, (x, y, yaw) in poses.items():
            item = self._opponent_items.get(index)
            if item is None:
                item = QGraphicsPathItem(self._opponent_path)
                item.setPen(pg.mkPen("#af99f1", width=1.5))
                item.setBrush(pg.mkBrush("#52437a"))
                item.setZValue(9)
                self.addItem(item, ignoreBounds=True)
                self._opponent_items[index] = item
            transform = QTransform()
            transform.translate(x, y)
            transform.rotate(degrees(yaw))
            item.setTransform(transform * self._world_transform)
            item.show()
        for index in self._opponent_items.keys() - poses.keys():
            self._opponent_items[index].hide()

    def set_trajectory(self, points, connect):
        self._trajectory.setData(*points.T, connect=np.append(connect, False))
