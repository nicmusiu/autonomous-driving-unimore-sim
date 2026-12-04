from importlib.resources import files
from math import degrees, remainder, tau

from PySide6.QtCore import QByteArray, QRectF
from PySide6.QtGui import QTransform
from PySide6.QtSvg import QSvgRenderer
from PySide6.QtWidgets import QGraphicsItem

from models import ModelData


class VehicleItem(QGraphicsItem):
    """Vector car positioned at its model CoM in the plot's metric XY frame."""

    def __init__(self, model: ModelData | None):
        super().__init__()
        asset = files("visualization").joinpath("assets", "eav24_v2.svg")
        self._svg = QSvgRenderer(QByteArray(asset.read_bytes()))
        self._bounds = QRectF(self._svg.viewBox())
        geometry = model.geometry if model else None
        front = model.reference_points.front_axle if model else (0, 0, 0)
        com = model.reference_points.center_of_mass if model else (-1.3, 0, 0)
        # EAV24 axle centers are at x=122.5/484.5, with a mean track span of 177.5 pixels.
        # Without a model, use nominal dimensions for the illustrative car.
        sx = (geometry.wheelbase if geometry else 3.115) / 362.0
        sy = ((geometry.front_track + geometry.rear_track) / 2 if geometry else 1.65) / 177.5
        self._drawing = QTransform()
        self._drawing.translate((front[0] - com[0]) - 484.5 * sx, (front[1] - com[1]) + 115.0 * sy)
        self._drawing.scale(sx, -sy)
        self.setZValue(10)
        self.hide()

    def boundingRect(self):
        return self._bounds

    def paint(self, painter, option, widget=None):
        self._svg.render(painter, self._bounds)

    def place(self, x, y, yaw, camera):
        pose = QTransform()
        pose.translate(x, y)
        pose.rotate(degrees(remainder(yaw, tau)))
        self.setTransform(self._drawing * pose * camera)
        self.show()
