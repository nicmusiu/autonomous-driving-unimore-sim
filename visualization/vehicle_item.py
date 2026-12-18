import logging
from math import degrees, isfinite, remainder, tau

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QImage, QPainter, QPolygonF, QTransform
from PySide6.QtWidgets import QGraphicsItem

from models import ModelData


def _footprint(model):
    box = model.collision_box if model else None
    if box:
        return QRectF(box.offset_x - box.length / 2, box.offset_y - box.width / 2,
                      box.length, box.width)
    if model is None:
        return QRectF(-2.25, -0.9, 4.5, 1.8)
    points = model.reference_points
    com = points.center_of_mass
    radius = model.tires.unloaded_radius
    width = max(model.geometry.front_track, model.geometry.rear_track)
    return QRectF(points.rear_axle[0] - com[0] - radius,
                  (points.front_axle[1] + points.rear_axle[1]) / 2 - com[1] - width / 2,
                  model.geometry.wheelbase + 2 * radius, width)


def _registration(image, footprint):
    # Raster rows run toward vehicle right. Chassis +Y points left.
    if image.text("meters_per_pixel"):
        scale = float(image.text("meters_per_pixel"))
        x = float(image.text("com_x_px"))
        y = float(image.text("com_y_px"))
        if not (isfinite(scale) and scale > 0 and isfinite(x) and isfinite(y)):
            raise ValueError("invalid sprite registration")
        return QTransform(scale, 0, 0, -scale, -x * scale, y * scale)
    # Plain images are assumed to be tightly cropped and centered on the footprint.
    scale = footprint.width() / image.width()
    center = footprint.center()
    return QTransform(scale, 0, 0, -scale, footprint.left(), center.y() + image.height() * scale / 2)


class VehicleItem(QGraphicsItem):
    """Map a cached, nose-right sprite into the vehicle CoM frame."""

    def __init__(self, model: ModelData | None):
        super().__init__()
        self._bounds = _footprint(model)
        self._drawing = QTransform()
        self._image = None
        path = model.visualization.sprite_path if model else None
        if path:
            image = QImage(str(path))
            try:
                if image.isNull():
                    raise ValueError("cannot decode image")
                self._drawing = _registration(image, self._bounds)
            except ValueError as error:
                logging.getLogger(__name__).warning("Ignoring vehicle sprite %s: %s", path, error)
            else:
                self._image = image.convertToFormat(QImage.Format_ARGB32_Premultiplied)
                self._bounds = QRectF(image.rect())
        if self._image is None:
            b = self._bounds
            shoulder = b.right() - b.width() * .18
            self._outline = QPolygonF([b.topLeft(), QPointF(shoulder, b.top()),
                                       QPointF(b.right(), b.center().y()),
                                       QPointF(shoulder, b.bottom()), b.bottomLeft()])
        self.setZValue(10)
        self.hide()

    def boundingRect(self):
        return self._bounds

    def paint(self, painter, option, widget=None):
        if self._image is not None:
            painter.setRenderHint(QPainter.SmoothPixmapTransform)
            painter.drawImage(QPointF(), self._image)
        else:
            painter.setPen(Qt.NoPen)
            painter.setBrush(QColor("#b4c3ce"))
            painter.drawPolygon(self._outline)

    def place(self, x, y, yaw, camera):
        pose = QTransform()
        pose.translate(x, y)
        pose.rotate(degrees(remainder(yaw, tau)))
        self.setTransform(self._drawing * pose * camera)
        self.show()
