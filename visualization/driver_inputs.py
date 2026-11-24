from math import degrees

from PySide6.QtCore import QLineF, QRectF, Qt
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import QHBoxLayout, QLabel, QProgressBar, QVBoxLayout, QWidget

from .dynamics import pedal_percent, steering_rotation


class SteeringWheel(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(104, 104)
        self._angle = None

    def set_angle(self, angle):
        if self._angle != angle:
            self._angle = angle
            self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.translate(self.width() / 2, self.height() / 2)
        scale = min(self.width(), self.height()) / 108
        painter.scale(scale, scale)
        painter.rotate(0 if self._angle is None else steering_rotation(self._angle))
        rim = QPen(QColor("#b3c1d4"), 6)
        rim.setCapStyle(Qt.PenCapStyle.RoundCap)
        painter.setPen(rim)
        painter.drawEllipse(QRectF(-42, -42, 84, 84))
        for x, y in ((-36, -14), (36, -14), (0, 40)):
            painter.drawLine(QLineF(0, 0, x, y))
        painter.setBrush(QColor("#1a2434"))
        painter.drawEllipse(QRectF(-10, -10, 20, 20))
        painter.setPen(QPen(QColor("#63c9f1"), 5))
        painter.drawLine(QLineF(0, -46, 0, -38))
        painter.end()


class DriverInputs(QWidget):
    def __init__(self):
        super().__init__()
        layout = QHBoxLayout(self)
        self._throttle = self._add_pedal(layout, "Throttle", "#73d5a3")
        self._brake = self._add_pedal(layout, "Brake", "#ef7885")
        steering = QVBoxLayout()
        steering.addWidget(QLabel("Steering wheel"), alignment=Qt.AlignmentFlag.AlignHCenter)
        self.wheel = SteeringWheel()
        steering.addWidget(self.wheel, stretch=1)
        self.angle = QLabel("—")
        steering.addWidget(self.angle, alignment=Qt.AlignmentFlag.AlignHCenter)
        layout.addLayout(steering, stretch=2)

    @staticmethod
    def _add_pedal(layout, caption, color):
        column = QVBoxLayout()
        alignment = Qt.AlignmentFlag.AlignHCenter
        column.addWidget(QLabel(caption), alignment=alignment)
        bar = QProgressBar()
        bar.setOrientation(Qt.Orientation.Vertical)
        bar.setRange(0, 100)
        bar.setValue(0)
        bar.setTextVisible(False)
        bar.setFixedWidth(24)
        bar.setStyleSheet(
            "QProgressBar { background: #263246; border: 0; border-radius: 4px; }"
            f"QProgressBar::chunk {{ background: {color}; border-radius: 4px; }}"
        )
        column.addWidget(bar, stretch=1, alignment=alignment)
        value = QLabel("—")
        column.addWidget(value, alignment=alignment)
        layout.addLayout(column, stretch=1)
        return bar, value

    def set_command(self, command):
        for (bar, label), value in (
            (self._throttle, None if command is None else command.throttle),
            (self._brake, None if command is None else command.brake),
        ):
            percent = 0 if value is None else pedal_percent(value)
            bar.setValue(round(percent))
            label.setText("—" if value is None else f"{percent:.1f}%")
        angle = None if command is None else command.steering
        self.wheel.set_angle(angle)
        self.angle.setText("—" if angle is None else f"{degrees(angle):+.1f}°")
