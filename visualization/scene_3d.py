"""OpenGL track and vehicle view driven by the dashboard's telemetry refresh."""

from colorsys import hsv_to_rgb
from math import atan2, degrees, remainder, tau
from random import uniform

import numpy as np
from PySide6.QtGui import QMatrix4x4, QVector3D
from pyqtgraph import glColor
from pyqtgraph.opengl import GLLinePlotItem, GLMeshItem, GLViewWidget, shaders
from pyqtgraph.opengl.GLGraphicsItem import GLGraphicsItem

from communication.messages import FRONT_WHEEL_STEERING, POSE_HEIGHT, POSE_ROTATION
from .dynamics import valid
from .vehicle_mesh import BODY_GROUPS, DEFAULT_MESH, WHEEL_GROUPS, load_vehicle_mesh

_BOX_EDGES = (0, 1, 1, 2, 2, 3, 3, 0, 4, 5, 5, 6, 6, 7, 7, 4, 0, 4, 1, 5, 2, 6, 3, 7)

_VEHICLE_SHADER = shaders.ShaderProgram("vehicleLighting", [
    shaders.VertexShader("""
        uniform mat4 u_mvp;
        uniform mat3 u_normal;
        attribute vec4 a_position;
        attribute vec3 a_normal;
        attribute vec4 a_color;
        varying vec4 v_color;
        varying vec3 v_normal;
        void main() {
            v_color = a_color;
            v_normal = u_normal * a_normal;
            gl_Position = u_mvp * a_position;
        }
    """),
    shaders.FragmentShader("""
        #ifdef GL_ES
        precision mediump float;
        #endif
        varying vec4 v_color;
        varying vec3 v_normal;
        void main() {
            vec3 light = normalize(vec3(-0.4, 0.6, 1.0));
            float diffuse = max(dot(normalize(v_normal), light), 0.0);
            gl_FragColor = vec4(v_color.rgb * (0.50 + 0.50 * diffuse), v_color.a);
        }
    """),
])


def _box_vertices(corners, bottom, top):
    return np.asarray([(x, y, z) for z in (bottom, top) for x, y in corners], dtype=np.float32)


class _VehicleMeshInstance(GLMeshItem):
    """Draw shared flat-shaded geometry with this item's transform and color."""

    def __init__(self, source, parent, color):
        self._source = source
        super().__init__(parentItem=parent, meshdata=source.opts["meshdata"],
                         color=color, smooth=False, shader=_VEHICLE_SHADER)
        # GLMeshItem normally owns one upload per item. These buffers belong to
        # the ego mesh and are shared within the same OpenGL view/context.
        self.m_vbo_position = source.m_vbo_position
        self.m_vbo_normal = source.m_vbo_normal

    def parseMeshData(self):
        source = self._source
        if dirty := source.parseMeshData():
            # The first opponent may be drawn before the ego mesh is visible.
            source.upload_vertex_buffers(dirty)
        self.vertexes = source.vertexes
        self.normals = source.normals
        return 0


class Scene3D(GLViewWidget):
    def __init__(self, track, walls, model, vehicle_height, *, show_collision_box=False,
                 mesh_path=None, mesh_wheelbase=None, mesh_front_axle_x=None, mesh_ground_offset=None,
                 opponent_corners=()):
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
        if walls is not None and walls.polygons:
            vertices = np.concatenate([_box_vertices(box, 0, 1)[list(_BOX_EDGES)] for box in walls.polygons])
            self.addItem(GLLinePlotItem(pos=vertices, mode="lines", color=(0.52, 0.54, 0.57, 1)))
        self._opponents = {}
        self._opponent_edges = (_box_vertices(opponent_corners, 0, vehicle_height)[list(_BOX_EDGES)]
                                if show_collision_box and opponent_corners else None)
        self._trajectory = GLLinePlotItem(pos=np.empty((0, 3), dtype=np.float32), mode="lines",
                                          color=glColor("#63c9f1"), width=2, antialias=True)
        self.addItem(self._trajectory)

        wheelbase = 3.115
        front_axle_x, axle_center_y, ground_z = wheelbase / 2, 0.0, -vehicle_height / 2
        if model is not None:
            wheelbase = model.geometry.wheelbase
            points = model.reference_points
            front_axle_x = points.front_axle[0] - points.center_of_mass[0]
            axle_center_y = (points.front_axle[1] + points.rear_axle[1]) / 2 - points.center_of_mass[1]
            ground_z = points.chassis_origin[2] - points.center_of_mass[2]

        mesh_ground_z = ground_z if mesh_ground_offset is None else -mesh_ground_offset
        vertices, groups = load_vehicle_mesh(
            DEFAULT_MESH if mesh_path is None else mesh_path,
            wheelbase if mesh_wheelbase is None else mesh_wheelbase,
            front_axle_x if mesh_front_axle_x is None else mesh_front_axle_x,
            axle_center_y,
            mesh_ground_z,
        )
        self._vehicle = GLGraphicsItem()
        self._vehicle_mesh = {}
        for name, faces in groups.items():
            color = glColor("#f56b24" if name in BODY_GROUPS else "#252525")
            self._vehicle_mesh[name] = GLMeshItem(
                parentItem=self._vehicle, vertexes=vertices, faces=faces,
                color=color, smooth=False, shader=_VEHICLE_SHADER,
            )

        self._wheels = []
        self._wheel_spin = [0.0] * 4
        self._last_wheel_sample = None
        for index, name in enumerate(WHEEL_GROUPS):
            points = vertices[groups[name]]
            center = (points.min(axis=(0, 1)) + points.max(axis=(0, 1))) / 2
            pivot = QVector3D(*center)
            mount = QVector3D(pivot)
            if model is not None:
                front = index < 2
                axle = model.reference_points.front_axle if front else model.reference_points.rear_axle
                track_width = model.geometry.front_track if front else model.geometry.rear_track
                side = 1 if index % 2 == 0 else -1
                mount.setY(axle[1] - model.reference_points.center_of_mass[1] + side * track_width / 2)
            self._wheels.append((self._vehicle_mesh[name], pivot, mount))
        self._place_wheels({})
        self._wheel_mounts = {name: self._vehicle_mesh[name].transform() for name in WHEEL_GROUPS}
        self._opponent_com_height = -mesh_ground_z

        if show_collision_box and model is not None and (box := model.collision_box) is not None:
            dx, dy = box.offset_x, box.offset_y
            half_length, half_width = box.length / 2, box.width / 2
            corners = [(dx + half_length, dy + half_width), (dx - half_length, dy + half_width),
                       (dx - half_length, dy - half_width), (dx + half_length, dy - half_width)]
            outline = _box_vertices(corners, ground_z, ground_z + vehicle_height)
            GLLinePlotItem(parentItem=self._vehicle, pos=outline[list(_BOX_EDGES)],
                           mode="lines", color=glColor("#ffd166"))
        self.addItem(self._vehicle)
        self._vehicle.hide()
        self._camera_mode = "overview"
        self.set_camera("overview")

    def _create_opponent(self):
        root = GLGraphicsItem()
        mesh = GLGraphicsItem(parentItem=root)
        mesh.translate(0, 0, self._opponent_com_height)
        body_color = (*hsv_to_rgb(uniform(0.15, 0.96), 0.72, 0.95), 1.0)
        for name, source in self._vehicle_mesh.items():
            color = body_color if name in BODY_GROUPS else source.opts["color"]
            part = _VehicleMeshInstance(source, mesh, color)
            if name in self._wheel_mounts:
                part.setTransform(self._wheel_mounts[name])
        if self._opponent_edges is not None:
            GLLinePlotItem(parentItem=root, pos=self._opponent_edges, mode="lines", color=glColor("#af99f1"))
        self.addItem(root)
        return root

    def place_opponents(self, poses):
        for index, (x, y, yaw) in poses.items():
            item = self._opponents.get(index)
            if item is None:
                item = self._create_opponent()
                self._opponents[index] = item
            transform = QMatrix4x4()
            transform.translate(x, y, 0)
            transform.rotate(degrees(yaw), 0, 0, 1)
            item.setTransform(transform)
            item.show()
        for index in self._opponents.keys() - poses.keys():
            self._opponents[index].hide()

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

    def advance_wheels(self, sample):
        """Integrate each received telemetry interval, including samples between frames."""
        previous = self._last_wheel_sample
        time = sample.sim_time
        speeds = sample.wheel_angular_velocities
        self._last_wheel_sample = time, speeds, sample.reset_generation
        if previous is None:
            return

        previous_time, previous_speeds, previous_generation = previous
        dt = time - previous_time
        if dt < 0 or previous_generation != sample.reset_generation:
            self._wheel_spin = [0.0] * 4
        elif dt > 0:
            for index, (before, after) in enumerate(zip(previous_speeds, speeds, strict=True)):
                if valid(before, after):
                    step = (before / 2 + after / 2) * dt
                    if valid(step):
                        self._wheel_spin[index] = remainder(self._wheel_spin[index] + remainder(step, tau), tau)

    def _place_wheels(self, signals):
        steering = [signals.get(key) for key in FRONT_WHEEL_STEERING]
        for (item, pivot, mount), spin, angle in zip(
            self._wheels, self._wheel_spin, (*steering, None, None), strict=True,
        ):
            transform = QMatrix4x4()
            transform.translate(mount)
            if valid(angle):
                transform.rotate(degrees(remainder(angle, tau)), 0, 0, 1)
            transform.rotate(degrees(spin), 0, 1, 0)
            transform.translate(-pivot)
            item.setTransform(transform)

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
        self._place_wheels(signals)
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
