"""OpenGL track and vehicle view driven by the dashboard's telemetry refresh."""

from colorsys import hsv_to_rgb
from math import atan2, cos, degrees, remainder, sin, tau
from random import uniform

import numpy as np
from PySide6.QtGui import QImage
from PySide6.QtOpenGL import QOpenGLTexture
from PySide6.QtGui import QMatrix4x4, QVector3D
from pyqtgraph import glColor
from pyqtgraph.opengl import GLLinePlotItem, GLMeshItem, GLViewWidget, MeshData, shaders
from pyqtgraph.opengl.GLGraphicsItem import GLGraphicsItem

from communication.messages import FRONT_WHEEL_STEERING, POSE_HEIGHT, POSE_ROTATION
from .dynamics import valid
from .road_item import RoadItem
from .road_surface import line_segments, overview_bounds, sample_surface, wall_segments
from .vehicle_mesh import BODY_GROUPS, WHEEL_GROUPS, load_vehicle_mesh, steering_wheel_frame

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
        uniform sampler2D diffuseMap;
        void main() {
            vec4 base = v_color;
            if (v_color.b < 0.0)
                base = vec4(texture2D(diffuseMap, v_color.xy).rgb, v_color.a);
            vec3 light = normalize(vec3(-0.4, 0.6, 1.0));
            float diffuse = max(dot(normalize(v_normal), light), 0.0);
            gl_FragColor = vec4(base.rgb * (0.50 + 0.50 * diffuse), base.a);
        }
    """),
])


def _box_vertices(corners, bottom, top):
    return np.asarray([(x, y, z) for z in (bottom, top) for x, y in corners], dtype=np.float32)


class _ExportMeshData(MeshData):
    """Keep Blender's split normals at hard edges and UV seams."""

    def __init__(self, vertices, part):
        super().__init__(vertexes=vertices, faces=part.faces)
        self._export_normals = part.normals

    def faceNormals(self, indexed=None):
        if indexed == "faces" and self._export_normals is not None:
            return self._export_normals
        return super().faceNormals(indexed)


class _DiffuseMap:
    """One lazy GL upload per image in this viewport."""

    def __init__(self, path):
        self.image = QImage(str(path))
        self.texture = None

    def bind(self):
        if self.texture is None:
            self.texture = QOpenGLTexture(self.image.mirrored())
        self.texture.bind(0)


class _VehiclePart(GLMeshItem):
    def __init__(self, parent, data, color, texture):
        super().__init__(parentItem=parent, meshdata=data, color=color,
                         smooth=False, shader=_VEHICLE_SHADER)
        self.texture = texture
        if color[3] < 1:
            self.setGLOptions("translucent")
            self.setDepthValue(1)

    def paint(self):
        if self.texture is None:
            return super().paint()
        self.texture.bind()
        try:
            super().paint()
        finally:
            self.texture.texture.release(0)


class _VehicleMeshInstance(_VehiclePart):
    """Draw shared geometry with this item's transform and color."""

    def __init__(self, source, parent, color):
        self._source = source
        super().__init__(parent, source.opts["meshdata"], color, source.texture)
        # GLMeshItem normally owns one upload per item. These buffers belong to
        # the ego mesh and are shared within the same OpenGL view/context.
        self.m_vbo_position = source.m_vbo_position
        self.m_vbo_normal = source.m_vbo_normal
        self.m_vbo_color = source.m_vbo_color

    def parseMeshData(self):
        source = self._source
        if dirty := source.parseMeshData():
            # The first opponent may be drawn before the ego mesh is visible.
            source.upload_vertex_buffers(dirty)
        self.vertexes = source.vertexes
        self.normals = source.normals
        self.colors = source.colors
        return 0


class Scene3D(GLViewWidget):
    def __init__(self, track, walls, model, vehicle_height, *, show_collision_box=False,
                 mesh_path=None, mesh_wheelbase=None, mesh_front_axle_x=None, mesh_ground_offset=None,
                 opponent_corners=(), road=None, road_color="standard", road_spacing=(0.60, 0.10),
                 mesh_com_z=None, residual_scales=(1.5, 0.40), residual_range_mm=30.0, road_wireframe=False):
        super().__init__()
        self.setBackgroundColor("#151e2b")
        self._overview_center = QVector3D()
        self._overview_distance = 35
        self._road = road
        self._surface = None
        if road is not None:
            if road_color == "none":
                low, high = overview_bounds(road, *road_spacing)
            else:
                data = sample_surface(road, *road_spacing, relative=road_color == "relative",
                                      residual_scales=residual_scales if road_color == "residual" else None)
                bounds = data["vertices"]
                low, high = bounds.min(0), bounds.max(0)
                self._surface = RoadItem(data, road_color, residual_range_mm, wireframe=road_wireframe)
                self.addItem(self._surface)
                del data, bounds
            self._overview_center = QVector3D(*((low + high) / 2))
            self._overview_distance = max(*(high - low)[:2], 10) * 1.8
        if track is not None:
            for x, y, color, label in (
                (track.x_left, track.y_left, (0.72, 0.77, 0.83, 1), "Left boundary"),
                (track.x_right, track.y_right, (0.72, 0.77, 0.83, 1), "Right boundary"),
                (track.x, track.y, (0.45, 0.84, 0.64, 1), "Racing line"),
            ):
                if road is None:
                    self.addItem(GLLinePlotItem(pos=np.column_stack((x, y, np.zeros_like(x))), color=color))
                else:
                    segments = line_segments(road, np.column_stack((x, y)), label)
                    if len(segments):
                        self.addItem(GLLinePlotItem(pos=segments, mode="lines", color=color, glOptions="opaque"))
            left = min(track.x.min(), track.x_left.min(), track.x_right.min())
            right = max(track.x.max(), track.x_left.max(), track.x_right.max())
            bottom = min(track.y.min(), track.y_left.min(), track.y_right.min())
            top = max(track.y.max(), track.y_left.max(), track.y_right.max())
            self._overview_center = QVector3D((left + right) / 2, (bottom + top) / 2, self._overview_center.z())
            self._overview_distance = max(right - left, top - bottom, 10) * 1.8
        if walls is not None and walls.polygons:
            if road is None:
                vertices = np.concatenate([_box_vertices(box, 0, 1)[list(_BOX_EDGES)] for box in walls.polygons])
            else:
                vertices = wall_segments(road, walls.polygons, _BOX_EDGES)
            if len(vertices):
                self.addItem(GLLinePlotItem(pos=vertices, mode="lines", color=(0.52, 0.54, 0.57, 1),
                                            glOptions="opaque" if road is not None else "additive"))
        self._opponents = {}
        self._opponent_edges = (_box_vertices(opponent_corners, 0, vehicle_height)[list(_BOX_EDGES)]
                                if show_collision_box and opponent_corners else None)
        self._trajectory = GLLinePlotItem(pos=np.empty((0, 3), dtype=np.float32), mode="lines",
                                          color=glColor("#63c9f1"), width=2, antialias=True)
        if road is not None:
            self._trajectory.setGLOptions("opaque")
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
        length = wheelbase if mesh_wheelbase is None else mesh_wheelbase
        front_x = front_axle_x if mesh_front_axle_x is None else mesh_front_axle_x
        if mesh_path is None:
            raise ValueError("3D view requires visualization.mesh_path in model.yaml")
        vertices, groups = load_vehicle_mesh(
            mesh_path,
            length, front_x,
            axle_center_y,
            mesh_ground_z,
        )
        self._vehicle = GLGraphicsItem()
        self._vehicle_mesh = {}
        self._steering_wheel = None
        frame = steering_wheel_frame(vertices, groups)
        if frame is not None:
            self._steering_wheel = GLGraphicsItem(parentItem=self._vehicle)
            self._steering_pivot, self._steering_axis = (QVector3D(*vector) for vector in frame)
            self._steering_ratio = model.steering.ratio if model is not None else None
        wheel_items = {}
        self._images = {}
        for (group, material), part in groups.items():
            name = group if material is None else (group, material)
            color = part.color or glColor("#f56b24" if group in BODY_GROUPS else "#252525")
            data = _ExportMeshData(vertices, part)
            image = None
            if part.texture:
                if part.texture not in self._images:
                    self._images[part.texture] = _DiffuseMap(part.texture)
                if not self._images[part.texture].image.isNull():
                    image = self._images[part.texture]
                    # Reuse GLMeshItem's per-corner color attribute for UVs.
                    attrs = np.empty((*part.faces.shape, 4), np.float32)
                    attrs[:, :, :2] = part.uv
                    attrs[:, :, 2:] = (-1, color[3])
                    data.setVertexColors(attrs, indexed="faces")
            parent = self._vehicle
            if group == "Steering_Wheel":
                parent = self._steering_wheel
            elif group in WHEEL_GROUPS and material:
                if group not in wheel_items:
                    wheel_items[group] = GLGraphicsItem(parentItem=self._vehicle)
                parent = wheel_items[group]
            self._vehicle_mesh[name] = _VehiclePart(parent, data, color, image)

        calibration = None
        if road is not None and mesh_com_z is not None:
            if model is None or model.crg_calibration is None:
                raise ValueError("CRG wheel registration requires model.crg_calibration")
            calibration = model.crg_calibration
        tire_bottoms = []
        self._wheels = []
        self._wheel_spin = [0.0] * 4
        self._last_wheel_sample = None
        for index, name in enumerate(WHEEL_GROUPS):
            tire = (name, "TYRE") if name in wheel_items else (name, None)
            points = vertices[groups[tire].faces]
            center = (points.min(axis=(0, 1)) + points.max(axis=(0, 1))) / 2
            pivot = QVector3D(*center)
            mount = QVector3D(pivot)
            if name in wheel_items:
                mount.setX(front_x if index < 2 else front_x - length)
            side = 1 if index % 2 == 0 else -1
            if calibration is not None:
                hub = calibration.front_hub if index < 2 else calibration.rear_hub
                mount = QVector3D(hub[0] - calibration.com_x, side * hub[1], hub[2] - mesh_com_z)
            elif model is not None:
                front = index < 2
                axle = model.reference_points.front_axle if front else model.reference_points.rear_axle
                visual = model.visualization
                track_width = visual.mesh_front_track if front else visual.mesh_rear_track
                if track_width is None:
                    track_width = model.geometry.front_track if front else model.geometry.rear_track
                mount.setY(axle[1] - model.reference_points.center_of_mass[1] + side * track_width / 2)
            tire_bottoms.append(float(points[:, :, 2].min()) + mount.z() - pivot.z())
            item = wheel_items[name] if name in wheel_items else self._vehicle_mesh[name]
            self._wheels.append((item, pivot, mount))
        self._place_wheels({})
        self._wheel_mounts = {name: item.transform()
                              for name, (item, _, _) in zip(WHEEL_GROUPS, self._wheels)}
        self._cad_height = -mesh_ground_z
        self._cad_pitch = 0.0
        if calibration is not None:
            # Fit the rigid CAD tire contact plane for planar opponent poses.
            front_z, rear_z = np.mean(np.reshape(tire_bottoms, (2, 2)), axis=1)
            front_x, rear_x = self._wheels[0][2].x(), self._wheels[2][2].x()
            self._cad_pitch = atan2(front_z - rear_z, front_x - rear_x)
            self._cad_height = front_x * sin(self._cad_pitch) - front_z * cos(self._cad_pitch)

        if show_collision_box and model is not None and (box := model.collision_box) is not None:
            dx, dy = box.offset_x, box.offset_y
            half_length, half_width = box.length / 2, box.width / 2
            corners = [(dx + half_length, dy + half_width), (dx - half_length, dy + half_width),
                       (dx - half_length, dy - half_width), (dx + half_length, dy - half_width)]
            outline = _box_vertices(corners, ground_z, ground_z + vehicle_height)
            if calibration is not None:
                # The ego debug envelope shares the CAD contact plane.
                outline[:, 2] = ((outline[:, 0] * sin(self._cad_pitch) - self._cad_height)
                                / cos(self._cad_pitch))
                outline[4:, 2] += vehicle_height
            GLLinePlotItem(parentItem=self._vehicle, pos=outline[list(_BOX_EDGES)],
                           mode="lines", color=glColor("#ffd166"))
        self.addItem(self._vehicle)
        self._vehicle.hide()
        self._camera_mode = "overview"
        self.set_camera("overview")

    def initializeGL(self):
        super().initializeGL()
        self.context().aboutToBeDestroyed.connect(self._release_textures)

    def closeEvent(self, event):
        self._release_textures()
        super().closeEvent(event)

    def _release_textures(self):
        if not any(image.texture for image in self._images.values()):
            return
        self.makeCurrent()
        for image in self._images.values():
            if image.texture is not None:
                image.texture.destroy()
                image.texture = None
        self.doneCurrent()

    def _create_opponent(self):
        root = GLGraphicsItem()
        mesh = GLGraphicsItem(parentItem=root)
        mesh.translate(0, 0, self._cad_height)
        mesh.rotate(degrees(self._cad_pitch), 0, 1, 0, local=True)
        body_color = (*hsv_to_rgb(uniform(0.15, 0.96), 0.72, 0.95), 1.0)
        for name, source in self._vehicle_mesh.items():
            color = body_color if name in BODY_GROUPS else source.opts["color"]
            part = _VehicleMeshInstance(source, mesh, color)
            group = name[0] if isinstance(name, tuple) else name
            if group in self._wheel_mounts:
                part.setTransform(self._wheel_mounts[group])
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
            if self._road is None:
                transform = QMatrix4x4()
                transform.translate(x, y, 0)
                transform.rotate(degrees(yaw), 0, 0, 1)
            else:
                try:
                    _, _, z, _, _, _, up = self._road.frame(x, y)
                except ValueError:
                    item.hide()
                    continue
                forward = np.array([cos(yaw), sin(yaw), 0.0])
                forward[2] = -(forward @ up) / up[2]
                forward /= np.linalg.norm(forward)
                basis = np.column_stack((forward, np.cross(up, forward), up, [x, y, z]))
                transform = QMatrix4x4(*basis.ravel(), 0, 0, 0, 1)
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

    def _place_wheels(self, signals, command=None):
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

        if self._steering_wheel is not None:
            angle = command.steering if command is not None else None
            if not valid(angle):
                measured = [value for value in steering if valid(value)]
                angle = (self._steering_ratio * sum(measured) / len(measured)
                         if measured and self._steering_ratio is not None else 0.0)
            transform = QMatrix4x4()
            transform.translate(self._steering_pivot)
            transform.rotate(degrees(remainder(angle, tau)), self._steering_axis)
            transform.translate(-self._steering_pivot)
            self._steering_wheel.setTransform(transform)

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
        self._place_wheels(signals, sample.applied_command)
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
