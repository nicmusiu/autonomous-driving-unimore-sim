"""Indexed, static OpenGL road surface for the viewer and dashboard."""

import numpy as np
from OpenGL import GL
from PySide6.QtCore import Qt
from PySide6.QtGui import QOpenGLContext, QLinearGradient, QPainter, QPixmap
from PySide6.QtWidgets import QLabel
from pyqtgraph.opengl import GLMeshItem, MeshData, shaders

LIGHT = shaders.ShaderProgram(
    "roadLight",
    [
        shaders.VertexShader("""
        uniform mat4 u_mvp;
        attribute vec4 a_position;
        attribute vec3 a_normal;
        attribute vec4 a_color;
        varying vec4 tint;
        void main() {
            float diffuse = max(dot(a_normal,normalize(vec3(-1.,2.,0.8))),0.);
            tint = vec4(a_color.rgb*(0.5+diffuse),1.);
            gl_Position = u_mvp*a_position;
        }
    """),
        shaders.FragmentShader("""
        #ifdef GL_ES
        precision mediump float;
        #endif
        varying vec4 tint;
        void main() { gl_FragColor = tint; }
    """),
    ],
)


class RoadData(MeshData):
    def vertexNormals(self, indexed=None):
        return self.normals if indexed is None else self.normals[self.faces()]


def elevation_colors(z, *, relative=False):
    """Blue to amber. In relative mode zero stays at the palette midpoint."""
    z = np.asarray(z, dtype=np.float32)
    finite = np.isfinite(z)
    if not finite.any():
        raise ValueError("No valid reference elevations for road colors")
    low, high = z[finite].min(), z[finite].max()
    if relative:
        high = max(abs(low), abs(high), 1e-6)
        low = -high
    t = (z - low) / max(high - low, 1e-6)
    colors = np.column_stack(
        (0.15 + 0.85 * t, 0.85 - 0.5 * abs(2 * t - 1), 1 - 0.85 * t, np.ones_like(t))
    )
    colors[~finite] = (0.6, 0.6, 0.6, 1.0)
    return colors


def residual_colors(residual, range_mm):
    """Signed metres to a linear white-to-black scale with saturated endpoints."""
    t = np.clip(np.asarray(residual, dtype=np.float32) / (range_mm / 1000.0), -1, 1)
    colors = np.ones((len(t), 4), np.float32)
    colors[:, :3] = 0.5 * (1 - t[:, None])
    return colors


def add_residual_colorbar(view, range_mm):
    """Render the static signed scale once, independent of the camera."""
    label = QLabel(view)
    label.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
    height = label.fontMetrics().height()
    width = max(220, 3 * label.fontMetrics().horizontalAdvance(f"+{range_mm:g} mm"))
    pixmap = QPixmap(width + 20, height + 30)
    pixmap.fill("#263442")
    painter = QPainter(pixmap)
    painter.setFont(label.font())
    gradient = QLinearGradient(10, 0, width + 10, 0)
    gradient.setColorAt(0, Qt.GlobalColor.white)
    gradient.setColorAt(1, Qt.GlobalColor.black)
    painter.fillRect(10, 7, width, 12, gradient)
    painter.setPen(Qt.GlobalColor.white)
    for align, text in (
        (Qt.AlignmentFlag.AlignLeft, f"−{range_mm:g} mm"),
        (Qt.AlignmentFlag.AlignHCenter, "0"),
        (Qt.AlignmentFlag.AlignRight, f"+{range_mm:g} mm"),
    ):
        painter.drawText(10, 22, width, height, align, text)
    painter.end()
    label.setPixmap(pixmap)
    label.adjustSize()
    label.move(10, 10)
    return label


class RoadItem(GLMeshItem):
    def __init__(self, data, mode, residual_range_mm=30.0, *, wireframe=False):
        colors = None
        if mode == "absolute":
            colors = elevation_colors(data["vertices"][:, 2])
        elif mode == "relative":
            colors = elevation_colors(data["relative"], relative=True)
        elif mode == "residual":
            colors = residual_colors(data["residual"], residual_range_mm)
        elif mode != "standard":
            raise ValueError(f"Unknown road color mode {mode}")
        md = RoadData(
            vertexes=data["vertices"], faces=data["faces"], vertexColors=colors
        )
        md.normals = data["normals"]
        super().__init__(
            meshdata=md,
            # The default shader passes vertex colors through without lighting.
            shader=None if mode == "residual" else LIGHT,
            color=(0.48, 0.5, 0.54, 1),
            smooth=True,
        )
        self.wireframe = wireframe
        self.setDepthValue(-1)

    def initializeGL(self):
        # The context is current here. GLMeshItem retains the buffers until
        # meshDataChanged, which this static item never needs.
        if dirty := self.parseMeshData():
            self.upload_vertex_buffers(dirty)
        if self.wireframe:
            context = QOpenGLContext.currentContext()
            self._edge_shader = shaders.getShaderProgram(None)
            program = self._edge_shader.program(
                es2_compat=context.hasExtension(b"GL_ARB_ES2_compatibility")
            )
            self._edge_position = GL.glGetAttribLocation(program, "a_position")
            self._edge_color = GL.glGetAttribLocation(program, "a_color")
            self._edge_mvp = GL.glGetUniformLocation(program, "u_mvp")

    def paint(self):
        # Depth bias only for coplanar linework. World positions stay exact.
        GL.glEnable(GL.GL_POLYGON_OFFSET_FILL)
        try:
            GL.glPolygonOffset(1, 2)
            super().paint()
        finally:
            GL.glDisable(GL.GL_POLYGON_OFFSET_FILL)
        if self.wireframe:
            self._paint_wireframe()

    def _paint_wireframe(self):
        # The biased fill supplies depth. Reuse its indexed geometry with a
        # constant unlit color, leaving depth intact for subsequent track lines.
        with self._edge_shader:
            position = self._edge_position
            GL.glVertexAttrib4f(self._edge_color, 0.02, 0.03, 0.04, 0.14)
            GL.glUniformMatrix4fv(self._edge_mvp, 1, False, self.mvpMatrix().data())
            self.m_vbo_position.bind()
            self.m_ibo_faces.bind()
            try:
                GL.glVertexAttribPointer(position, 3, GL.GL_FLOAT, False, 0, None)
                GL.glEnableVertexAttribArray(position)
                GL.glEnable(GL.GL_BLEND)
                GL.glBlendFuncSeparate(
                    GL.GL_SRC_ALPHA,
                    GL.GL_ONE_MINUS_SRC_ALPHA,
                    GL.GL_ONE,
                    GL.GL_ONE_MINUS_SRC_ALPHA,
                )
                GL.glLineWidth(1.0)
                GL.glDepthMask(False)
                GL.glPolygonMode(GL.GL_FRONT_AND_BACK, GL.GL_LINE)
                GL.glDrawElements(
                    GL.GL_TRIANGLES, self.faces.size, GL.GL_UNSIGNED_INT, None
                )
            finally:
                GL.glPolygonMode(GL.GL_FRONT_AND_BACK, GL.GL_FILL)
                GL.glDepthMask(True)
                GL.glDisable(GL.GL_BLEND)
                GL.glDisableVertexAttribArray(position)
                self.m_ibo_faces.release()
                self.m_vbo_position.release()
