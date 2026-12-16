"""Interactive static road viewer and synchronized OpenGL benchmark."""

import argparse
from time import perf_counter

import numpy as np
from OpenGL import GL
from pyqtgraph.opengl import GLLinePlotItem, GLMeshItem, GLViewWidget
from PySide6.QtGui import QVector3D
from PySide6.QtWidgets import QApplication

from visualization.road_item import (
    LIGHT,
    RoadData,
    add_residual_colorbar,
    elevation_colors,
    residual_colors,
)


def buffer_size(buffer):
    buffer.bind()
    size = buffer.size()
    buffer.release()
    return size


class Road(GLMeshItem):
    def upload_vertex_buffers(self, dirty_bits):
        GL.glFinish()
        start = perf_counter()
        super().upload_vertex_buffers(dirty_bits)
        GL.glFinish()
        buffers = [
            self.m_vbo_position,
            self.m_vbo_normal,
            self.m_ibo_faces,
            self.m_vbo_color,
        ]
        print(
            "upload ms",
            1000 * (perf_counter() - start),
            "bytes",
            sum(buffer_size(b) for b in buffers if b.isCreated()),
            flush=True,
        )

    def paint(self):
        GL.glPolygonMode(GL.GL_FRONT_AND_BACK, GL.GL_LINE if self.wire else GL.GL_FILL)
        try:
            super().paint()
        finally:
            GL.glPolygonMode(GL.GL_FRONT_AND_BACK, GL.GL_FILL)


def benchmark(view):
    view.makeCurrent()
    GL.glBindFramebuffer(GL.GL_FRAMEBUFFER, view.defaultFramebufferObject())
    print(GL.glGetString(GL.GL_RENDERER), GL.glGetIntegerv(GL.GL_VIEWPORT))
    for i in range(65):
        if i == 5:
            start = perf_counter()
        view.opts["azimuth"] = -90 + i * 0.25
        view.paintGL()
        GL.glFinish()
    print("fps", 60 / (perf_counter() - start), "GL error", GL.glGetError())
    view.doneCurrent()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mesh", nargs="?", default="results/crg/road.npz")
    parser.add_argument("--snapshot", help="save a PNG and exit")
    palette_args = parser.add_mutually_exclusive_group()
    palette_args.add_argument("--color", action="store_true")
    palette_args.add_argument("--residual", action="store_true")
    for flag in ["wire", "plan", "bench", "no-lines", "hard"]:
        parser.add_argument("--" + flag, action="store_true")
    parser.add_argument("--row", type=int, help="focus on native reference row")
    args = parser.parse_args()
    app = QApplication([])
    view = GLViewWidget()
    view.resize(1280, 720)
    view.setWindowTitle(
        "Yas North | " + ("XY projection" if args.plan else "OpenCRG surface")
    )
    view.setBackgroundColor("#111c28")
    with np.load(args.mesh, allow_pickle=False) as data:
        xyz = data["vertices"].astype("f")
        center = (
            (xyz.min(0) + xyz.max(0)) / 2
            if args.row is None
            else data["reference"][args.row]
        )
        colors = None
        if args.color:
            colors = elevation_colors(xyz[:, 2])
        elif args.residual:
            from configuration import load_config

            if "residual" not in data:
                parser.error("rebuild the mesh with road.py --residual")
            limit = load_config("config/simulation.yaml").gui.residual_range_mm
            colors = residual_colors(data["residual"], limit)
            add_residual_colorbar(view, limit)
        if args.plan:
            xyz[:, 2] = center[2] = 0
        md = RoadData(vertexes=xyz, faces=data["faces"], vertexColors=colors)
        md.normals = data["normals"]
        road = Road(
            meshdata=md,
            shader=None if args.residual else LIGHT,
            color=(0.72, 0.75, 0.8, 1),
            smooth=True,
        )
        road.wire = args.wire
        view.addItem(road)
        view.setCameraPosition(
            pos=QVector3D(*center),
            distance=2150 if args.row is None else 45,
            elevation=90 if args.plan else 65,
            azimuth=-90,
        )
        if not args.no_lines:
            palette = {
                "reference": "#ffe052",
                "race": "#36ffab",
                "l": "#ffffff",
                "r": "#ffffff",
            }
            if args.hard:
                palette.update(l_hard="#ff7366", r_hard="#ff7366")
            for name, color in palette.items():
                if name not in data:
                    continue
                points = data[name]
                if args.plan:
                    points[:, 2] = 0
                pairs = np.stack((points[:-1], points[1:]), axis=1)
                pairs = pairs[np.isfinite(pairs).all((1, 2))]
                item = GLLinePlotItem(
                    pos=pairs.reshape(-1, 3), color=color, mode="lines"
                )
                item.setGLOptions({GL.GL_DEPTH_TEST: False})
                item.setDepthValue(10)
                view.addItem(item)
    view.show()
    if args.snapshot:
        app.processEvents()
        snapshot = view.grab() if args.residual else view.grabFramebuffer()
        if not snapshot.save(args.snapshot):
            raise OSError(args.snapshot)
        view.close()
    elif args.bench:
        app.processEvents()
        benchmark(view)
        view.close()
    else:
        app.exec()


if __name__ == "__main__":
    main()
