"""Yas North offline mesh builder. Run from repository root."""

import argparse
import json
import resource
from contextlib import closing
from pathlib import Path
from time import perf_counter

import numpy as np

from models import load_model
from simulator.crg import Road
from visualization.road_surface import axis, mesh, native_grid, project_samples


def read(args):
    with closing(Road(args.file, args.library)) as road:
        print("u, v, increments, closure limits, closable", road.m)
        u, v, xyz = native_grid(road)
        lines = {}
        if args.track:
            data = json.loads(args.track.read_text())
            for key in ("", "l", "r", "l_hard", "r_hard"):
                if "X" + key not in data:
                    continue
                xy = np.column_stack((data["X" + key], data["Y" + key]))
                p = project_samples(road, xy)
                t, err = p[:, 3], p[:, 5]
                valid = np.isfinite(p[:, 4])
                print(
                    key or "race",
                    len(p),
                    "v min/median/max",
                    np.nanpercentile(t, [0, 50, 100]),
                    "outside",
                    sum(~valid),
                    "max inverse residual",
                    np.nanmax(err),
                    "first uv",
                    p[0, 2:4],
                )
                lines[key or "race"] = p[:, [0, 1, 4]]
        return u, v, xyz, lines, bool(road.m[8])


def describe(p, u, v):
    z = p[:, :, 2]
    mid = p[:, z.shape[1] // 2]
    delta = p[-1] - p[0]
    print(
        "shape",
        z.shape,
        z.size,
        "invalid",
        sum((~np.isfinite(z)).ravel()),
        "bounds",
        np.nanmin(p, (0, 1)),
        np.nanmax(p, (0, 1)),
    )
    print(
        "ends",
        mid[[0, -1]],
        "gap xy",
        np.linalg.norm(delta[len(delta) // 2, :2]),
        "max seam dz",
        np.nanmax(abs(delta[:, 2])),
    )
    left, right = [np.argmin(abs(v - offset)) for offset in (-2, 2)]
    for label, values in [
        ("crossfall %", 100 * (z[:, -1] - z[:, 0]) / (v[-1] - v[0])),
        ("central 4m %", 100 * (z[:, right] - z[:, left]) / (v[right] - v[left])),
        ("grade %", np.diff(mid[:, 2]) * 100 / np.diff(u)),
        ("lateral step m", abs(np.diff(z))),
    ]:
        print(label, np.nanpercentile(values, [0, 5, 50, 95, 100]))


def weights(indices):
    x = np.arange(indices[-1] + 1)
    i = np.minimum(np.searchsorted(indices, x, "right") - 1, len(indices) - 2)
    return indices[i], indices[i + 1], (x - indices[i]) / (indices[i + 1] - indices[i])


def error(p, rows, cols):
    # Same diagonal as the index buffer. Compare at every native UV knot.
    lo, hi, r = weights(rows)
    k, l, t = weights(cols)
    stats = []
    for i in range(0, len(p), 256):
        sl = slice(i, i + 256)
        a, b, s = lo[sl, None], hi[sl, None], r[sl, None]
        residual = -p[sl]
        for x, y, w in [
            (a, k, np.maximum(1 - s - t, 0)),
            (b, k, np.minimum(s, 1 - t)),
            (a, l, np.minimum(1 - s, t)),
            (b, l, np.maximum(s + t - 1, 0)),
        ]:
            residual += p[x, y] * w[:, :, None]
        stats.append(
            np.stack(
                (abs(residual[:, :, 2]), np.linalg.norm(residual, axis=2)), axis=-1
            )
        )
    e = np.concatenate(stats) * 1000
    print(
        "mm z/xyz RMS",
        np.sqrt(np.nanmean(e**2, (0, 1))),
        "p99/max",
        np.nanpercentile(e, [99, 100], axis=(0, 1)),
        "worst z index",
        np.unravel_index(np.nanargmax(e[:, :, 0]), e.shape[:2]),
    )


def main():
    crg = load_model("config/models/a2rl/model.yaml").crg
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--file", type=Path, default=crg.road_file
    )
    parser.add_argument(
        "--track", type=Path, default=Path("scenarios/YasNorth/race_0m.json")
    )
    parser.add_argument("--library", type=Path, default=crg.library)
    parser.add_argument("--stride", type=int, nargs=2, default=(4, 1))
    parser.add_argument(
        "--residual", action="store_true", help="cache native-grid residuals"
    )
    parser.add_argument("--open", action="store_true")
    parser.add_argument("--output", type=Path, default=Path("results/crg/road.npz"))
    args = parser.parse_args()
    if min(args.stride) < 1:
        parser.error("positive strides required")
    start = perf_counter()
    u, v, p, lines, closed = read(args)
    print("read seconds", perf_counter() - start)
    describe(p, u, v)
    start = perf_counter()
    rows, cols = [axis(n, s) for n, s in zip(p.shape, args.stride)]
    sigmas = None
    if args.residual:
        from configuration import load_config

        gui = load_config("config/simulation.yaml").gui
        sigmas = (
            gui.residual_sigma_u / (u[1] - u[0]),
            gui.residual_sigma_v / (v[1] - v[0]),
        )
    data = mesh(p, rows, cols, closed and not args.open, residual_sigmas=sigmas)
    print(
        "mesh seconds",
        perf_counter() - start,
        "V/F",
        len(data["vertices"]),
        len(data["faces"]),
        "bytes",
        sum(a.nbytes for a in data.values()),
        "peak KiB",
        resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
    )
    np.savez(args.output, **data, **lines, reference=p[:, len(v) // 2])
    error(p, rows, cols)


if __name__ == "__main__":
    main()
