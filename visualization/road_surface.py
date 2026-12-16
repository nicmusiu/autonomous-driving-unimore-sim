"""Static visualization geometry in absolute road coordinates."""

import logging

import numpy as np


def axis(n, step):
    return np.r_[np.arange(0, n - 1, step), n - 1]


def _smooth_axis(z, sigma, axis, wrap=False):
    """Gaussian convolution in sample units, in strips to limit temporary storage."""
    source = np.moveaxis(z, axis, -1)
    n = source.shape[1]
    radius = min(n - 1, int(np.ceil(3 * sigma)))
    kernel = np.exp(-0.5 * (np.arange(-radius, radius + 1) / sigma) ** 2)
    kernel /= kernel.sum()
    result = np.empty_like(source, dtype=float)
    for start in range(0, len(source), 128):
        block = source[start : start + 128]
        pad = ((0, 0), (radius, radius))
        if wrap:
            padded = np.pad(block, pad, mode="wrap")
        else:
            # Odd reflection extends a uniform grade or crossfall linearly.
            padded = np.pad(block, pad, mode="reflect", reflect_type="odd")
        windows = np.lib.stride_tricks.sliding_window_view(padded, len(kernel), axis=1)
        np.einsum("ijk,k->ij", windows, kernel, out=result[start : start + 128])
    return np.moveaxis(result, -1, axis)


def surface_residual(z, sigma_u, sigma_v, closed):
    """Subtract a separable 2D Gaussian reference on the full native grid."""
    if not np.isfinite([sigma_u, sigma_v]).all() or min(sigma_u, sigma_v) <= 0:
        raise ValueError("Residual smoothing scales must be finite and positive")
    source = z
    if not np.isfinite(z).all():
        # Fill holes only in the reference, never in the measured geometry.
        source = z.copy()
        for lines in (source, source.T):
            for i in np.flatnonzero(~np.isfinite(lines).all(axis=1)):
                line = lines[i]
                valid = np.flatnonzero(np.isfinite(line))
                if len(valid):
                    missing = np.flatnonzero(~np.isfinite(line))
                    line[missing] = np.interp(missing, valid, line[valid])
    longitudinal = _smooth_axis(source, sigma_u, 0, wrap=closed)
    reference = _smooth_axis(longitudinal, sigma_v, 1)
    return np.subtract(z, reference, out=reference)


def mesh(p, rows, cols, closed, *, reference_z=None, residual_sigmas=None):
    # Reject the entire coarse cell if its native footprint contains a hole.
    valid = np.isfinite(p).all(2)
    q = p[np.ix_(rows, cols)]
    gap = q[0] - q[-1]
    if closed:
        direction = p[1, cols] - p[0, cols]
        along = (gap[:, :2] * direction[:, :2]).sum(1)
        closed = (
            np.all(along > 0)
            and np.max(np.linalg.norm(gap[:, :2], axis=1)) < 0.31
            and np.max(abs(gap[:, 2])) < 0.001
        )
    if residual_sigmas is not None:
        residual = surface_residual(p[:, :, 2], *residual_sigmas, closed)
        sampled_residual = residual[np.ix_(rows, cols)].ravel()
        del residual
    h, w = q.shape[:2]
    ids = np.arange(h * w, dtype=np.uint32).reshape(h, w)
    lower = ids if closed else ids[:-1]
    upper = np.roll(ids, -1, axis=0) if closed else ids[1:]
    a, b = lower[:, :-1], upper[:, :-1]
    faces = np.stack((a, b, a + 1, b, b + 1, a + 1), axis=-1).reshape(-1, 6)
    if not valid.all():
        bad = (~valid).astype(np.int32)
        integral = np.pad(bad.cumsum(0).cumsum(1), ((1, 0), (1, 0)))
        i, j = rows[:-1, None], rows[1:, None] + 1
        k, l = cols[:-1], cols[1:] + 1
        count = integral[j, l] - integral[j, k] - integral[i, l] + integral[i, k]
        if closed:
            count = np.vstack((count, np.zeros(w - 1)))
        faces = faces[count.ravel() == 0]
    faces = faces.reshape(-1, 3)
    vertices = q.reshape(-1, 3)
    normals = np.zeros_like(vertices)
    for start in range(0, len(faces), 100000):
        f = faces[start : start + 100000]
        x, y, z = vertices[f].transpose(1, 0, 2)
        n = np.cross(y - x, z - x)
        if (n[:, 2] <= 0).any():
            raise ValueError(
                "Folded or degenerate triangle. Check spacing and closure."
            )
        for corner in f.T:
            np.add.at(normals, corner, n)
    length = np.linalg.norm(normals, axis=1)
    keep = length > 0
    if not keep.any():
        raise ValueError("No complete CRG cells at the requested resolution")
    if not keep.all():
        vertices, normals, length = vertices[keep], normals[keep], length[keep]
        faces = (np.cumsum(keep, dtype=np.uint32) - 1)[faces]
    normals /= length[:, None]
    data = {"vertices": vertices, "normals": normals.astype("f"), "faces": faces}
    if residual_sigmas is not None:
        data["residual"] = sampled_residual[keep]
    if reference_z is not None:
        data["relative"] = (q[:, :, 2] - reference_z[rows, None]).ravel()[keep]
    return data


def _native_axes(road):
    a, b, c, d, du, dv = road.m[:6]
    u, v = (
        np.linspace(lo, hi, round((hi - lo) / step) + 1)
        for lo, hi, step in ((a, b, du), (c, d, dv))
    )
    return u, v


def _display_indices(road, u, v, spacing_u, spacing_v):
    du, dv = road.m[4:6]
    return axis(len(u), max(1, round(spacing_u / du))), axis(
        len(v), max(1, round(spacing_v / dv))
    )


def overview_bounds(road, spacing_u, spacing_v):
    """Reduce displayed knot bounds in strips without constructing a mesh."""
    u, v = _native_axes(road)
    rows, cols = _display_indices(road, u, v, spacing_u, spacing_v)
    u, v = u[rows], v[cols]
    low, high = np.full(3, np.inf), np.full(3, -np.inf)
    for start in range(0, len(u), 128):
        rows = u[start : start + 128]
        block = np.empty((len(rows), len(v), 3))
        road.lib.grid(road.cp, len(rows), len(v), rows, v, block)
        points = block[np.isfinite(block).all(axis=2)]
        if len(points):
            low = np.minimum(low, points.min(0))
            high = np.maximum(high, points.max(0))
    if not np.isfinite(low).all():
        raise ValueError("No valid CRG points for overview")
    return low, high


def native_grid(road):
    """Evaluate native knots in a single batch, preserving invalid elevations."""
    u, v = _native_axes(road)
    p = np.empty((len(u), len(v), 3))
    road.lib.grid(road.cp, len(u), len(v), u, v, p)
    return u, v, p


def sample_surface(road, spacing_u, spacing_v, relative=False, residual_scales=None):
    """Keep the final row and column even for nondivisible sampling strides."""
    u, v, p = native_grid(road)
    du, dv = road.m[4:6]
    reference = None
    if relative:
        if not v[0] <= 0 <= v[-1]:
            raise ValueError("Relative coloring requires v=0 within the CRG surface")
        center = np.empty((len(u), 1, 3))
        road.lib.grid(road.cp, len(u), 1, u, np.zeros(1), center)
        reference = center[:, 0, 2]
    rows, cols = _display_indices(road, u, v, spacing_u, spacing_v)
    sigmas = None
    if residual_scales is not None:
        sigmas = (residual_scales[0] / du, residual_scales[1] / dv)
    return mesh(
        p, rows, cols, bool(road.m[8]), reference_z=reference, residual_sigmas=sigmas
    )


def project_samples(road, xy):
    """Preserve XY and mark unsupported vertices with NaN, never extrapolate."""
    p = np.full((len(xy), 6), np.nan)
    p[:, :2] = xy
    road.lib.project(road.cp, len(p), p)
    a, b, c, d = road.m[:4]
    u, v, z, error = p[:, 2:].T
    valid = (
        np.isfinite(p).all(1)
        & (u >= a)
        & (u <= b)
        & (v >= c)
        & (v <= d)
        & (error <= 1e-5)
    )
    z[~valid] = np.nan
    return p


def project(road, xy):
    return project_samples(road, xy)[:, [0, 1, 4]]


def line_segments(road, xy, label):
    points = project(road, xy)
    pairs = np.stack((points[:-1], points[1:]), axis=1)
    valid = np.isfinite(pairs).all((1, 2))
    if not valid.all():
        logging.getLogger(__name__).warning(
            "%s: omitted %d of %d segments outside CRG coverage",
            label,
            (~valid).sum(),
            len(valid),
        )
    return pairs[valid].reshape(-1, 3)


def wall_segments(road, polygons, edges):
    """Drape physical XY corners, extending edge Z laterally for graphics only."""
    samples = project_samples(road, np.asarray(polygons).reshape(-1, 2))
    u, v, z = samples[:, 2:5].T
    a, b, right, left, _, dv = road.m[:6]
    missing = ~np.isfinite(z)
    if missing.any():
        logging.getLogger(__name__).warning(
            "Approximating graphical elevation for %d of %d wall corners outside CRG coverage",
            missing.sum(),
            len(samples),
        )
        if not np.isfinite(samples[:, 2:4]).all():
            raise ValueError("Cannot determine CRG stations for wall corners")
        # Batch each side independently. Only the query is clamped, never wall XY.
        for edge, side in ((right, v < right), (left, v > left)):
            indices = np.flatnonzero(missing & side)
            if len(indices):
                stations = np.clip(u[indices], a, b)
                xyz = np.empty((len(indices), 1, 3))
                road.lib.grid(
                    road.cp,
                    len(indices),
                    1,
                    stations,
                    np.array([edge], dtype=float),
                    xyz,
                )
                z[indices] = xyz[:, 0, 2]
        # If an edge contains holes, search inward for the closest valid knot.
        if not np.isfinite(z).all():
            lateral = np.linspace(right, left, round((left - right) / dv) + 1)
            for i in np.flatnonzero(~np.isfinite(z)):
                row = np.empty((1, len(lateral), 3))
                road.lib.grid(
                    road.cp, 1, len(lateral), np.clip(u[i : i + 1], a, b), lateral, row
                )
                valid = np.flatnonzero(np.isfinite(row[0, :, 2]))
                if not len(valid):
                    raise ValueError(f"No valid wall elevation at CRG station {u[i]}")
                nearest = valid[np.argmin(abs(lateral[valid] - v[i]))]
                z[i] = row[0, nearest, 2]
    base = samples[:, [0, 1, 4]].reshape(-1, 4, 3)
    boxes = np.concatenate((base, base + [0, 0, 1]), axis=1)
    return boxes[:, edges].reshape(-1, 3)
