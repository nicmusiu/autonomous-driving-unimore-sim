# Yas North OpenCRG visualization study

The [integrated 3D GUI](../../docs/crg-visualization.md) and this prototype now share the mesher, shader and elevation palette. The results below describe the standalone benchmark.

**Recommendation.** Use a static indexed mesh at 0.60 m along the road and 0.10 m across it. This retains the full lateral profile, costs 45.5 MiB of GPU buffers and keeps maximum sampled XYZ error below 3.3 mm. The prototype only reads local files. It has no connection to the simulator, controller, collision engine or Dymola.

## Reproduce from the repository root

Use the existing GUI environment (Python 3.12, NumPy, PySide6, pyqtgraph 0.14.0, PyOpenGL), a desktop OpenGL display, a C compiler and the [ASAM OpenCRG](https://www.asam.net/standards/detail/opencrg/) 1.2.0 distribution. Set base to its c-api/baselib directory. The first command below uses the local installation.

```bash
base="$HOME/Code/repo/vehicle-dynamics/ASAM_OpenCRG_BS_V1.2.0/c-api/baselib"
mkdir -p results/crg
cc -O3 -shared -fPIC -I"$base/inc" prototypes/crg/grid.c "$base"/src/*.c -lm -o results/crg/grid.so
.venv/bin/python -B prototypes/crg/road.py
.venv/bin/python -B prototypes/crg/view.py --color
.venv/bin/python -B prototypes/crg/view.py --plan --hard --color
.venv/bin/python -B prototypes/crg/view.py --row 6362 --wire --no-lines
.venv/bin/python -B -m unittest discover -s prototypes/crg -v
```

Left drag orbits, Ctrl-left drag or middle drag pans and wheel zooms. The yellow line follows v = 0, green follows the JSON racing line, white shows boundaries and optional red shows hard boundaries. Lines draw over the surface for inspection. Blue through green to orange indicates increasing absolute elevation. Use --snapshot results/crg/view.png for a PNG. Local previews are in results/crg/plan.png and results/crg/detail.png.

The builder defaults to assets/track/yas_marina_north.crg and scenarios/YasNorth/race_0m.json. Use --file, --track, --library and --output to override paths. --stride takes positive native sample counts in u and v. Final intervals shorten to retain both endpoints. --open leaves the seam unbridged. NPZ contains float64 XYZ, float32 unit normals, uint32 triangle triplets and separate overlay arrays. The viewer can run from a cache alone. The code targets this regular grid, with v = 0 at the middle column. Its closure tolerances and diagnostic cross-sections are specific to Yas North.

## Reader and file validation

[pycrg](https://pypi.org/project/pycrg/) offers unofficial Python bindings for dataset, contact point and coordinate operations. It is a candidate for interactive point queries. I did not benchmark it or verify wheel compatibility. For bulk evaluation I used the installed ASAM C sources with a small ctypes bridge. This avoids millions of Python calls and keeps decoding, heading integration and surface evaluation in the reference implementation. No custom parser or new runtime Python package is required. Build once per platform or generate caches offline. Linux was tested. Windows would need exported bridge symbols, a DLL build and a replacement for Linux resource accounting. Wireframe uses desktop polygon mode. Check redistribution terms before packaging the C library or assets.

The source SHA-256 is `7824e22e7763446ce7401e9d4bfa534ac8ff0faecba20863def0acb1c47067c1`. The file is 16,028,637 bytes. Its ASCII header ends at byte offset 7,597 exclusive. KRBI binary records hold big-endian IEEE float32 heading and 201 elevations, followed after the last record by 16 padding bytes. The initial heading slot is NaN, consistent with heading describing segments. All 3,985,428 elevation samples are finite. A separate payload check compared every native Z with C evaluation, with maximum difference below 6e-15 m.

* 19,828 stations from u = 0 to 2,974.05 m at 0.15 m intervals. The 201 lateral samples span −10 m right to +10 m left at 0.10 m intervals. u is horizontal reference distance. Heading runs counterclockwise from +X in radians. The C library integrates the heading series, with positive v to the left of travel. Reported reference curvature spans approximately −0.0122 to +0.0439 per metre.
* World limits in metres are X [−374.664, 313.094], Y [400.336, 1537.620], Z [2.928089, 13.456014]. No geographic datum was established. The zero reference Z, slope and bank fields coexist with absolute elevation profiles. Applying default C modifiers in a trial reset the start pose to the origin. The builder deliberately evaluates the loaded dataset without applying those modifiers.
* Native center grade ranges from −3.82% to +4.89%. Left-minus-right rise over 20 m ranges from −3.64% to +2.41%, median −1.48%. Across the central 4 m the range is −3.88% to +2.71%. These are secant crossfalls including surface detail. The largest adjacent lateral change is 58.7 mm over 100 mm near u = 945.6 m, v = 0.9 m. Such steep edges merit preservation. The file provides no semantic kerb labels.
* The endpoints are distinct. At v = 0 they are (12.202296, 572.586420, 3.074722) and (11.958077, 572.563661, 3.074581) m. Headings are 0.0904480 and 0.0904498 rad. The 0.245277 m gap is forward along travel. Maximum end-profile mismatch is 0.278 mm. ASAM flags the line as closable with extended u limits −0.122638 and 2974.17264 m. A final strip joins corresponding columns without moving samples, producing a visual loop of about 2974.295 m. That strip is interpolated. No measured surface exists inside the gap.
* Closure requires the C flag, forward direction, gaps below 0.31 m and profile mismatch below 1 mm. Triangles must face upward. Face cross products accumulate into area-weighted normals across shared edges including the seam. Failed or nonfinite samples invalidate every coarse cell covering them, including skipped interior knots. Unused vertices are removed. A missing endpoint prevents closure. Synthetic tests exercise these cases.

## Alignment with the simulator

I projected each unmodified JSON XY point through the ASAM inverse map, then checked domain membership and the XY round trip. Each series has 2,970 points.

| Series | Min / median / max v (m) | Outside measured domain |
|---|---|---:|
| Race | −3.71 / 0.18 / 3.32 | 0 |
| Left | 0.07 / 8.35 / 14.12 | 997 |
| Right | −18.40 / −5.24 / −0.21 | 532 |
| Hard left | 1.59 / 11.33 / 39.06 | 1,777 |
| Hard right | −55.52 / −7.06 / −1.16 | 1,116 |

The race starts at u = 20.678 m, v = −0.091 m. Its maximum round-trip residual was below 1e-12 m, a check of numerical inversion only. Coverage, consistent left/right signs and the plan overlay support a shared XY frame with different reference curves. The 20 m ribbon cannot cover all track limits. In 3D only segments with both endpoints supported receive road elevations. Plan mode projects all layers onto XY, including unsupported stretches. No offsets or rotations were fitted. JSON supplies no independent absolute Z check.

## Performance

Run on Core i9-14900HX, Mesa 25.2.8 Intel Graphics RPL-S, shared memory, 1280 × 720. One run per setting. Native C load, evaluation and JSON projection took 0.18–0.20 s separately. Mesh time includes topology and normals, excluding diagnostics, error analysis and disk I/O. CPU columns show retained mesh arrays and process peak RSS through construction. GPU figures sum allocated position, normal and index buffers (24 bytes per vertex and 12 per triangle). They exclude framebuffer, driver overhead and overlays. CPU/GPU figures cannot simply be added on unified memory. Optional RGBA adds 16 bytes per vertex. The viewer also holds host arrays and pyqtgraph may copy indices.

| u × v (m) | Vertices | Triangles | Build ms | CPU arrays / peak MiB | GPU MiB | Upload ms | FPS |
|---|---:|---:|---:|---:|---:|---:|---:|
| 1.50 × .50 | 81,344 | 158,720 | 60 | 4.6 / 202 | 3.7 | 0.79 | 1904 |
| .60 × .20 | 500,758 | 991,600 | 164 | 28.5 / 202 | 22.8 | 4.79 | 510 |
| .60 × .10 | 996,558 | 1,983,200 | 286 | 56.9 / 266 | 45.5 | 9.16 | 309 |
| .30 × .10 | 1,992,915 | 3,966,000 | 539 | 113.8 / 366 | 91.0 | 15.90 | 175 |
| .15 × .10 | 3,985,428 | 7,931,200 | 1069 | 227.6 / 610 | 182.0 | 32.60 | 96 |

Upload measures the first pyqtgraph buffer upload bracketed by glFinish, excluding shader compilation. FPS measures 60 synchronized GLViewWidget draws after five warmups, rotating the overview by 0.25 degrees per frame without swaps, vsync, telemetry, vehicle or overlays. These rates measure road rendering throughput. Displayed dashboard FPS remains unmeasured. The default mesh with lines reached 286 draws/s in a separate check.

| u × v (m) | Z RMS / p99 / max (mm) | XYZ RMS / p99 / max (mm) |
|---|---|---|
| 1.50 × .50 | 1.544 / 5.636 / 60.858 | 2.388 / 9.802 / 61.309 |
| .60 × .20 | .691 / .941 / 42.908 | .750 / 1.662 / 42.908 |
| .60 × .10 | .079 / .354 / 3.124 | .283 / 1.190 / 3.269 |
| .30 × .10 | .033 / .094 / 2.008 | .074 / .331 / 2.009 |
| .15 × .10 | 0 / 0 / 0 | 0 / 0 / 0 |

Errors compare each native XYZ knot with barycentric interpolation at the same UV using the rendered diagonal, before float32 upload. They exclude the seam, between-knot variation and normal errors. The .60 × .20 peak occurs at u = 954.30 m and v = 1.10 m. Uniform longitudinal decimation with native lateral detail is sufficient for a roughly 4 mm sampled tolerance here. If memory is tighter, refine coarse patches using maximum XYZ residual and normal-angle change at kerbs and banking transitions. Share edge samples between patches to avoid cracks. Adaptive performance was not measured.

```bash
for pair in '10 5' '4 2' '4 1' '2 1' '1 1'; do
    set -- $pair
    file="results/crg/$1-$2.npz"
    .venv/bin/python -B prototypes/crg/road.py --stride "$@" --output "$file"
    .venv/bin/python -B prototypes/crg/view.py "$file" --bench --no-lines
done
```

## GUI integration

The [dashboard implementation and measurements](../../docs/crg-visualization.md) supersede the original integration proposal. The standalone source and the FMU's `../FmuData/Track/Road.crg` matched the SHA-256 above during validation. Check both files again after any asset update. The GUI reads the configured CRG directly and needs no cached NPZ.

### Residual grayscale

From the repository root, cache the native-resolution residuals and display them with the same unlit linear grayscale as the 3D GUI. The standalone viewer also displays a signed colorbar.

```bash
.venv/bin/python -B prototypes/crg/road.py --residual --output results/crg/residual.npz
.venv/bin/python -B prototypes/crg/view.py results/crg/residual.npz --residual --row 6362
```

Both commands read the GUI settings in `config/simulation.yaml`. Rebuild after changing either Gaussian scale. Changing `residual_range_mm` only requires reopening the viewer. At the default range, depressions of 30 mm or more are white, zero is medium grey and bumps of 30 mm or more are black.
