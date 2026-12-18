# OpenCRG in the 3D dashboard

## Run

Select `models/a2rl/model.yaml` in the simulation YAML. Build the [existing OpenCRG bridge](crg-initialization.md#setup) and use the same simulation YAML for both processes. Launch each command in its own terminal from the checkout root.

```sh
python run_gui.py --config config/simulation.yaml
python run_simulator.py --config config/simulation.yaml
```

With `gui.view_mode: "3D"` and `crg` present in the selected model YAML, the dashboard opens `crg.road_file` with `crg.library` in the GUI process. An inaccessible or invalid road fails explicitly. Omit `crg` for the existing flat display. The 2D dashboard never opens the road. No NPZ or standalone generation step is needed.

| GUI setting | Meaning |
|---|---|
| `road_spacing_u`, `road_spacing_v` | Positive metres, defaults 0.60 and 0.10. Rounded to the nearest positive native sample stride, preserving endpoints. |
| `road_color: none` | Hide the road and ignore wireframe. Keep the CRG open for projected lines, walls and opponent poses. Vehicle pose, trail and camera controls are unchanged. |
| `road_wireframe` | Set to `true` for semi-transparent dark triangle edges over any filled mode. Default `false`. |
| `road_color: standard` | Lit gray surface. |
| `road_color: absolute` | Blue through green to orange over the displayed world Z range. |
| `road_color: relative` | Color by Z(u,v) minus Z(u,0) using symmetric limits about zero. This reveals crossfall and local features. Gray indicates missing reference height. Requires v = 0 inside the grid. Geometry is unchanged. |
| `road_color: residual` | Signed local height difference from a smoothed reference. Depressions appear lighter, zero is medium grey and raised features appear darker. |
| `residual_sigma_u`, `residual_sigma_v` | Gaussian standard deviations in metres, default 1.50 along the road and 0.40 across it. Each must be positive. |
| `residual_range_mm` | Positive half-range in millimetres. The default 30 maps −30 mm to white and +30 mm to black, saturating beyond the endpoints. |
| `mesh_com_z` | Optional initialized CoM height in chassis coordinates, in metres. In CRG mode this enables wheel registration with the model's measured initial hub offsets. Without it the original rigid CAD mounts are retained. |

## Wireframe and hidden surface

Choose these settings under `gui` and restart the dashboard. For example, use the following to inspect local height differences and triangulation together.

```yaml
gui:
  view_mode: "3D"
  road_color: residual
  road_wireframe: true
```

The desktop OpenGL overlay draws the existing indexed triangles again as one-pixel lines with 14% opacity per pass. The fill has a depth bias. Edges are depth tested without writing depth so projected lines can still draw. No extra geometry is built or uploaded. On Yas North, close views resolve the triangles across kerbs and pale depressions. Edges have low contrast on near-black bumps and merge at wide zoom. Turn off the overlay to read the grayscale values.

With `none`, the GUI skips the mesh, normals, coloring and road GPU buffers. To preserve the overview camera, initialization reads display knots in strips of up to 128 rows and retains only bounds. On incomplete roads, isolated valid knots may contribute to those bounds even if no complete triangle touches them. The CRG dataset and projected line and wall buffers remain allocated. Neither switch changes FMU initialization or contact geometry.

### Yas North viewport measurements

Mesa Intel Graphics (RPL-S), 1440 × 810, default 0.60 × 0.10 m sampling. Each combination ran in a fresh process. Times below are medians of 30 synchronized OpenGL viewport draws after five warmups while rotating around a kerb. These exclude telemetry, the FMU, dashboard panels and display refresh limits.

| Mode | Fill only (ms) | Wireframe requested (ms) | Road buffers (MiB) |
|---|---:|---:|---:|
| none | 1.03 | 1.03 | 0 |
| standard | 4.29 | 10.02 | 45.51 |
| absolute | 4.28 | 10.40 | 60.71 |
| relative | 4.15 | 10.44 | 60.71 |
| residual | 4.43 | 10.08 | 60.71 |

With wireframe off, elapsed time from opening the CRG through the first synchronized scene display fell from 1.94 s for standard to 1.54 s for none. Process RSS at that point fell from 391.6 to 335.3 MiB. GPU buffer sizes count static road buffers only and can overlap RSS on integrated graphics. These are single-run startup measurements. All ten combinations retained the same overview center and 5,938 wall boxes, with no OpenGL errors.

## Diagnosis and coordinate frames

The FMU exports absolute totalMass.r_cm_0 XYZ. Its chassis matrix maps world to local, so the existing telemetry mapping transposes it. The view applies that rotation and absolute translation once to the vehicle. At Yas North index 0 the road is at 3.087000 m, chassis origin at 3.112892 m and CoM at 3.423695 m. Previously, the rendered track, wall bases, planar opponents and overview target all used Z = 0. That discrepancy changes with location. Adding the road height to vehicle telemetry would double it.

The scaled CAD body's existing ground registration places its floor at about −0.294 m relative to the CoM, consistent with the measured chassis-local CoM Z of 0.293971068 m. Keep that body registration. The tire centers in the OBJ were nearly level at −4.44 mm front and −3.50 mm rear. The FMU's initialized chassis-local hub heights are 276.627 and 246.872 mm, giving CoM-relative heights of −17.344 and −47.099 mm. The previous mounts were high by 12.9 and 43.6 mm. Each rim and tread now rotates about its own CAD center, translated to the corresponding measured hub minus the CoM. The right side mirrors the left. Recalibrate these measurements when changing vehicles.

The trail already uses measured XYZ and breaks at reset generations, reversed time or missing coordinates. Follow and ego targets use the live absolute CoM. Ego mode preserves orbit relative to heading. Overview targets the road's elevation midpoint. Moving opponents have planar poses only. Their GUI transforms use the local tangent and a contact plane derived from their rigid tire bottoms. Unsupported opponents are hidden. The ego pose is never snapped to any road or adjusted by a suspension estimate.

## Static geometry and coverage

`visualization/road_surface.py` and `visualization/road_item.py` share the prototype's native sampling, triangular mesh, area-weighted normals, shader and palette. Scene construction generates the road and overlay geometry once. The item uploads float32 positions and normals and uint32 indices once when its GL context initializes. Polygon depth bias separates coplanar linework without changing XYZ. No geometry rebuild occurs on motion, camera changes or reset. Native data stays available for moving opponents only. No FMU step, collision, controller or telemetry computation changed.

At the default resolution Yas North uses 996,558 vertices and 1,983,200 triangles. Geometry buffers occupy 45.5 MiB. RGBA coloring adds 15.2 MiB. The native grid stays in the GUI process during construction and its intermediate XYZ array is discarded afterward. Coarse cells covering invalid native samples are removed. A final interpolated strip bridges the surveyed endpoint gap only when the ASAM closure flag, forward direction, small gap and matching profiles pass the prototype checks. These thresholds were validated on Yas North.

Line endpoints retain JSON XY. Both endpoints need valid projections. All 2,969 racing-line segments were supported. Of 2,969 segments on each boundary, 1,004 left and 541 right were omitted. These are track markings, separate from the complete collision wall outlines.

### Wall coverage

All 5,938 collision boxes are drawn with their original XY footprints and 1 m vertical edges. The 11,314 corners with valid measurements keep their original Z. For the other 12,438 corners, the renderer samples the nearest lateral boundary at the corner's longitudinal station, holding its elevation constant beyond the edge. **Outside the CRG domain these heights are graphical approximations.** No crossfall is extended into unmeasured terrain. If an edge sample is missing the closest valid lateral knot in that row is used. A missing station or a row with no supported heights produces an explicit error. The physical collision solver never sees these heights.

Holding edge height gives a continuous transition at both lateral limits. The Yas North check preserved all XY and measured Z values exactly. Neighboring corners coincident within one micrometre in XY agreed in height to within 9 nanometres. Overlapping rectangular wall ends have distinct corners and can differ slightly on slopes. Each of the four modes produced 142,512 finite wall vertices (5,938 × 12 edges × 2) in one 1,710,144 byte OpenGL position buffer. Verified with the real dashboard scene and no GL errors.

### Residual preprocessing

The standalone viewer’s colorbar shows the signed range in millimetres. RGB intensity decreases linearly from 1 to 0 across this range, reaching 0.5 at zero. Residual mode uses unlit vertex colors so that surface orientation cannot change the indicated height. The other modes retain directional lighting.

Set `gui.road_color` to `residual` in the simulation YAML and restart the GUI. Standard remains the default. The native elevation minus a separable Gaussian smooth in u and v suppresses overall height, grade and banking. Larger smoothing scales retain broader features in the residual. Smaller scales isolate sharper features. The defaults correspond to 10 and 4 native intervals on Yas North. The Gaussian kernel extends to three standard deviations on each axis, limited by grid size. A verified closed seam wraps longitudinally. Odd reflection at open edges continues linear trends. Missing samples are interpolated only in the temporary reference, leaving mesh holes intact.

Smoothing and subtraction use all 3,985,428 native samples before selecting display vertices. Very narrow features can still fall between displayed vertices. Reduce `road_spacing_u` or `road_spacing_v` for closer inspection. The residual is a scale-dependent visualization of the source profile, not a classification of kerbs or a change to the physical surface. At default spacing the displayed values ranged from −51.6 to +58.3 mm with 0.032% at or beyond the palette limits. The 996,558 absolute vertices, normals and 1,983,200 triangles matched standard mode exactly.

### Wall and residual benchmark

The following measurements supersede the partial-wall results below. Each column represents one complete live simulator and GUI run with the same 1168 × 594 viewport, 30 Hz timer, collision scenario, telemetry and runtime reset. The old GUI omitted 3,340 wall boxes. All runs simulated 20 seconds, completed the reset and used the same target speed and lookahead as the original benchmark.

| Measurement | Previous standard | All walls, standard | All walls, residual |
|---|---:|---:|---:|
| Dashboard startup through first readback | 1.860 s | 1.895 s | 2.004 s |
| GUI RSS at end | 411.7 MiB | 415.1 MiB | 429.1 MiB |
| GUI DRM resident memory | 172.7 MiB | 170.7 MiB | 190.8 MiB |
| Viewport paints/s | 30.82 | 30.35 | 29.93 |
| Mean synchronized paint | 25.35 ms | 25.00 ms | 25.25 ms |
| p95 synchronized paint | 27.62 ms | 27.00 ms | 27.14 ms |
| Simulator loop real-time factor | 3.057× | 3.076× | 3.068× |

The additional wall vertices require 939 KiB of buffer space. Residual mode adds 15.2 MiB of RGBA data over standard. Total DRM residency includes driver allocations and can fluctuate by several MiB on the shared-memory GPU. The small paint-time differences are within observed variation. Two additional paired native sampling and mesh builds took 402–403 ms for standard and 496 ms for residual. All filtering, wall extension and color assignment occur once at GUI startup.

## Real FMU alignment checks

Ten locations used recorded FMU startup and settled states from indices 0, 500, 525, 652, 802, 883, 1246, 1250, 2100 and 2800. They span grades −3.76% to +4.85% and crossfall −3.88% to +2.72%. The check transformed each wheel pivot through its actual Qt item and vehicle matrices and compared it with the corresponding FMU world hub. Initial vertical differences were under 0.002 mm at every site. At index 0 the rendered hub Z values were 3.374602, 3.404307, 3.375260 and 3.403428 m, with about 302, 303, 300 and 300 mm clearance from the surface directly below the hubs.

A separate 238 s run with Pure Pursuit, 14 m/s target, 4 m lookahead and no collision scenario recorded 11,901 samples at 20 ms over a full lap. Replaying all samples yielded a 95th percentile absolute hub Z error of 6.08 mm and a maximum of 9.16 mm. The rigid CAD uses fixed initialized offsets. Suspension travel, camber and loaded tire deformation are absent. The CAD tire radius is approximately 310 mm so the lower tread can intersect the road. These residuals cannot be corrected by moving the vehicle root.

Independent Z queries at FMU contact XY gave 0.081 mm absolute error at p95 and 7.99 mm maximum. This comparison uses the native road, separate from the mesh approximation and hub comparison. Four of 47,604 contacts lay in the 0.245 m closure gap beyond the native u range and were excluded. The standalone mesher check at the default spacing reported 0.079 mm RMS and 3.124 mm maximum Z error at measured knots. No extra production logging signals were enabled.

## Original dashboard benchmark with partial wall coverage

Linux, Intel i9-14900HX, Mesa Intel RPL-S shared-memory GPU. Before and after used the GUI and actual FMU as separate concurrent processes, telemetry, collision walls, opponents, one runtime reset, 20 s unpaced simulation, 1 ms steps, 14 m/s target, 4 m lookahead, and a 30 Hz dashboard timer. Both finished at generation 1. Each value is one run at 1168 × 594 GL viewport resolution. Initialization includes dashboard construction and the first framebuffer read. Paint time includes a diagnostic glFinish. Rates count viewport paints during the active telemetry interval. The timer limits displayed FPS.

| Measurement | Previous flat environment | Integrated standard surface |
|---|---:|---:|
| Dashboard initialization | 1.455 s | 1.871 s |
| Viewport paints/s | 30.84 | 31.04 |
| Mean GL paint | 23.12 ms | 24.83 ms |
| p95 GL paint | 25.57 ms | 26.87 ms |
| GUI resident memory at end | 323.1 MiB | 415.9 MiB |
| Simulator peak RSS sampled every 40 ms | 616.1 MiB | 615.9 MiB |
| GUI DRM resident memory | 124.5 MiB | 168.6 MiB |
| Simulator loop real-time factor | 3.145× | 3.072× |
| FMU doStep real-time factor | 4.453× | 4.355× |

DRM memory counts one unique client from Linux fdinfo, including driver allocations. Shared memory can overlap RSS. The loop factor varies with scheduling under concurrent load. No extra road queries were added to the simulation thread. Instrumented replays counted one mesh upload per viewport in each of the three color modes and no GL errors.

Missing diffuse images in the supplied OBJ material directory cause the existing material-color fallback.
