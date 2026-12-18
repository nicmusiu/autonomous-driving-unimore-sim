# OpenCRG vehicle initialization

## Setup

Select `models/a2rl/model.yaml` in `config/simulation.yaml`. Run these build commands from the repository root. On Linux, set `base` to the ASAM OpenCRG 1.2.0 distribution's `c-api/baselib` directory. Build the existing batch bridge once per platform.

```sh
mkdir -p results/crg
cc -O3 -shared -fPIC -I"$base/inc" prototypes/crg/grid.c "$base"/src/*.c -lm -o results/crg/grid.so
python run_simulator.py --no-telemetry --no-real-time --csv results/run.csv
```

The example requires local FMU, track JSON, CRG and tire assets. The library setting points to the compiled bridge, which exports road_open, project and grid. The bridge uses the official C evaluator with the original file coordinates. It shares no handles with Dymola. The simulator builds no visualization mesh. The [3D GUI](crg-visualization.md) opens a separate dataset in its own process.

Keep `initial_pose` and the model selection in the simulation YAML. The [A2RL profile](../config/models/a2rl/model.yaml) contains the resource bindings.

```yaml
fmu_path: ../../../a2rl_collisions_ports_v0.fmu
external_resources:
  working_directory: ../../..
  tire_directory: ../../../../FmuData/a2rl/TirFiles/SelectedTir
crg:
  road_file: ../../../../FmuData/Track/Road.crg
  library: ../../../results/crg/grid.so
```

These paths resolve from the vehicle YAML directory. The working directory applies to filenames embedded in the binary. Choose a reference index with stored heading or specify a global `initial_pose: {x: ..., y: ..., yaw: ...}` in metres and radians. Self-contained flat-road profiles omit the road, calibration and external resources sections.

In the vehicle YAML, `crg_calibration.fmu_road` records the literal filename used by the export, including its working-directory convention. The simulator checks file identity against `road_file` before loading. A second copy fails even with identical contents. This is a declared FMU binding. When changing exports, verify the embedded filename, the four tire files and the chassis calibration. The simulator cannot inspect a binary-only FMU's private road selection. Keep the files unchanged for the duration of a run.

The example's `crg_calibration` supplies measured total mass, longitudinal CoM, left front and rear hub XYZ and outward contact offsets at initialization. Right hubs are mirrored. The controller's nominal geometry is unchanged. The solver reads UNLOADED_RADIUS and VERTICAL_STIFFNESS from FL.tir, FR.tir, RL.tir and RR.tir. The model's `parameters` map contains exact FMU names for longitudinal station, lateral displacement, yaw, height, pitch, roll, velocity and gear.

## Semantics

Global XY identifies the chassis origin's road footprint near the front axle. Increasing station follows the road, lateral displacement is positive left and height follows the surface normal. Yaw is positive left, pitch positive nose down and roll positive right side down. The local tangent basis comes from native spacing differences. Static axle load estimates and the four local contact heights determine a small-angle least-squares chassis fit. A final rotation accounts for the projected bearing of the pitched chassis. See the [original derivation](../prototypes/crg/INITIALIZATION.md).

Startup writes only the six pose values. Manual and failure resets project the last finite CoM onto the racing line and run the same conversion. The existing standstill and first gear reset behavior remains. Controller resets and fault recovery retain the existing communication and acquisition clocks. Invalid projections, missing elevation, inconsistent parameters or a fit that predicts a tire above the road are errors. An invalid target is rejected before the current FMU is closed. A faulted FMU stays paused for another request. There is no fallback to Cartesian parameters.

One native dataset is held for the run, including reset retries. The bridge's global release routine limits the initializer to one active dataset per process. The vehicle FMU still owns its own road data and can reload it on replacement. Only startup and reset invoke the Python calculator.

## Yas North validation

Local Linux tests used the 770.32 kg A2RL collision-port export, matching Yas North CRG and race_0m.json, with 1 ms FMI steps. Every one of 2,970 racing-line targets converted successfully. Ten sites were initialized in the actual FMU, sampling all four normal loads, body accelerations, damper travel and chassis transform every millisecond for one second with zero throttle and brakes. Grade and crossfall are local slopes at the footprint. The force column is the minimum over all four tires and all samples.

| Index | Grade % | Crossfall % | Min load N | Peak absolute vertical acceleration m/s² | Peak damper travel mm |
|---:|---:|---:|---:|---:|---:|
| 0 | −0.091 | −1.870 | 1405 | 0.893 | 5.19 |
| 500 | 4.000 | −3.137 | 1345 | 0.867 | 5.28 |
| 525 | 4.855 | −2.115 | 1205 | 0.802 | 5.74 |
| 652 | 1.545 | 2.584 | 417 | 0.928 | 7.59 |
| 802 | −1.444 | 2.725 | 1431 | 0.876 | 5.28 |
| 883 | −3.755 | −1.195 | 1319 | 0.850 | 5.57 |
| 1246 | 0.763 | −3.882 | 1401 | 0.875 | 5.24 |
| 1250 | 0.363 | −3.824 | 1361 | 0.854 | 5.21 |
| 2100 | −0.338 | −2.417 | 1387 | 0.872 | 5.21 |
| 2800 | −1.685 | −1.840 | 1432 | 0.882 | 5.28 |

Maximum initial chassis XY distance from the requested footprint was 1.38 mm including the horizontal component of the normal. Maximum bearing error was 0.00191 rad. Total loads settled to 7.54–7.58 kN. Vertical acceleration magnitude at one second was below 0.003 m/s². Index 652 had the largest four-contact fit residual (5.91 mm) and significant initial diagonal imbalance (417, 2882, 3575, 846 N). The method estimates a starting pose. It cannot guarantee static equilibrium on twisted surfaces, kerbs, holes or steep transitions. Recalibrate when changing geometry, tire data or the suspension start state.

Index 0 reproduced the prototype values exactly in the order s, w, yaw, height, pitch, roll.

```text
20.678344429592457  -0.09081547894091642  -0.009770863244894968
0.02589649875037646  0.008807492656787066  -0.00014633527576592823
```

* At index 0 the chassis Z was 3.112892 m and CoM Z 3.423695 m over a 3.087000 m surface. Initial loads were 1645, 1596, 2138 and 2197 N. The 10 s hold with brake 0.01 on each wheel drifted 22 mm. After 1 s settling and 4 s at throttle 0.30, forward speed reached 9.31 m/s and CoM displacement was 19.29 m. Contact Z agreed with independent CRG samples within 0.5 µm at 10 ms intervals.
* One 4 s simulator run received scripted reset requests at 0.8, 1.6, 2.399 and 3.199 s. The third followed an injected FMI step exception on a real instance. Four real replacements succeeded with positive loads and one dataset open. The test exercised the runtime callback without the dashboard. The failure was injected to make the recovery test repeatable.
* Pure Pursuit, proportional speed control and automatic gears completed full laps unpaced with telemetry, opponents and walls disabled in temporary test YAML. At 14 m/s target and 4 m lookahead, successive racing-line wraps were approximately 0.72 and 227.68 s. All 238,000 steps completed. At 20 ms acquisition the minimum tire load was 768 N and maximum absolute lateral error 0.927 m. With 8 m lookahead, 20 and 14 m/s target runs also completed laps but logged transient zero wheel loads near station 2520 m in a tight corner. These results do not validate the default 36.67 m/s race settings. A separate 1 s startup smoke test used the configured collision settings and default controller settings.
* The synthetic regression suite covers flat and CRG configuration, rotated-plane geometry, unsupported coordinates, cleanup, repeated reset and fault retry. The optional local flat FMU metadata test was skipped because its archive was absent. The real Yas North tests still ran. Dymola's existing Q_FZ1 tire warnings persisted.

## Cost

Measured on an i9-14900HX. Ten warm-cache opens including tire loading, dataset parsing and the first pose took a median 27.4 ms. A separate first run took 36.3 ms. Resident memory grew about 16.2 MiB across road open and first evaluation (Linux VmRSS, excluding the FMU). Across 2,970 poses the median calculation took 0.129 ms and p95 was 0.140 ms. Four in-run resets spent 0.287–0.370 ms converting poses, compared with approximately 315 ms replacing the FMU. The existing flat mapping took about 0.1 µs per call.

Four alternating pairs of 5 s runs compared this integration with identical six parameters supplied in advance through the old startup path. The original XY-as-station mapping fails on this road. Mean loop times were 234.9 µs integrated and 234.8 µs precomputed. Mean doStep times were 213.4 and 212.9 µs. Differences fall within run-to-run variation. There are zero extra CRG evaluations during ordinary steps. CSV headers, commands, trajectories and other acquired values matched exactly in the paired comparison after removing the timing column.

## Repeat the checks

Use the setup above. For another site, change the index below. The standalone validation commands use the same solver and the local A2RL FMU. Full laps use run_simulator.py with a temporary copy of the simulation YAML, the settings listed above, 238 s duration and the `collision` block omitted. Resolve paths from that copy.

```sh
python -B -m prototypes.crg.pose --index 0
python -B -m prototypes.crg.validate hold
python -B -m prototypes.crg.validate drive
QT_QPA_PLATFORM=offscreen python -B -m unittest discover -s tests -v
```
