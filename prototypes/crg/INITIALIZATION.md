# A2RL initialization on Yas North

This records the original standalone investigation. The [integrated simulator](../../docs/crg-initialization.md) now uses the same calculation at startup and reset.

## Diagnosis

The FMU needs road coordinates. The original run used the flat-road mapping in simulator/vehicle_run.py, which passes global X, Y and yaw directly. At race_0m.json index 0 the second value becomes a lateral displacement of 574.363 m on a grid extending only ±10 m. The fitted road-relative start fixes this externally. No Dymola re-export is required for this case.

The local and sibling standalone archives both have SHA-256 90b3308c484d6a74dd0d8e1e1c644e1948dea373b590d240b35e75dc98a0441f. The FMU references ../FmuData/Track/Road.crg, identical to the visualization source (SHA-256 7824e22e7763446ce7401e9d4bfa534ac8ff0faecba20863def0acb1c47067c1). The generated source also references Road.mat. No road or model files were changed.

* Control run using ../fmu-test/sim.py with plotting stripped because matplotlib was unavailable, same FMI setup and 1 ms step. The archive defaults completed 10 s at the CRG start. This workflow by itself does not request the simulator's starting point.
* Replaying the configured overrides in the standalone probe completed initialization at chassis XYZ (−6.99370, 1147.56529, 2.95991) m. Hubs were near Z 3.236 m, while reported front contacts were at 10.650 and 10.679 m and rear contacts at 5.494 and 5.493 m. This invalid start produced FL/FR/RL/RR loads 1613941, 1619874, 624562, 624485 N and body sensor acceleration (−16168, 418787, −348971) m/s². After one step the front right load exceeded 15 MN.
* During the second step, from 0.001 to 0.002 s, Dymola reported repeated Newton failures, including simulation.nonlinear[3], followed by event updating failure, dsblock_ QiErr = 1 and fmi2DoStep status 3. The four missing Q_FZ1 tire warnings also occur on successful runs. They do not explain this difference.
* Changing only s, w and yaw to the projected coordinates and simple heading difference (−0.0099339321 rad) completed 2 s. Initial load sum 13.03 kN and peak vertical acceleration 3.672 m/s² motivated a separate ride-height adjustment. This isolates the coordinate error from suspension settling.

## Externally writable values

FMI 2.0 Co-Simulation, Dymola 2024x, 1 ms explicit Euler. Set these parameters after setupExperiment and before enterInitializationMode. The first seven are fixed Real parameters. Gear is a tunable integer. Units follow the exported descriptions, generated parameter declarations and measured pose. Several XML unit attributes are empty.

| Name | Convention | Archive | Failed start | Recommended |
|---|---|---:|---:|---:|
| vehicle.s_start | m along CRG from origin | 0 | 32.804359265 | 20.678344430 |
| vehicle.w_start | m left of reference | 0 | 574.363254280 | −0.090815479 |
| vehicle.motion.yaw_start | rad about road up, left positive | 0 | 0.080483184 | −0.009770863 |
| vehicle.motion.h_start | m along normal to chassis origin | 0.020 | 0.020 | 0.025896499 |
| vehicle.motion.pitch_start | rad relative to road, nose down positive | 0.00872664626 | same | 0.008807493 |
| vehicle.motion.roll_start | rad relative to road, right down positive | 0 | 0 | −0.000146335 |
| vehicle.v_start | m/s forward along vehicle heading | 0 | 0 | 0 |
| vehicle.initialGear | gear number | 1 | 1 | 1 |

Run the pose command below to generate `results/pose/start.json` at full precision. It overrides only the six pose values. The test also commands gear input 1. No separate writable world XYZ, world attitude, lateral velocity or independent wheel normal load starts were found. vehicle.motion.s_start, w_start and v_start under that prefix are local copies. road.s_start is a local guess. Initial longitudinal, lateral and vertical sensor velocities measured zero.

Suspension linkage geometry and the tire model determine contact. All four damperModel.s_rel values start essentially at zero. The exported vehicle.{frontAxle,rearAxle}.{leftLinkage,rightLinkage}.rockerPushrod.pushrod.rod1Compliance.y_start parameters are zero initial compliance displacements. The corresponding inboardSuspension.{leftDamper,rightDamper}.damperModel.initialDamping and damping_start parameters are true and zero. These are component settings, not direct corner-load controls. All stayed unchanged. To prescribe independent lateral speed or initialize the suspension in exact static equilibrium, expose a lateral velocity start or add consistent trim equations for free suspension states and tire preload in Dymola, then re-export. Avoid simultaneously fixing dependent positions and loads.

## Geometry and fit

The intended reference is the road footprint of vehicle.motion.chassisFrame near the front axle, as selected by the simulator mapping. The racing-line JSON does not establish a separate CoM convention. If targeting the CoM, solve for a different chassis footprint using the rotated CoM offset. The calculation uses the official ASAM bridge directly, with no mesh dependency.

At X 32.804359265, Y 574.363254280 m, target bearing 0.080483184 rad, OpenCRG gives Z 3.087000172 m. Centered differences over one native increment on each side give local increasing-u heading 0.090417116 rad, longitudinal grade −0.090680% and leftward crossfall −1.870319% (bank approximately −1.0715°). The unit normal is (−0.000786, 0.018705, 0.999825). These values describe the local surface. The FMU already supplies its orientation.

Geometry was measured from the default initialized FMU using chassisFrame.R.T times world hub or CoM displacement. In chassis metres the front hubs are (0.000311, ±0.787756, 0.276627), rear (−3.115143, ±0.747005, 0.246872), total CoM (−1.776229, 0, 0.293971). Mass is 770.32 kg. These are specific to this export and its untrimmed initial suspension. Do not substitute the example vehicle YAML.

1. Split normal weight using axle lever arms and equal left/right static loads. With g = 9.81 m/s² the estimates are 1624 N per front and 2154 N per rear tire. The SelectedTir files give free radii 0.3109 / 0.3092 m and vertical stiffness 208463.3 / 243199.5 N/m front/rear. Linear loaded radius estimates are 0.303112 / 0.300342 m.
2. Project the four hub offsets onto the local tangent basis. Include measured outward hub-to-contact lateral shifts of 19.45 / 10.26 mm from the initial FMU, and project the loaded radii accordingly. Query the actual CRG under those estimated contacts. Fit h − x·pitch + y·roll by least squares to the required normal hub heights minus chassis-local hub Z. This small-angle estimate accounts for nonplanarity. It does not solve the nonlinear suspension equilibrium.
3. Solve for relative yaw so the pitched forward vector in the banked road frame projects onto the requested world bearing. The predicted origin is road XYZ plus h times the unit normal. Measured chassis XYZ was (32.804339, 574.363739, 3.112892) m, totalMass.r_cm_0 was (31.036279, 574.226724, 3.423695) m. Measured world yaw, pitch, roll from the chassis rotation were 0.080465175, 0.009513284, −0.018856058 rad. Residual yaw error was 0.000018 rad. The normal accounts for the submillimetre horizontal shift.

| Wheel | CRG Z vertically below hub (m) | CRG Z at actual contact (m) | Initial normal force (N) | At 1 s unbraked (N) |
|---|---:|---:|---:|---:|
| FL | 3.072186 | 3.071923 | 1645 | 1659 |
| FR | 3.101660 | 3.102141 | 1596 | 1588 |
| RL | 3.074982 | 3.074891 | 2138 | 2147 |
| RR | 3.103386 | 3.103693 | 2197 | 2159 |

## Validation and limitations

All calibrated cases initialized with four loaded tires. Initial total 7576 N was within 0.3% of estimated normal weight 7556 N. Peak absolute body sensor acceleration components during unbraked settling were 1.012, 0.126, 0.893 m/s². At 1 s vertical acceleration was about 0.00017 m/s². Damper relative travel settled near +2.03, +2.06, −4.99, −5.03 mm. Peak magnitude was 5.20 mm or less at rest. These are relative damper movements, not wheel travel or certified bump-stop margins.

| Test | Result |
|---|---|
| 10 s unbraked, zero throttle | Stable vertical response. CoM moved 0.162 m, final forward speed 0.0265 m/s. |
| 10 s with brake input 0.01 on each wheel | CoM moved 0.0222 m, final forward speed −0.00218 m/s. Loads stayed between 1423 and 2226 N. Small creep remains. |
| 1 s settling then 4 s at throttle 0.30, gear 1, zero steering | 19.293 m CoM displacement, final forward speed 9.312 m/s. Loads 1405–2334 N, peak damper movement 5.80 mm or less. |

All states listed in the probe were checked for finiteness each millisecond. Independent ASAM evaluation at the four FMU contact XY positions every 10 ms during the drive differed from contact Z by at most 4.44e−7 m. The run covers the opening straight only. Exact standstill and full-lap behavior are unverified. Any future simulator change must convert world poses for both startup and resets. No simulator path was changed here.

## Reproduce

From the repository root, build results/crg/grid.so following README.md in this directory. Keep the FMU and its relative ../FmuData paths in place. The validator uses the existing FMUWrapper solely for FMI lifecycle and batched access. It does not start the simulator or GUI.

```bash
.venv/bin/python -B -m prototypes.crg.pose
for case in default only rest hold drive; do
    .venv/bin/python -B -m prototypes.crg.validate "$case"
done
# Intentional reproduction, expected to exit with an FMI error
.venv/bin/python -B -m prototypes.crg.validate original
```

The pose command accepts --road, --track, --index, --tir, --library and --output. Input JSON yaw must be radians. The validator accepts --pose for a calibrated JSON file. Its original and only comparisons always use Yas North index 0. The FMU reads its own fixed road path. Choosing a different utility input does not retarget it. Use matching assets and validate again for other starts or exports. Run one case per process. Local results/pose/*.npz contain signal names and samples starting at t = 0, spaced by 1 ms. The original case preserves the two successful samples.
