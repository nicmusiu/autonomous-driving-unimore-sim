# Static track data

The `scenarios/` package contains `TrackData` in `track.py` and the JSON loader in `track_loader.py`. It depends on NumPy and the Python standard library. A local, authorized Marzaglia source can be placed at `scenarios/Marzaglia/center.json`. Track JSON files under scenario subdirectories are ignored by Git and excluded from distribution packages.

## JSON format

| JSON field | `TrackData` field | Type and units |
| --- | --- | --- |
| `X`, `Y` | `x`, `y` | Required arrays of reference coordinates in metres, at least two points |
| `Xl`, `Yl` | `x_left`, `y_left` | Required arrays of left boundary coordinates in metres |
| `Xr`, `Yr` | `x_right`, `y_right` | Required arrays of right boundary coordinates in metres |
| `name` | `name` | Optional string |
| `Yaw` | `yaw` | Optional heading array, stored in radians |
| `S` | `s` | Optional nondecreasing longitudinal distance array in metres |
| `ds` | `ds` | Optional positive scalar spacing in metres |
| `speed_profiles.<key>.vx` | `v_ref` | Optional selected speed array, stored in metres per second |

Both coordinates of each pair must have equal lengths. The left, right, and reference pairs can have different point counts. Heading, distance, and selected speed arrays must match the reference point count. Numeric values must be finite. The loader ignores other fields.

Positions and distances must use the metre convention. The loader preserves coordinates and point order, including duplicate endpoints. It does not fill missing optional fields. `TrackData` is frozen and its loaded NumPy arrays are marked read-only.

For `Yaw`, pass `yaw_unit="rad"` or `yaw_unit="deg"` when the source convention is known. With no explicit unit, the loader accepts radians when the headings agree strongly with the forward XY segments and the same values interpreted as degrees do not. All-zero headings are unit-independent, and other ambiguous arrays require an explicit unit. This comparison assumes +X as zero and positive rotation toward +Y. It does not recalculate yaw.

Speed profiles are selected by their object key. Pass `speed_unit="m/s"` or `speed_unit="km/h"` when selecting one, since the source format has no established speed unit. The loader converts explicitly declared km/h values to m/s. With no selection, `v_ref` is `None`.

### Synthetic example

```json
{
  "name": "synthetic straight",
  "X": [0, 10, 20],
  "Y": [0, 0, 0],
  "Xl": [0, 20],
  "Yl": [2, 2],
  "Xr": [0, 20],
  "Yr": [-2, -2],
  "Yaw": [0, 0, 0],
  "S": [0, 10, 20],
  "ds": 10,
  "speed_profiles": {"demo": {"vx": [3, 4, 5]}}
}
```

```python
from scenarios import load_track

track = load_track("synthetic.json")
track_with_speed = load_track("synthetic.json", speed_profile="demo", speed_unit="m/s")
```

## Scenario configuration and diagnostic

```json
{
  "scenario": {
    "track_file": "../scenarios/Marzaglia/center.json",
    "speed_profile": null
  }
}
```

Resolve a relative `track_file` from the configuration file’s directory. The entire scenario or its `speed_profile` may be omitted or set to `null`. The configuration loader validates the scenario fields and resolves the path. The dashboard reads the track once at startup and does not select a speed profile. The simulator loads it only for `initial_pose.reference_index`. In that mode, an optional `scenario.yaw_unit` of `"rad"` or `"deg"` supplies a known source unit to the simulator's loader. The existing GUI uses the loader's default yaw handling.

From the project checkout, run the diagnostic without starting any simulator or communication process.

```sh
python -m diagnostics.inspect_track --config config/marzaglia_test.json
```

Use `--yaw-unit` when needed and `--speed-unit` with a selected profile. The tool reports geometry, endpoint closure, spacing, sample counts, and optional profile statistics. It measures length along the stored polyline. Keep reports for proprietary data local and out of Git.

## View a track in the dashboard

In separate terminals with the GUI extra installed, start the controller, the dashboard, and then the simulator.

```sh
python run_controller.py --config config/marzaglia_test.json
python run_gui.py --config config/marzaglia_test.json
python run_simulator.py --config config/marzaglia_test.json --telemetry --real-time
```

- **Track Overview** fits both boundaries and the reference trajectory with a margin, even before telemetry arrives. Use the mouse to pan and zoom. Incoming telemetry leaves the view in place.
- **Follow Vehicle** starts with a view approximately 100 metres wide once a valid vehicle position is available and centers on the latest position. Mouse zoom carries forward as the vehicle moves.
- **Reset View** restores the full track and switches to Track Overview. Without a scenario, the original vehicle-only view and automatic following remain available.

The track stays visible when telemetry is missing or stale. The dashboard draws the loaded track and received vehicle pose in their original XY coordinates with equal axis scaling. This display assumes a shared planar frame with the supplied flat, ground-aligned FMU road. The applied FMU initial pose refers to the chassis origin, while the plotted vehicle position is the center of mass. The dashboard applies no offset correction or coordinate transformation.

The Marzaglia example initializes the chassis origin at reference index `0`. To choose a different starting point, change only `initial_pose.reference_index` to a valid zero-based index. The track must contain yaw. The simulator uses the selected point and heading as stored, with no interpolation or speed initialization. The controller may drive away from the reference after initialization. The dashboard remains read-only and displays the center of mass, so an initial offset from the reference line is expected. Keep screenshots and diagnostic output for the proprietary track local.
