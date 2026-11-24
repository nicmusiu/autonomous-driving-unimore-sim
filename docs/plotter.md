# Plotter

`plotter.py` opens four Matplotlib figures from a simulation CSV. It uses NumPy and Matplotlib. From the repository root, activate the project virtual environment and install the optional plot extra:

```sh
python -m pip install -e ".[plot]"
```

## Run

```sh
python plotter.py simulation_results.csv
python plotter.py results/run.csv --timestep-ms 2
```

The positional argument is the CSV path. `--timestep-ms` must be positive and finite and defaults to 1.0 ms. Set it to the FMU integration step in milliseconds. It controls the dashed reference line in the TAT figure and leaves the CSV sample times unchanged. The script displays the plots through Matplotlib's interactive backend.

## CSV format

Use a comma-separated UTF-8 file with a header and at least one data row. The required time column is exactly `t [s]`, and all plots use it for the horizontal axis. Signal headers are case-sensitive and include units. Keep the expected aliases in [logging.yaml](../config/logging.yaml) for any signals you want the plotter to display.

All nonblank cells must be numeric, including cells in columns the plotter does not display. Blank cells are plotted as gaps. Disabled or renamed columns are skipped, and a subplot with no available signal shows **No logged signals**. The TAT reference line still appears if `tat [ms]` is absent.

## Figures

| Figure | Subplots in display order | Expected headers and conversions |
| --- | --- | --- |
| TAT | One turnaround-time plot with the timestep reference | `tat [ms]` |
| Driver Inputs & Tracking Errors | Throttle and brake, steering-wheel angle, lateral error, heading error | `throttle [1]`, `brake [1]`, `delta_sw [rad]`, `ey [m]`, `epsi [rad]`. Steering and heading errors display in degrees. |
| Vehicle State | Longitudinal speed, sideslip angle β, yaw rate, longitudinal and lateral acceleration | `vx [m/s]`, `vy [m/s]` for sideslip, `r [rad/s]`, `ax [m/s²]`, `ay [m/s²]`. Speed, yaw rate and acceleration remain in their logged units. |
| Tire Dynamics | Left column from top to bottom is slip angle, slip ratio and wheel angular speed. Right column is longitudinal, lateral and vertical force. | `alpha_<wheel> [rad]`, `kappa_<wheel> [1]`, `omega_<wheel> [rad/s]`, `Fx_<wheel> [N]`, `Fy_<wheel> [N]`, `Fz_<wheel> [N]`. Slip angles display in degrees. |

Wheel suffixes are `fl`, `fr`, `rl`, and `rr`, for example `omega_fl [rad/s]` or `Fz_rr [N]`. Each wheel trace appears when its column is present.

Sideslip is computed as `atan2(vy, vx)` when both velocity columns are present. Samples below a planar speed of 0.001 m/s are omitted from that trace. If either velocity column is missing, the plotter uses an existing `beta [rad]` column when available. Sideslip is displayed in degrees.
