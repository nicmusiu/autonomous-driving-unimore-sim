# Vehicle geometry and steering diagnostic

Run the standalone probe with an authorized local vehicle FMU. It uses the FMU path and communication step from the supplied configuration. It opens no sockets and requires no graphical display or track file.

```sh
mkdir -p results
python -m diagnostics.vehicle_geometry --config config/default.json \
  --rolling-check --step-response --output results/vehicle_geometry.json
```

The optional JSON report is local. It lists the selected variable names, declared or inherited units when present, XML start values, FMI types, causality, variability, descriptions, and whether each variable could be read. It also records the pre-step geometry, each steering sample, and fit residuals. Keep reports under the ignored `results/` directory and out of Git. The diagnostic does not alter the FMU or the simulator configuration.

## Geometry and reference points

The probe initializes independent stationary FMU instances at synthetic poses. It reads the chassis origin, the total center of mass, and individual wheel centers. The mean of the left and right wheel centers defines each physical axle midpoint. It uses the full world-to-chassis rotation to compare shapes across translated and rotated starts.

The chassis origin is defined by the chassis frame connector. Nominal axle mounting coordinates, measured wheel midpoints, and the total center of mass are distinct concepts. The body-only center of mass also excludes mass belonging to other subsystems. For example, a synthetic vehicle with front and rear wheel midpoints at chassis X coordinates 0 m and −3 m and a total center of mass at −1.4 m has a wheelbase of 3 m, a center-of-mass-to-front distance of 1.4 m, and a rear-to-center-of-mass distance of 1.6 m. These dimensions are longitudinal projections. The probe reports lateral track widths as separate projections.

Wheel midpoint geometry is sampled at the initialized suspension equilibrium. Nominal axle offsets and contact loads are separate records. Repeat measurements at different loads, speeds, and suspension states before treating the initialized dimensions as invariant.

## Steering measurements

The probe ramps steering with zero throttle and the brakes applied, then checks recent road-wheel and handwheel angle samples for settling. It visits command levels in both directions within the input's declared bounds. The rolling check separately verifies direction at low forward speed. The optional step test records first threshold crossing, rise, settling, and overshoot. The largest observed steering rate is a measured response, and it does not establish a rate limit.

The handwheel angle describes the steering actuator or mechanical handwheel, depending on the signal. The equivalent single-track angle describes the road-wheel heading of a simplified bicycle model. The probe derives individual road-wheel headings from the projected wheel spin axis, cross-checks them with the contact-frame forward axis, and subtracts the measured zero-command toe before comparing arithmetic and curvature-based equivalents. For example, a synthetic handwheel command of 0.4 rad with an equivalent angle of 0.02 rad gives an effective ratio of 20:1. A rack ratio in rad/m describes a different relationship.

The curvature calculation assumes conventional forward/left axes, nominal wheel placement, and an effectively unsteered rear axle. Differences between the two inferred curvatures expose departures from ideal Ackermann behavior. A stationary steering fit describes the measured command range and test conditions. It does not establish behavior at higher speed or under appreciable tire slip.
