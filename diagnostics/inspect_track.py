"""Inspect a configured track locally without starting a simulation."""

import argparse

import numpy as np

from configuration import load_config
from scenarios.track_loader import load_track, speed_profile_names


def report(track, profiles, profile, yaw_unit):
    print(f"Track: {track.name or '(unnamed)'}")
    print(f"Points: reference={len(track.x)}, left={len(track.x_left)}, right={len(track.x_right)}")
    for label, x, y in (
        ("Reference", track.x, track.y), ("Left", track.x_left, track.y_left),
        ("Right", track.x_right, track.y_right),
    ):
        print(f"{label} ranges [m under source convention]: X [{x.min():.6g}, {x.max():.6g}], "
              f"Y [{y.min():.6g}, {y.max():.6g}]")

    dx, dy = np.diff(track.x), np.diff(track.y)
    segments = np.hypot(dx, dy)
    first = (track.x[0], track.y[0])
    last = (track.x[-1], track.y[-1])
    duplicate = first == last
    gap = np.hypot(last[0] - first[0], last[1] - first[1])
    print(f"Polyline length [m]: {segments.sum():.6f}")
    print(f"Segment spacing [m] min/median/max: {segments.min():.6f} / "
          f"{np.median(segments):.6f} / {segments.max():.6f}")
    print(f"Closure: {'closed' if duplicate else 'open as stored (topology not declared)'}; "
          f"endpoint gap {gap:.6g} m; duplicate endpoints: {'yes' if duplicate else 'no'}")
    print(f"First: ({first[0]:.9g}, {first[1]:.9g}); last: ({last[0]:.9g}, {last[1]:.9g})")

    warnings = []
    if track.ds is not None:
        max_error = np.max(np.abs(segments - track.ds))
        print(f"ds [m]: {track.ds:.9g}; maximum absolute segment deviation [m]: {max_error:.6g}")
        if max_error > 0.01 * track.ds:
            warnings.append("At least one segment differs from ds by more than 1%.")
    if track.s is not None:
        max_error = np.max(np.abs(np.diff(track.s) - segments))
        print(f"Max difference between ΔS and segment length [m]: {max_error:.6g}")
        if max_error > 0.01 * np.median(segments):
            warnings.append("At least one ΔS differs from its segment length by more than 1% of median spacing.")
    if track.yaw is not None:
        print(f"Initial yaw [rad]: {track.yaw[0]:.9g}")
        convention = f"explicit source unit {yaw_unit}" if yaw_unit else (
            "radians inferred by heading agreement" if np.any(track.yaw) else "all zero; unit immaterial"
        )
        print(f"Yaw convention: {convention}")
        moving = segments > 0
        if np.any(moving):
            angle = track.yaw[:-1][moving] - np.arctan2(dy[moving], dx[moving])
            error = np.abs(np.arctan2(np.sin(angle), np.cos(angle)))
            print(f"Yaw vs forward polyline direction [rad], median / p95: "
                  f"{np.median(error):.6g} / {np.quantile(error, 0.95):.6g}")
    print("Profile keys:", ", ".join(profiles) or "(none)")
    if track.v_ref is not None:
        print(f"Selected profile {profile!r}: {len(track.v_ref)} points, min/mean/max [m/s] "
              f"{track.v_ref.min():.6g} / {track.v_ref.mean():.6g} / {track.v_ref.max():.6g}")
    elif profiles:
        warnings.append("No speed profile selected. Stored speed units are unspecified.")
    missing = [name for name in ("name", "yaw", "s", "ds", "v_ref") if getattr(track, name) is None]
    print("Missing/unselected optional fields:", ", ".join(missing) or "(none)")
    print("Validation warnings:", " ".join(warnings) or "(none)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, help="JSON file containing a scenario section")
    parser.add_argument("--yaw-unit", choices=("rad", "deg"))
    parser.add_argument("--speed-unit", choices=("m/s", "km/h"))
    args = parser.parse_args()
    try:
        scenario = load_config(args.config).scenario
        if scenario is None:
            raise ValueError("The configuration has no scenario")
        track = load_track(
            scenario.track_file, scenario.speed_profile, yaw_unit=args.yaw_unit, speed_unit=args.speed_unit,
        )
        report(track, speed_profile_names(scenario.track_file), scenario.speed_profile, args.yaw_unit)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
