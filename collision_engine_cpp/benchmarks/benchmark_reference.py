#!/usr/bin/env python3
"""Measure the Python reference with the C++ benchmark's workloads."""

import argparse
from dataclasses import replace
from pathlib import Path
from statistics import median
import sys
from time import perf_counter_ns

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tests"))
from generate_reference import load_reference


def measure(label, evaluate, iterations):
    checksum = sum(evaluate(i) for i in range(1000))
    times = []
    for _ in range(5):
        start = perf_counter_ns()
        for i in range(iterations):
            checksum += evaluate(i)
        times.append((perf_counter_ns() - start) / iterations)
    print(f"{label}: {median(times):.1f} ns/evaluation (median, checksum {checksum:.6g})")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--python-root", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--iterations", type=int, default=20000)
    args = parser.parse_args()
    if args.iterations < 1:
        parser.error("--iterations must be positive")
    Properties, Body, resolve, walls_module = load_reference(args.python_root.resolve())
    p = Properties(150000, 20000, .8, .1, -.12, -.12)
    ego = Body((0, 0), 4, 2, velocity=(10, 0), yaw_rate=.3)
    ghost = Body((3.4, .4), 4, 2, yaw=-.21, velocity=(5, 0), yaw_rate=-.2)

    def pair(i):
        moving = replace(ghost, center_of_mass=(2.8 + .001 * (i % 1024), .4))
        return resolve(ego, moving, properties=p).force_a[0]

    measure("Pairwise, overlapping with friction", pair, args.iterations)
    start = perf_counter_ns()
    rectangles = tuple(Body((2.0 * i, 1.15), 2.1, .5) for i in range(-500, 500))
    geometry = walls_module.WallGeometry(rectangles, tuple(w.corners() for w in rectangles),
                                         (range(0, len(rectangles)), range(0)))
    walls = walls_module.CollisionWalls(geometry=geometry, properties=p)
    print(f"Wall geometry and index initialization: {(perf_counter_ns() - start) / 1e6:.3f} ms")
    ghosts = tuple(replace(ghost, center_of_mass=(3.4 + 8 * i, .4)) for i in range(10))

    def scenario(i):
        moving = replace(ego, center_of_mass=(-.3 + .001 * (i % 1024), 0))
        fx = fy = mz = 0.
        for group in walls.resolve_groups(moving):
            fx += sum(load.force_a[0] for load in group) / len(group)
            fy += sum(load.force_a[1] for load in group) / len(group)
            mz += sum(load.moment_a for load in group) / len(group)
        for body in ghosts:
            load = resolve(moving, body, properties=p)
            fx += load.force_a[0]
            fy += load.force_a[1]
            mz += load.moment_a
        return fx + (-p.height_a * fy) + (p.height_a * fx) + mz

    measure("Scenario, 1000 indexed walls and 10 ghosts", scenario, args.iterations)


if __name__ == "__main__":
    main()
