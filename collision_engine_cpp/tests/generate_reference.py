#!/usr/bin/env python3
"""Generate the portable fixture file from an existing Python simulator checkout."""

import argparse
from dataclasses import replace
import importlib.util
from pathlib import Path
from random import Random
import sys


def load_reference(root):
    sys.path.insert(0, str(root))
    from collision_engine import ContactProperties, RectangleBody, resolve_collision

    # Load the actual wall implementation without importing the scenarios package or NumPy.
    spec = importlib.util.spec_from_file_location("reference_walls", root / "scenarios/collision_walls.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return ContactProperties, RectangleBody, resolve_collision, module


def body_fields(body):
    return (*body.center_of_mass, body.length, body.width, body.yaw, *body.center_offset,
            *body.velocity, body.yaw_rate)


def settings_fields(settings):
    return (settings.stiffness, settings.damping, settings.friction_coefficient,
            settings.friction_velocity_epsilon, settings.height_a)


def generate(root):
    Properties, Body, resolve, walls_module = load_reference(root)
    base = Body((0, 0), 4, 2)
    settings = Properties(150000, 20000, .8, .1, -.12, -.12)
    line = lambda *fields: " ".join(map(str, fields))

    def pair(name, a, b, properties=settings):
        loads = resolve(a, b, properties=properties)
        contact = loads.contact
        geometry = (*contact.normal, contact.penetration, *contact.point) if contact else (0,) * 5
        return line("PAIR", name, *settings_fields(properties), *body_fields(a), *body_fields(b),
                    int(contact is not None), *geometry,
                    *loads.force_a, 0, *loads.moment_a_xyz, *loads.force_b, 0, *loads.moment_b_xyz)

    def scenario(name, ego, ghosts, circuits, *, cell_size=5.0, properties=settings):
        rectangles, ranges = [], []
        for closed, segments in circuits:
            start = len(rectangles)
            rectangles.extend(segments)
            if not closed:
                # The Python index assumes closed circuits. A distant unloaded seam
                # separator gives the equivalent grouping for an open input chain.
                rectangles.append(Body((1000, 1000), 1, 1))
            ranges.append(range(start, len(rectangles)))
        geometry = walls_module.WallGeometry(tuple(rectangles), tuple(r.corners() for r in rectangles), tuple(ranges))
        index = walls_module.CollisionWalls(geometry=geometry, properties=properties, cell_size=cell_size)
        fx = fy = mz = 0.0
        for group in index.resolve_groups(ego):
            fx += sum(load.force_a[0] for load in group) / len(group)
            fy += sum(load.force_a[1] for load in group) / len(group)
            mz += sum(load.moment_a for load in group) / len(group)
        for ghost in ghosts:
            loads = resolve(ego, ghost, properties=properties)
            fx += loads.force_a[0]
            fy += loads.force_a[1]
            mz += loads.moment_a
        yield line("SCENE", name, *settings_fields(properties), cell_size, *body_fields(ego),
                   len(ghosts), len(circuits), fx, fy, 0, -properties.height_a * fy, properties.height_a * fx, mz)
        for ghost in ghosts:
            yield line(*body_fields(ghost))
        for closed, segments in circuits:
            yield line(int(closed), len(segments))
            for wall in segments:
                yield line(*wall.center_of_mass, wall.length, wall.width, wall.yaw)

    yield pair("separated", base, replace(base, center_of_mass=(5, 0)))
    yield pair("touching", base, replace(base, center_of_mass=(4, 0)))
    yield pair("frontal", replace(base, velocity=(10, 0)),
               replace(base, center_of_mass=(3.8, 0), velocity=(-8, 0)))
    yield pair("rear_end", replace(base, velocity=(15, 0)),
               replace(base, center_of_mass=(3.5, 0), velocity=(10, 0)))
    yield pair("equal_speed", replace(base, velocity=(15, 0)),
               replace(base, center_of_mass=(3.5, 0), velocity=(15, 0)))
    yield pair("lateral", replace(base, velocity=(5, 2)), replace(base, center_of_mass=(.6, 1.8)))
    yield pair("oblique", replace(base, yaw=.2, velocity=(6, 1), yaw_rate=1.3, center_offset=(.2, -.1)),
               replace(base, center_of_mass=(3, .7), yaw=-.6, velocity=(2, -.4), yaw_rate=-.8))
    yield pair("contained_rotated", base, Body((.2, -.1), .6, .9, yaw=.7, center_offset=(.12, .18)))
    yield pair("centered_tie", Body((0, 0), 2, 2), Body((0, 0), 2, 2))
    yield pair("rotated_separation", replace(base, yaw=.7),
               replace(base, center_of_mass=(-1.5, 2.8), yaw=.7))
    yield pair("unloaded_overlap", replace(base, velocity=(-20, 0)),
               replace(base, center_of_mass=(3.5, 0)))
    yield pair("friction_regularization", replace(base, velocity=(.04, 0)),
               replace(base, center_of_mass=(0, 1.8)))
    yield pair("rotation_only_slip", replace(base, yaw_rate=.25),
               replace(base, center_of_mass=(3.5, .5), yaw_rate=-.35))
    yield pair("positive_contact_height", base, replace(base, center_of_mass=(1, 1.9)),
               replace(settings, height_a=.4, height_b=.4))
    yield pair("thin_far_from_origin", replace(base, center_of_mass=(1e6, -1e6)),
               replace(base, center_of_mass=(1e6 + 4 - 1e-6, -1e6)))
    random = Random(749372)
    for i in range(100):
        def random_body(x, y):
            return Body((x, y), random.uniform(1, 6), random.uniform(.5, 3),
                        random.uniform(-3, 3), (random.uniform(-.4, .4), random.uniform(-.4, .4)),
                        (random.uniform(-12, 12), random.uniform(-4, 4)), random.uniform(-2, 2))
        yield pair(f"sweep_{i:03}", random_body(0, 0),
                   random_body(random.uniform(-5, 5), random.uniform(-4, 4)))

    left = Body((-1, 1.05), 2.4, .5)
    right = Body((1, 1.08), 2.4, .5)
    far = Body((12, 6), 2, .5)
    lower = Body((0, -1.08), 4.5, .5)
    # This segment overlaps geometrically but has zero force because ego is separating.
    unloaded = Body((0, -.99), 1, .05)
    ego = replace(base, velocity=(2, 1), yaw_rate=.3)
    front = replace(base, center_of_mass=(3.5, .15), velocity=(-2, 0), yaw_rate=.2)
    yield from scenario("empty", ego, [], [])
    yield from scenario("ghost_wall_and_independent_groups", ego, [front, replace(front, center_of_mass=(-3.7, .45))],
                        [(True, [left, right, far]), (True, [lower])], cell_size=.5)
    yield from scenario("closed_seam", ego, [], [(True, [left, far, right])], cell_size=.25)
    yield from scenario("open_seam", ego, [], [(False, [left, far, right])], cell_size=.25)
    yield from scenario("unloaded_segment_breaks_group", ego, [], [(False, [left, unloaded, right])])
    yield from scenario("adjacent_group", ego, [], [(False, [left, right])])
    yield from scenario("no_ghost_to_wall_or_ghost_to_ghost", ego, [far, far], [(True, [far])])
    for step in range(12):
        t = step * .05
        moving = replace(front, center_of_mass=(4.5 - 2 * t, .15 + .3 * t),
                         velocity=(-2, .3), yaw=.2 * t, yaw_rate=.2)
        yield from scenario(f"moving_ghost_{step:02}", ego, [moving], [(True, [left, right, far])])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--python-root", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--output", type=Path, default=Path(__file__).with_name("reference_cases.txt"))
    args = parser.parse_args()
    args.output.write_text("\n".join(generate(args.python_root.resolve())) + "\n", encoding="ascii")


if __name__ == "__main__":
    main()
