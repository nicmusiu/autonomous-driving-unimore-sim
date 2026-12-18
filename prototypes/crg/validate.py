"""Standalone 1 ms co-simulation probe for the A2RL export."""

import json
from pathlib import Path

import numpy as np

from models import load_model
from simulator.fmu_wrapper import FMUWrapper

from .pose import MODEL, parameter_names, target


def vector(name):
    return [f"{name}[{i}]" for i in range(1, 4)]


def run(label, params, steps, throttle=0, brake=0):
    wheels = [f"vehicle.controlBus.wheel_{i}." for i in range(1, 5)]
    chassis = "vehicle.motion.chassisFrame."
    names = (
        ["totalMass.m"]
        + vector(chassis + "r_0")
        + vector("totalMass.r_cm_0")
        + vector("vehicle.body.sensors.velocitySensor.v")
        + vector("vehicle.body.sensors.accelerationSensor.a")
    )
    names += [w + "tyreForces.fz" for w in wheels]
    names += [
        f"vehicle.{axle}Axle.inboardSuspension.{side}Damper.damperModel.s_rel"
        for axle in ["front", "rear"]
        for side in ["left", "right"]
    ]
    names += [f"{chassis}R.T[{i},{j}]" for i in range(1, 4) for j in range(1, 4)]
    for key in ["hubData.hubFrame.r_0", "contactPoint.contactFrame.r_0"]:
        for w in wheels:
            names.extend(vector(w + key))
    model = load_model(MODEL)
    f = FMUWrapper(model.fmu_path)
    inputs = {
        "gear": 1,
        "steering": 0.0,
        "throttle": 0.0,
        **{f"brake{k}": brake for k in ["FL", "FR", "RL", "RR"]},
    }
    for key in ["wakeDistance", "collisionForces", "collisionTorques"]:
        inputs.update(
            dict.fromkeys(
                vector(key)[: 2 if key == "wakeDistance" else 3],
                0.0 if label == "default" or key != "wakeDistance" else 1000.0,
            )
        )
    values = []
    try:
        f.prepare_outputs(names)
        print("initializing", params)
        f.initialize(0, steps * 0.001, parameters=params, input_overrides=inputs)
        print("initialized")
        for i in range(steps + 1):
            if i:
                if i == 1001 and throttle:
                    f.set_inputs(
                        {
                            "throttle": throttle,
                            **{f"brake{k}": 0.0 for k in ["FL", "FR", "RL", "RR"]},
                        }
                    )
                f.step(0.001)
            row = list(f.get_outputs(names).values())
            if i in (0, 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, steps):
                print(i, np.round(row[:21], 5).tolist())
            if not np.isfinite(row).all():
                raise ValueError(f"nonfinite at {i}")
            values.append(row)
    finally:
        print("samples", len(values))
        f.close(terminate=len(values) == steps + 1)
        np.savez(Path("results/pose") / (label + ".npz"), names=names, values=values)
    data = np.asarray(values)
    print("peak acceleration components", np.abs(data[:, 10:13]).max(0))
    print("load extrema", data[:, 13:17].min(), data[:, 13:17].max())
    print("peak absolute damper travel", np.abs(data[:, 17:21]).max(0))
    print("CoM XY displacement", np.linalg.norm(data[-1, 4:6] - data[0, 4:6]))
    print("initial world yaw", np.arctan2(data[0, 22], data[0, 21]))
    if label in ("drive", "hold", "rest"):
        from .pose import Road

        crg = model.crg
        road = Road(crg.road_file, crg.library)
        try:
            contacts = data[::10, 42:].reshape(-1, 3)
            z = road.at(contacts[:, :2])[:, 2]
            print(
                "initial CRG contacts",
                z[:4],
                "max contact Z discrepancy",
                abs(z - contacts[:, 2]).max(),
            )
        finally:
            road.close()


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "label", choices=["default", "original", "only", "rest", "hold", "drive"]
    )
    parser.add_argument("--pose", type=Path, default=Path("results/pose/start.json"))
    parser.add_argument("--brake", type=float, default=0.01)
    args = parser.parse_args()
    label = args.label
    Path("results/pose").mkdir(parents=True, exist_ok=True)
    params = {}
    if label == "original":
        params = dict(zip(parameter_names(), target()))
    elif label == "only":
        from math import atan2, cos, sin

        from .pose import Road

        crg = load_model(MODEL).crg
        road = Road(crg.road_file, crg.library)
        try:
            x, y, yaw = target()
            u, v, _, heading, *_ = road.frame(x, y)
            params = dict(
                zip(
                    parameter_names(),
                    [float(u), float(v), atan2(sin(yaw - heading), cos(yaw - heading))],
                )
            )
        finally:
            road.close()
    elif label != "default":
        params = json.loads(args.pose.read_text())
    steps = {"original": 1000, "only": 2000, "drive": 5000}.get(label, 10000)
    run(
        label,
        params,
        steps,
        0.3 if label == "drive" else 0,
        args.brake if label == "hold" else 0,
    )
