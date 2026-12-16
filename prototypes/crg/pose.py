"""Road-relative A2RL chassis start from track XY and OpenCRG, independent of rendering."""

import argparse
import json
from pathlib import Path

from models import load_model
from simulator.crg import POSE_KEYS, Road, calculate, tire_data

MODEL = Path("config/models/example/model.yaml")


def parameter_names():
    mapping = load_model(MODEL).crg_calibration.parameters
    return [mapping[key] for key in POSE_KEYS]


TRACK = Path("scenarios/YasNorth/race_0m.json")


def target(index=0, track=TRACK):
    data = json.loads(track.read_text())
    return [data[k][index] for k in ("X", "Y", "Yaw")]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--road", type=Path, default=Path("../FmuData/Track/Road.crg"))
    parser.add_argument("--library", type=Path, default=Path("results/crg/grid.so"))
    parser.add_argument("--track", type=Path, default=TRACK)
    parser.add_argument("--index", type=int, default=0)
    parser.add_argument(
        "--tir", type=Path, default=Path("../FmuData/a2rl/TirFiles/SelectedTir")
    )
    parser.add_argument("--output", type=Path, default=Path("results/pose/start.json"))
    args = parser.parse_args()
    road = Road(args.road, args.library)
    try:
        goal = target(args.index, args.track)
        print("UVZ, heading, grade, bank, normal", road.frame(*goal[:2]))
        pose = calculate(
            road, goal, load_model(MODEL).crg_calibration, *tire_data(args.tir)
        )
        args.output.parent.mkdir(exist_ok=True, parents=True)
        args.output.write_text(json.dumps(pose, indent=2) + "\n")
        print(pose)
    finally:
        road.close()
