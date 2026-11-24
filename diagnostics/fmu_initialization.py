"""Probe initial feedback without stepping the vehicle FMU."""

import argparse
import json
from math import atan2, pi
from pathlib import Path
from tempfile import TemporaryDirectory

from fmpy import extract, read_model_description
from fmpy.fmi2 import FMU2Slave


PARAMETERS = {
    "s_start": "vehicle.s_start",
    "w_start": "vehicle.w_start",
    "yaw_start": "vehicle.motion.yaw_start",
    "v_start": "vehicle.v_start",
    "initialGear": "vehicle.initialGear",
    "h_start": "vehicle.motion.h_start",
    "roll_start": "vehicle.motion.roll_start",
    "pitch_start": "vehicle.motion.pitch_start",
}
POSE_ZERO = dict(s_start=0.0, w_start=0.0, yaw_start=0.0)
CASES = {
    "default": {},
    "A": POSE_ZERO,
    "B": POSE_ZERO | dict(s_start=100.0),
    "C": POSE_ZERO | dict(w_start=20.0),
    "D": POSE_ZERO | dict(yaw_start=pi / 2),
    "E": POSE_ZERO | dict(yaw_start=-pi / 2),
    "F": POSE_ZERO | dict(s_start=100.0, w_start=20.0, yaw_start=pi / 4),
    "G": dict(v_start=10.0),
    "H": dict(initialGear=2),
    "height": dict(h_start=0.314915),
    "roll": dict(roll_start=0.010692531),
    "pitch": dict(pitch_start=0.009871673),
    "pitch-small": dict(pitch_start=0.000871673),
}
COM = tuple(f"totalMass.r_cm_0[{i}]" for i in range(1, 4))
CHASSIS = tuple(f"vehicle.motion.chassisFrame.r_0[{i}]" for i in range(1, 4))
ORIENTATION = tuple(
    f"vehicle.motion.chassisFrame.R.T[{i},{j}]" for i, j in ((1, 1), (1, 2), (1, 3), (2, 3), (3, 3))
)
VELOCITY = tuple(f"vehicle.body.sensors.velocitySensor.v[{i}]" for i in (1, 2))
GEAR = "controlBus.transmissionControlBus.currentGear"
ROAD_HEADING = ("road.heading[1]", "road.heading[2]")
GEAR_DIAGNOSTICS = (
    "vehicle.driverEnvironment.initialGear",
    "vehicle.driverEnvironment.shiftActuation.initialGearEngaged.y",
    "vehicle.transmission.initialGear",
    "automaticGearSelector.currentGear",
)


def experiment(archive, description, variables, requested):
    result = {"requested": requested}
    with TemporaryDirectory(prefix="fmu-initialization-") as directory:
        fmu = None
        stage = "extract"
        instantiated = initialized = False
        try:
            extract(str(archive), unzipdir=directory)
            stage = "instantiate"
            fmu = FMU2Slave(
                guid=description.guid, unzipDirectory=directory,
                modelIdentifier=description.coSimulation.modelIdentifier, instanceName="initialization_probe",
            )
            fmu.instantiate()
            instantiated = True
            stage = "setupExperiment"
            fmu.setupExperiment(startTime=0.0, stopTime=1.0)
            stage = "set parameters before enterInitializationMode"
            for name, value in requested.items():
                parameter = variables[PARAMETERS[name]]
                if parameter.causality != "parameter" or parameter.variability not in ("fixed", "tunable"):
                    raise ValueError(f"{parameter.name} does not allow this parameter write")
                setter = {"Real": fmu.setReal, "Integer": fmu.setInteger}[parameter.type]
                setter([parameter.valueReference], [value])
            stage = "enterInitializationMode"
            fmu.enterInitializationMode()
            stage = "exitInitializationMode"
            fmu.exitInitializationMode()
            initialized = True
            stage = "read feedback"
            heading_names = tuple(name for name in ROAD_HEADING if name in variables)
            names = COM + CHASSIS + ORIENTATION + VELOCITY + heading_names
            feedback = dict(zip(names, fmu.getReal([variables[name].valueReference for name in names]), strict=True))
            result.update(
                status="ok",
                com_xyz=[feedback[name] for name in COM],
                chassis_xyz=[feedback[name] for name in CHASSIS],
                orientation=[feedback[name] for name in ORIENTATION],
                yaw=atan2(feedback[ORIENTATION[1]], feedback[ORIENTATION[0]]),
                velocity_xy=[feedback[name] for name in VELOCITY],
                gear=fmu.getInteger([variables[GEAR].valueReference])[0],
                road_heading_xy=[feedback[name] for name in heading_names],
            )
            result["parameter_readback"] = {
                name: (fmu.getInteger if variables[PARAMETERS[name]].type == "Integer" else fmu.getReal)(
                    [variables[PARAMETERS[name]].valueReference]
                )[0] for name in requested
            }
            if "initialGear" in requested:
                result["gear_diagnostics"] = {
                    name: fmu.getInteger([variables[name].valueReference])[0]
                    for name in GEAR_DIAGNOSTICS if name in variables and variables[name].type == "Integer"
                }
        except Exception as error:
            result.update(status="failed", stage=stage, error=str(error))
        finally:
            if instantiated:
                try:
                    if initialized:
                        fmu.terminate()
                except Exception as error:
                    result["termination_error"] = str(error)
                finally:
                    try:
                        fmu.freeInstance()
                    except Exception as error:
                        result["free_instance_error"] = str(error)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fmu", type=Path, default=Path(__file__).resolve().parents[1] / "SportsCarUnimore.fmu")
    parser.add_argument("--case", choices=CASES, action="append", help="Repeat to select cases. Defaults to all.")
    args = parser.parse_args()
    description = read_model_description(str(args.fmu))
    variables = {variable.name: variable for variable in description.modelVariables}
    selected = args.case or CASES
    failed = False
    for case in selected:
        print(f"Running case {case}", flush=True)
        result = experiment(args.fmu, description, variables, CASES[case])
        print(json.dumps({"case": case, **result}), flush=True)
        failed |= result["status"] != "ok" or any(
            key in result for key in ("termination_error", "free_instance_error")
        )
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
