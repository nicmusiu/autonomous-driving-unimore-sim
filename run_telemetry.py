#!/usr/bin/env python3
import argparse

from communication.telemetry_subscriber import TelemetrySubscriber


def main():
    parser = argparse.ArgumentParser(description="Print live vehicle telemetry.")
    parser.add_argument("--endpoint", default="tcp://127.0.0.1:5556")
    args = parser.parse_args()

    try:
        with TelemetrySubscriber(args.endpoint) as subscriber:
            while True:
                state = subscriber.receive(timeout_ms=250)
                if state is not None:
                    print(
                        f"t={state.sim_time:.3f} s  "
                        f"speed={state.longitudinal_velocity:.3f} m/s  "
                        f"engine={state.engine_speed:.3f} rad/s  gear={state.current_gear}",
                        flush=True,
                    )
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
