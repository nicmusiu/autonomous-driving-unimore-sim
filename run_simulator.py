#!/usr/bin/env python3
import argparse
from contextlib import nullcontext

from zmq import ZMQError

from communication.remote_controller import ControllerCommunicationError, RemoteController
from communication.telemetry_publisher import TelemetryPublisher
from main import run_benchmark


def main():
    parser = argparse.ArgumentParser(description="Run the FMU benchmark with a remote controller.")
    parser.add_argument("--endpoint", default="tcp://127.0.0.1:5555")
    parser.add_argument("--connection-timeout-ms", type=int, default=2000)
    parser.add_argument("--response-timeout-ms", type=int, default=2000)
    parser.add_argument("--csv", default="simulation_results.csv")
    parser.add_argument("--telemetry-endpoint", help="TCP address to bind for telemetry publishing")
    parser.add_argument("--telemetry-period", type=float, default=0.020, help="Publication period in simulation seconds")
    args = parser.parse_args()

    try:
        controller = RemoteController(
            args.endpoint,
            connection_timeout_ms=args.connection_timeout_ms,
            response_timeout_ms=args.response_timeout_ms,
        )
        try:
            publisher_context = (
                TelemetryPublisher(args.telemetry_endpoint) if args.telemetry_endpoint else nullcontext()
            )
            with publisher_context as publisher:
                if publisher is None:
                    run_benchmark(controller, args.csv)
                else:
                    run_benchmark(
                        controller,
                        args.csv,
                        telemetry_callback=publisher.publish,
                        dt_telemetry=args.telemetry_period,
                    )
        finally:
            controller.close()
    except (ControllerCommunicationError, ValueError, ZMQError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
