#!/usr/bin/env python3
import argparse

from communication.controller_server import ControllerServer
from controllers import ConstantCommandGenerator


def main():
    parser = argparse.ArgumentParser(description="Serve constant vehicle commands over ZeroMQ.")
    parser.add_argument("--endpoint", default="tcp://127.0.0.1:5555")
    args = parser.parse_args()
    controller = ConstantCommandGenerator(throttle=1.0, brake=0.0, steering=0.0)
    server = ControllerServer(controller, args.endpoint)
    try:
        print(f"Controller listening on {server.endpoint}", flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.close()


if __name__ == "__main__":
    main()
