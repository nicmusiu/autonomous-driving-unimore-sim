#!/usr/bin/env python3
import argparse

from communication.controller_server import ControllerServer
from configuration import load_config, override
from controllers.factory import make_controller


def main():
    parser = argparse.ArgumentParser(description="Serve vehicle commands over ZeroMQ.")
    parser.add_argument("--config", help="Path to shared JSON configuration")
    parser.add_argument("--endpoint")
    parser.add_argument("--controller", choices=("constant", "sine", "pure_pursuit"))
    args = parser.parse_args()
    try:
        config = load_config(args.config)
        settings = override(config.controller, type=args.controller, endpoint=args.endpoint)
        controller = make_controller(settings, model_config=config.model, scenario=config.scenario)
    except ValueError as error:
        parser.error(str(error))
    server = ControllerServer(controller, settings.endpoint)
    try:
        print(f"Controller listening on {server.endpoint}", flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.close()


if __name__ == "__main__":
    main()
