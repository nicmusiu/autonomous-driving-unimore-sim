from dataclasses import asdict

from configuration import ControllerConfig
from .commands import ConstantCommandGenerator, SineCommandGenerator


def make_controller(config: ControllerConfig):
    if config.type == "sine":
        return SineCommandGenerator(**asdict(config.sine))
    return ConstantCommandGenerator(**asdict(config.constant))
