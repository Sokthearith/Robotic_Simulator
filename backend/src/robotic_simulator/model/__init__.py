"""Robot description: file schema, loader, unit parsing (docs/ROBOT_DESCRIPTION.md)."""

from robotic_simulator.model.catalog import RobotCatalog, default_robots_dir
from robotic_simulator.model.loader import (
    Problem,
    RobotDescriptionError,
    load_robot,
    load_robot_text,
)
from robotic_simulator.model.robot import RobotModel

__all__ = [
    "Problem",
    "RobotCatalog",
    "RobotDescriptionError",
    "RobotModel",
    "default_robots_dir",
    "load_robot",
    "load_robot_text",
]
