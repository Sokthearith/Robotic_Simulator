"""Find robot files: ``robots/<name>.yaml``.

The folder is, in order: the ``ROBOTIC_SIMULATOR_ROBOTS`` environment
variable, ``robots/`` at the repository root (a source checkout), or the copy
shipped inside the package (an installed wheel).
"""

from __future__ import annotations

import os
import re
from dataclasses import dataclass
from pathlib import Path

from robotic_simulator.model.loader import (
    Problem,
    RobotDescriptionError,
    load_robot_text,
)
from robotic_simulator.model.robot import RobotModel

ROBOTS_ENV = "ROBOTIC_SIMULATOR_ROBOTS"
_PACKAGE = Path(__file__).resolve().parent.parent
_NAME = re.compile(r"^[a-z][a-z0-9_]*$")


def default_robots_dir() -> Path:
    env = os.environ.get(ROBOTS_ENV)
    if env:
        return Path(env)
    checkout = _PACKAGE.parent.parent.parent / "robots"  # backend/src/robotic_simulator -> repo
    if checkout.is_dir():
        return checkout
    return _PACKAGE / "robots"


@dataclass(frozen=True)
class CatalogEntry:
    name: str
    model: RobotModel | None
    error: RobotDescriptionError | None


class RobotCatalog:
    """Robot files in one folder. Files are re-read on every call, so edits show up at once."""

    def __init__(self, directory: Path | None = None) -> None:
        self.directory = directory or default_robots_dir()

    def names(self) -> list[str]:
        if not self.directory.is_dir():
            return []
        return sorted(p.stem for p in self.directory.glob("*.yaml") if _NAME.match(p.stem))

    def path(self, name: str) -> Path | None:
        if not _NAME.match(name):
            return None
        path = self.directory / f"{name}.yaml"
        return path if path.is_file() else None

    def load(self, name: str) -> RobotModel:
        """Raise ``KeyError`` for an unknown name, ``RobotDescriptionError`` for a bad file."""
        path = self.path(name)
        if path is None:
            raise KeyError(name)
        # Errors name the file as "robots/<name>.yaml", which is what users see.
        shown = f"{self.directory.name}/{path.name}"
        try:
            text = path.read_text(encoding="utf-8")
        except UnicodeDecodeError as exc:
            raise RobotDescriptionError([Problem(shown, 1, f"not UTF-8 text: {exc}")]) from exc
        return load_robot_text(text, filename=shown, expected_name=name)

    def entries(self) -> list[CatalogEntry]:
        out = []
        for name in self.names():
            try:
                out.append(CatalogEntry(name, self.load(name), None))
            except RobotDescriptionError as exc:
                out.append(CatalogEntry(name, None, exc))
        return out
