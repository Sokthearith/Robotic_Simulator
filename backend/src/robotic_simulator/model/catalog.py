"""Find robot files: the built-in ``robots/<name>.yaml`` and the user's (ADR-0019).

**Built-in robots** (``source: "builtin"``) are read from, in order: the
``ROBOTIC_SIMULATOR_ROBOTS`` environment variable, ``robots/`` at the
repository root (a source checkout), or the copy shipped inside the package
(an installed wheel). The app never writes there.

**User robots** (``source: "user"``, made in the robot editor) live in the
user data folder's ``robots/``: ``~/.robotic_simulator/robots/<name>.yaml``.
``ROBOTIC_SIMULATOR_HOME`` moves the whole data folder (tests point it at a
temporary folder); ``RobotCatalog(user_directory=...)`` overrides it for one
catalog. Rules (docs/ROBOT_DESCRIPTION.md §13):

- user names are ``[a-z0-9_-]{1,64}``, and not a reserved device name;
- a user robot can't take a built-in name (a user file that does is skipped,
  with a log line);
- writes are atomic (a temporary file in the same folder, then a rename) and
  never leave the folder;
- a user file that doesn't load is listed with its problems, like a broken
  built-in one: it never stops the app.
"""

from __future__ import annotations

import logging
import os
import re
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

from robotic_simulator.model.loader import (
    Problem,
    RobotDescriptionError,
    load_robot_text,
)
from robotic_simulator.model.robot import RobotModel

log = logging.getLogger(__name__)

ROBOTS_ENV = "ROBOTIC_SIMULATOR_ROBOTS"
HOME_ENV = "ROBOTIC_SIMULATOR_HOME"
_PACKAGE = Path(__file__).resolve().parent.parent
_NAME = re.compile(r"^[a-z][a-z0-9_]*$")
USER_NAME = re.compile(r"^[a-z0-9_-]{1,64}$")
"""A user robot's file name (without ``.yaml``), ROBOT_DESCRIPTION.md §13."""
RESERVED_NAMES = frozenset(
    {"con", "prn", "aux", "nul"} | {f"com{i}" for i in range(10)} | {f"lpt{i}" for i in range(10)}
)
"""Names Windows keeps for devices: a file can't have them there."""

Source = Literal["builtin", "user"]


def default_robots_dir() -> Path:
    env = os.environ.get(ROBOTS_ENV)
    if env:
        return Path(env)
    checkout = _PACKAGE.parent.parent.parent / "robots"  # backend/src/robotic_simulator -> repo
    if checkout.is_dir():
        return checkout
    return _PACKAGE / "robots"


def default_data_dir() -> Path:
    """The user data folder: ``ROBOTIC_SIMULATOR_HOME``, else ``~/.robotic_simulator``."""
    env = os.environ.get(HOME_ENV)
    if env:
        return Path(env).expanduser()
    return Path.home() / ".robotic_simulator"


def default_user_robots_dir() -> Path:
    return default_data_dir() / "robots"


def user_name_problem(name: str) -> str | None:
    """Why ``name`` can't name a user robot file, in plain words, or ``None``."""
    if not USER_NAME.match(name):
        return (
            f"'{name}' can't be a robot name: use 1 to 64 lower-case letters,"
            " digits, '_' or '-' (no spaces, dots or slashes)"
        )
    if name in RESERVED_NAMES:
        return f"'{name}' is a reserved device name on Windows: pick another name"
    return None


class RobotNameError(ValueError):
    """A user robot name that the rules refuse (the message says why)."""


class BuiltinRobotError(PermissionError):
    """A write or delete that would touch a built-in robot."""


@dataclass(frozen=True)
class CatalogEntry:
    name: str
    model: RobotModel | None
    error: RobotDescriptionError | None
    source: Source = "builtin"


class RobotCatalog:
    """Built-in and user robot files. Files are re-read on every call, so edits show up at once."""

    def __init__(self, directory: Path | None = None, user_directory: Path | None = None) -> None:
        self.directory = directory or default_robots_dir()
        self._user_directory = user_directory

    @property
    def user_directory(self) -> Path:
        """Where user robots live (read each time, so ``ROBOTIC_SIMULATOR_HOME`` can move it)."""
        return self._user_directory or default_user_robots_dir()

    # ----- names -----
    def builtin_names(self) -> list[str]:
        if not self.directory.is_dir():
            return []
        return sorted(p.stem for p in self.directory.glob("*.yaml") if _NAME.match(p.stem))

    def user_names(self) -> list[str]:
        """User robots, without those a built-in robot hides (logged)."""
        folder = self.user_directory
        if not folder.is_dir():
            return []
        builtins = set(self.builtin_names())
        out = []
        for p in sorted(folder.glob("*.yaml")):
            if not p.is_file() or user_name_problem(p.stem) is not None:
                continue
            if p.stem in builtins:
                log.warning("user robot %s is skipped: a built-in robot has that name", p)
                continue
            out.append(p.stem)
        return out

    def names(self) -> list[str]:
        return sorted({*self.builtin_names(), *self.user_names()})

    def source(self, name: str) -> Source | None:
        if self._builtin_path(name) is not None:
            return "builtin"
        if self.user_path(name) is not None:
            return "user"
        return None

    # ----- paths -----
    def _builtin_path(self, name: str) -> Path | None:
        if not _NAME.match(name):
            return None
        path = self.directory / f"{name}.yaml"
        return path if path.is_file() else None

    def user_file(self, name: str) -> Path:
        """Where the user robot ``name`` is (or would be) saved.

        Raises ``RobotNameError`` for a name the rules refuse; the result never
        leaves ``user_directory``.
        """
        problem = user_name_problem(name)
        if problem is not None:
            raise RobotNameError(problem)
        folder = self.user_directory.resolve()
        path = folder / f"{name}.yaml"
        if path.parent != folder:  # can't happen with the pattern; kept as a guard
            raise RobotNameError(f"'{name}' points outside the robots folder")
        return path

    def user_path(self, name: str) -> Path | None:
        """The user robot file ``name``, if it exists and no built-in robot hides it."""
        try:
            path = self.user_file(name)
        except RobotNameError:
            return None
        if not path.is_file() or self._builtin_path(name) is not None:
            return None
        return path

    def path(self, name: str) -> Path | None:
        return self._builtin_path(name) or self.user_path(name)

    # ----- reading -----
    def _shown(self, path: Path, source: Source) -> str:
        """How errors name the file: ``robots/<name>.yaml`` or ``~/.robotic_simulator/…``."""
        if source == "builtin":
            return f"{self.directory.name}/{path.name}"
        try:
            return f"~/{path.relative_to(Path.home().resolve())}"
        except (ValueError, RuntimeError):  # not under the home folder, or no home
            return str(path)

    def text(self, name: str) -> str:
        """The robot file's text. Raises ``KeyError`` for an unknown name."""
        path = self.path(name)
        if path is None:
            raise KeyError(name)
        return path.read_text(encoding="utf-8")

    def load(self, name: str) -> RobotModel:
        """Raise ``KeyError`` for an unknown name, ``RobotDescriptionError`` for a bad file."""
        source = self.source(name)
        path = self.path(name)
        if path is None or source is None:
            raise KeyError(name)
        shown = self._shown(path, source)
        try:
            text = path.read_text(encoding="utf-8")
        except UnicodeDecodeError as exc:
            raise RobotDescriptionError([Problem(shown, 1, f"not UTF-8 text: {exc}")]) from exc
        except OSError as exc:
            raise RobotDescriptionError([Problem(shown, 1, f"can't be read: {exc}")]) from exc
        return load_robot_text(text, filename=shown, expected_name=name)

    def entries(self) -> list[CatalogEntry]:
        out = []
        for name in self.names():
            source = self.source(name) or "builtin"
            try:
                out.append(CatalogEntry(name, self.load(name), None, source))
            except RobotDescriptionError as exc:
                out.append(CatalogEntry(name, None, exc, source))
            except KeyError:  # removed while listing
                continue
        return out

    # ----- writing (user robots only) -----
    def save_user(self, name: str, text: str) -> Path:
        """Write ``text`` as the user robot ``name``, atomically.

        Raises ``RobotNameError`` for a refused name and ``BuiltinRobotError`` if a
        built-in robot has the name. Overwrites an existing user robot.
        """
        path = self.user_file(name)
        if self._builtin_path(name) is not None:
            raise BuiltinRobotError(f"'{name}' is a built-in robot: save yours under another name")
        path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(prefix=f".{name}.", suffix=".tmp", dir=path.parent)
        try:
            with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
                fh.write(text)
                fh.flush()
                os.fsync(fh.fileno())
            os.replace(tmp, path)
        except BaseException:
            Path(tmp).unlink(missing_ok=True)
            raise
        return path

    def delete_user(self, name: str) -> None:
        """Remove the user robot ``name``.

        Raises ``BuiltinRobotError`` for a built-in robot, ``KeyError`` for an
        unknown name (or one the rules refuse).
        """
        if self._builtin_path(name) is not None:
            raise BuiltinRobotError(
                f"'{name}' is a built-in robot: only robots made in the editor can be deleted"
            )
        path = self.user_path(name)
        if path is None:
            raise KeyError(name)
        path.unlink()
