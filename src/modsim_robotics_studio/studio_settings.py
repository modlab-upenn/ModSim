"""Local Studio defaults, independent of project files and simulator startup.

Only an explicit save creates ``studio.toml`` in the selected ModSim home.
Interpreter strings are retained without resolving or executing them; the
launch boundary resolves relative defaults against that home before preflight.
"""

from __future__ import annotations

import json
import logging
import os
import tempfile
import tomllib
import unicodedata
from contextlib import suppress
from dataclasses import dataclass
from pathlib import Path
from typing import cast

from modsim_robotics.user_data import resolve_user_home

_LOGGER = logging.getLogger(__name__)


@dataclass(frozen=True, slots=True)
class StudioSettings:
    """Immutable local defaults used when a project has no interpreter override.

    Args:
        isaacsim_python: Dedicated Isaac Sim Python executable string. Surrounding
            spaces are trimmed; an empty string or None uses the environment
            fallback. Relative paths and ``~`` are retained for launch resolution.
            File existence and executable readiness are checked only at preflight.

    Raises:
        ValueError: The interpreter is not a string/None or contains control characters.
    """

    isaacsim_python: str | None = None

    def __post_init__(self) -> None:
        value = cast(object, self.isaacsim_python)
        if value is not None:
            if not isinstance(value, str):
                raise ValueError("Isaac Sim Python must be a path string or None.")
            if any(unicodedata.category(character) == "Cc" for character in value):
                raise ValueError("Isaac Sim Python cannot contain control characters.")
            object.__setattr__(self, "isaacsim_python", value.strip() or None)


def load_studio_settings(home: str | Path | None = None) -> StudioSettings:
    """Read local defaults without initializing storage or inspecting an interpreter.

    Args:
        home: ModSim home. None follows MODSIM_PATH, legacy MODSIM_HOME, then
            ``~/.modsim``. Reading never creates this directory or any file.

    Returns:
        Validated defaults, or empty defaults if the file is absent. Invalid,
        unsafe, or unreadable files log a warning and return empty defaults
        without rewriting the original file.
    """
    try:
        path = resolve_user_home(home) / "studio.toml"
        if path.is_symlink():
            raise ValueError(f"Refusing symbolic-link Studio settings: '{path}'.")
        with path.open("rb") as stream:
            document: dict[str, object] = tomllib.load(stream)
        runtime = document.get("runtime", {})
        if not isinstance(runtime, dict):
            raise ValueError("Studio settings require a [runtime] table.")
        value = cast(dict[str, object], runtime).get("isaacsim_python")
        if value is not None and not isinstance(value, str):
            raise ValueError("runtime.isaacsim_python must be a string.")
        return StudioSettings(isaacsim_python=value)
    except FileNotFoundError:
        return StudioSettings()
    except (OSError, ValueError, RuntimeError) as error:
        _LOGGER.warning("Cannot read Studio settings; using defaults: %s", error)
        return StudioSettings()


def save_studio_settings(settings: StudioSettings, home: str | Path | None = None) -> None:
    """Atomically save an explicit local preference to the selected home's studio.toml.

    Args:
        settings: Validated local defaults. A cleared interpreter omits its TOML
            key, allowing the environment fallback without persisting its value.
        home: ModSim home, resolved with the same rules as reading.

    Raises:
        ValueError: The settings file is a symbolic link or the home path is invalid.
        OSError: Storage creation, writing, or atomic replacement fails. Existing
            settings remain intact when replacement fails.
        RuntimeError: The selected home cannot be resolved.
    """
    root = resolve_user_home(home)
    path = root / "studio.toml"
    if path.is_symlink():
        raise ValueError(f"Refusing symbolic-link Studio settings: '{path}'.")
    text = "# Local Studio defaults; project settings and Robot Packs are separate.\n[runtime]\n"
    if settings.isaacsim_python is not None:
        text += f"isaacsim_python = {json.dumps(settings.isaacsim_python, ensure_ascii=False)}\n"
    root.mkdir(parents=True, exist_ok=True)
    staged: Path | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            prefix=".studio-",
            suffix=".toml.tmp",
            dir=root,
            delete=False,
        ) as stream:
            staged = Path(stream.name)
            stream.write(text)
            stream.flush()
            os.fsync(stream.fileno())
        if path.is_symlink():
            raise ValueError(f"Refusing symbolic-link Studio settings: '{path}'.")
        os.replace(staged, path)
        staged = None
    finally:
        if staged is not None:
            with suppress(OSError):
                staged.unlink(missing_ok=True)
