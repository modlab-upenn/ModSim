"""Best-effort local project history without GUI, pack loading, or startup writes.

Reading history never creates the ModSim home. Only recording a successfully
opened/created project, or explicitly removing a recent entry, writes history.
Project manifests and their contents are never changed by this service.
"""

from __future__ import annotations

import json
import logging
import os
import tempfile
from contextlib import suppress
from dataclasses import dataclass
from pathlib import Path
from typing import cast

from modsim_robotics.user_data import resolve_user_home

_LOGGER = logging.getLogger(__name__)
_PROJECT_FILENAME = "project.modsim.yaml"
_HISTORY_FILENAME = "recent_projects.json"
_MAX_PROJECTS = 10


@dataclass(frozen=True, slots=True)
class RecentProject:
    """One recent project's location, display name, and current availability."""

    path: Path
    name: str
    available: bool


class RecentProjectsStore:
    """Read and atomically update at most ten local project history entries.

    Args:
        home: Selected ModSim home. None follows MODSIM_PATH, legacy MODSIM_HOME,
            then ~/.modsim. Resolving the home does not initialize it. Invalid
            preferences and I/O failures are logged and never raised to callers.
    """

    def __init__(self, home: str | Path | None = None) -> None:
        self._path: Path | None = None
        try:
            self._path = resolve_user_home(home) / _HISTORY_FILENAME
        except (OSError, ValueError, RuntimeError) as error:
            _LOGGER.warning("Cannot resolve recent-project history: %s", error)

    @property
    def history_path(self) -> Path | None:
        """Return the local history file without creating it.

        Returns:
            Absolute JSON location, or None if the selected home is invalid.
        """
        return self._path

    def entries(self) -> tuple[RecentProject, ...]:
        """Read most-recent-first project metadata without opening project files.

        Returns:
            At most ten canonical, deduplicated entries. Missing manifests stay
            present with available=False. Corrupt or inaccessible history yields
            an empty tuple and a log message; it is not rewritten automatically.
        """
        path = self._path
        if path is None:
            return ()
        try:
            if path.is_symlink():
                raise ValueError("history files cannot be symbolic links")
            if not path.exists():
                return ()
            if path.stat().st_size > 1_048_576:
                raise ValueError("history exceeds the 1 MiB size limit")
            raw = cast(object, json.loads(path.read_text(encoding="utf-8")))
            if not isinstance(raw, dict):
                raise ValueError("history must be a JSON object")
            document = cast(dict[str, object], raw)
            if (
                set(document) != {"schema_version", "projects"}
                or type(document["schema_version"]) is not int
                or document["schema_version"] != 1
            ):
                raise ValueError("unsupported recent-project history schema")
            rows = document["projects"]
            if not isinstance(rows, list):
                raise ValueError("history projects must be an array")
            result: list[RecentProject] = []
            seen: set[str] = set()
            for raw_row in cast(list[object], rows):
                if not isinstance(raw_row, dict):
                    raise ValueError("history entries must be objects")
                row = cast(dict[str, object], raw_row)
                if (
                    set(row) != {"path", "name"}
                    or not isinstance(row["path"], str)
                    or not isinstance(row["name"], str)
                    or not _valid_name(row["name"])
                ):
                    raise ValueError("history entries require a path and display name")
                if not Path(row["path"]).is_absolute():
                    raise ValueError("history manifest paths must be absolute")
                manifest = _canonical_manifest(row["path"])
                key = _path_key(manifest)
                if key not in seen:
                    seen.add(key)
                    result.append(RecentProject(manifest, row["name"], _available(manifest)))
                if len(result) == _MAX_PROJECTS:
                    break
            return tuple(result)
        except (OSError, ValueError, RuntimeError) as error:
            _LOGGER.warning("Cannot read recent-project history '%s': %s", path, error)
            return ()

    def record(self, path: str | Path, name: str) -> bool:
        """Record a successfully opened project at the front of local history.

        Args:
            path: Existing project manifest or its containing directory. Symlink
                aliases are canonicalized for deduplication, never executed.
            name: Human-readable project name, stored independently of its files.

        Returns:
            True if history was saved. False after invalid input or a logged I/O
            failure, so project creation/opening can still succeed independently.
        """
        try:
            manifest = _canonical_manifest(path)
            if not _available(manifest) or not _valid_name(name):
                raise ValueError("record an existing project manifest with a display name")
            key = _path_key(manifest)
            previous = tuple(entry for entry in self.entries() if _path_key(entry.path) != key)
            return self._write((RecentProject(manifest, name, True), *previous)[:_MAX_PROJECTS])
        except (OSError, ValueError, RuntimeError) as error:
            _LOGGER.warning("Cannot record recent project '%s': %s", path, error)
            return False

    def remove(self, path: str | Path) -> bool:
        """Remove only a recent-list entry, preserving the project on disk.

        Args:
            path: Manifest path or existing project directory, including a missing
                manifest retained in the recent list.

        Returns:
            True when removed or already absent; False on a logged persistence
            failure. Removing an absent entry does not initialize storage.
        """
        try:
            key = _path_key(_canonical_manifest(path))
            current = self.entries()
            remaining = tuple(entry for entry in current if _path_key(entry.path) != key)
            return True if len(remaining) == len(current) else self._write(remaining)
        except (OSError, ValueError, RuntimeError) as error:
            _LOGGER.warning("Cannot remove recent project '%s': %s", path, error)
            return False

    def _write(self, entries: tuple[RecentProject, ...]) -> bool:
        path = self._path
        if path is None:
            return False
        staged: Path | None = None
        try:
            if path.is_symlink():
                raise ValueError("history files cannot be symbolic links")
            path.parent.mkdir(parents=True, exist_ok=True)
            payload = {
                "schema_version": 1,
                "projects": [{"path": str(entry.path), "name": entry.name} for entry in entries],
            }
            with tempfile.NamedTemporaryFile(
                mode="w",
                encoding="utf-8",
                prefix=".recent-projects-",
                suffix=".json.tmp",
                dir=path.parent,
                delete=False,
            ) as stream:
                staged = Path(stream.name)
                json.dump(payload, stream, indent=2)
                stream.write("\n")
                stream.flush()
                os.fsync(stream.fileno())
            if path.is_symlink():
                raise ValueError("history files cannot be symbolic links")
            os.replace(staged, path)
            staged = None
            return True
        except (OSError, ValueError, RuntimeError) as error:
            _LOGGER.warning("Cannot save recent-project history '%s': %s", path, error)
            return False
        finally:
            if staged is not None:
                with suppress(OSError):
                    staged.unlink(missing_ok=True)


def _canonical_manifest(value: str | Path) -> Path:
    path = Path(value).expanduser()
    if path.name != _PROJECT_FILENAME and path.is_dir():
        path /= _PROJECT_FILENAME
    if path.name != _PROJECT_FILENAME:
        raise ValueError(f"recent projects must identify {_PROJECT_FILENAME}")
    resolved = path.resolve(strict=False)
    if resolved.name != _PROJECT_FILENAME:
        raise ValueError(f"recent projects must resolve to {_PROJECT_FILENAME}")
    return resolved


def _path_key(path: Path) -> str:
    return os.path.normcase(str(path))


def _valid_name(name: str) -> bool:
    return bool(name.strip()) and not any(ord(char) < 32 or ord(char) == 127 for char in name)


def _available(path: Path) -> bool:
    try:
        return path.is_file()
    except (OSError, ValueError, RuntimeError):
        return False
