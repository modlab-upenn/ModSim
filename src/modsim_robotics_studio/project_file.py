"""Portable Studio project references and named runs, independent of Qt and engines.

Project edits are immutable snapshots. Mutators stage changes in memory; only
``create`` and ``save`` write files. Opening a project never executes scripts,
loads mechanical assets, or constructs a backend.
"""

from __future__ import annotations

import io
import os
import re
import tempfile
import unicodedata
from collections.abc import Mapping
from dataclasses import dataclass, field, fields, replace
from pathlib import Path, PurePosixPath
from types import MappingProxyType
from typing import Any, Literal, TypeVar, cast

from pydantic import BaseModel, ConfigDict, Field, ValidationError, field_validator, model_validator
from ruamel.yaml import YAML
from ruamel.yaml.error import YAMLError

from modsim_robotics.runtime.demos import RuntimeDemo
from modsim_robotics.runtime.inspector_runner import RuntimeInspectorConfig
from modsim_robotics.user_data import resolve_robot_pack, resolve_robot_pack_library

PROJECT_FILE_NAME = "project.modsim.yaml"
_IDENTIFIER = re.compile(r"^[A-Za-z][A-Za-z0-9_-]{0,63}$")
_LOCAL_SETTINGS = {"pack_path", "script_path", "isaacsim_python", "isaacsim_python_path"}
_Model = TypeVar("_Model", bound=BaseModel)


class ProjectFileError(ValueError):
    """Raised when a Studio project, reference, or run document is invalid."""


class _StrictModel(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True, strict=True, allow_inf_nan=False)

    @field_validator("name", check_fields=False)
    @classmethod
    def _check_name(cls, value: str) -> str:
        if not value.strip() or any(ord(char) < 32 or ord(char) == 127 for char in value):
            raise ValueError("name must contain visible text without control characters")
        return value


class RobotPackReference(_StrictModel):
    """A project path, exact library-relative location, or selected library identity."""

    path: str | None = None
    selector: str | None = None
    library_path: str | None = None

    @model_validator(mode="after")
    def _validate_reference(self) -> RobotPackReference:
        if sum(value is not None for value in (self.path, self.selector, self.library_path)) != 1:
            raise ValueError(
                "a Robot Pack reference requires exactly one path, selector or library_path"
            )
        if self.path is not None:
            _relative_path(self.path, allow_parent=True)
        if self.library_path is not None:
            _relative_path(self.library_path)
        if self.selector is not None and not re.fullmatch(
            r"[A-Za-z][A-Za-z0-9_-]*(?:@[A-Za-z0-9][A-Za-z0-9.+_-]*)?", self.selector
        ):
            raise ValueError("selector must be a library ID or ID@VERSION")
        return self


class ProjectSettings(_StrictModel):
    """Store optional project preferences independently of portable named runs.

    Args:
        isaacsim_python: Explicit Isaac Sim interpreter path, or None for runtime
            fallback selection. Surrounding spaces are trimmed and blank values
            become None. This model neither expands nor checks the path, allowing
            projects to open on machines where the interpreter is unavailable.
    """

    isaacsim_python: str | None = None

    @field_validator("isaacsim_python", mode="before")
    @classmethod
    def _read_isaacsim_python(cls, value: object) -> str | None:
        if value is None:
            return None
        if not isinstance(value, str):
            raise ValueError("isaacsim_python must be a path string or None")
        if any(unicodedata.category(char) == "Cc" for char in value):
            raise ValueError("isaacsim_python cannot contain control characters")
        return value.strip() or None


class RunSettings(_StrictModel):
    """Portable runtime inputs in canonical SI, without pack or machine paths."""

    demo: RuntimeDemo = RuntimeDemo.DOCK
    module_type: str | None = None
    backend: str = "mujoco"
    fixed_connector: str | None = None
    moving_connector: str | None = None
    connector_gap_m: float | None = Field(default=None, ge=0)
    orientation_rad: float = 0.0
    approach_m_s: float = Field(default=0.03, gt=0)
    retract_m_s: float | None = Field(default=None, ge=0)
    duration_s: float = Field(default=4.0, gt=0)
    dt_s: float = Field(default=0.002, gt=0)
    undock_at_s: float | None = Field(default=None, ge=0)
    gravity: bool = False
    ground: bool = False
    height_m: float = 0.0
    view_id: str | None = None
    publish_hz: float = Field(default=20.0, gt=0)
    viewer_enabled: bool = False
    real_time_factor: float = Field(default=1.0, gt=0)

    @field_validator("demo", mode="before")
    @classmethod
    def _read_demo(cls, value: object) -> RuntimeDemo:
        if not isinstance(value, str | RuntimeDemo):
            raise ValueError("demo must be a known demonstration identifier")
        return RuntimeDemo(value)


class RunConfiguration(_StrictModel):
    """One named run referencing a project pack and an optional local script."""

    name: str = Field(min_length=1)
    robot_pack: str
    settings: RunSettings = Field(default_factory=RunSettings)
    script: str | None = None

    @field_validator("robot_pack")
    @classmethod
    def _check_pack(cls, value: str) -> str:
        return _identifier(value)

    @field_validator("script")
    @classmethod
    def _check_script(cls, value: str | None) -> str | None:
        if value is not None:
            _project_relative(value, "scripts", ".py")
        return value

    @property
    def config(self) -> dict[str, Any]:
        """Return a detached dictionary of portable launch settings.

        Returns:
            Canonical SI settings with the typed demonstration identifier.
        """
        return self.settings.model_dump(mode="python")

    def to_runtime_config(self, pack_path: str | Path) -> RuntimeInspectorConfig:
        """Attach a resolved pack path without executing or validating an engine.

        Args:
            pack_path: Pack directory resolved by the owning Studio project.

        Returns:
            Launch request containing the saved settings. The caller attaches
            the explicitly resolved script path separately when one is selected.
        """
        return RuntimeInspectorConfig(pack_path=Path(pack_path), **self.config)


class _Manifest(_StrictModel):
    schema_version: Literal["0.1"]
    name: str = Field(min_length=1)
    settings: ProjectSettings = Field(default_factory=ProjectSettings)
    robot_packs: dict[str, RobotPackReference] = Field(default_factory=dict)
    default_run: str | None = None
    runs: dict[str, str] = Field(default_factory=dict)

    @model_validator(mode="after")
    def _check_references(self) -> _Manifest:
        for identifier in self.robot_packs:
            _identifier(identifier)
        for identifier, path in self.runs.items():
            _identifier(identifier)
            _project_relative(path, "runs", ".yaml")
        # Path joins normalize redundant separators and '.' components. Compare
        # that same identity before accepting independently editable run files.
        if len({PurePosixPath(path) for path in self.runs.values()}) != len(self.runs):
            raise ValueError("each named run must use its own document")
        if self.default_run is not None and self.default_run not in self.runs:
            raise ValueError("default_run must name an existing run")
        return self


@dataclass(frozen=True, slots=True)
class StudioProjectFile:
    """Immutable project metadata and staged changes, separate from pack editing.

    Use ``open`` or ``create`` to obtain a project. Add/remove operations return
    dirty snapshots; call ``save`` explicitly to persist them. ``home`` is local
    resolution context and is never serialized.
    """

    path: Path
    _manifest: _Manifest = field(repr=False)
    home: Path | None = field(default=None, repr=False)
    dirty: bool = False
    _pending_runs: Mapping[str, RunConfiguration] = field(
        default_factory=dict[str, RunConfiguration], repr=False
    )
    _deleted_runs: frozenset[str] = field(default_factory=frozenset[str], repr=False)

    @classmethod
    def create(
        cls,
        directory: str | Path,
        name: str,
        pack_path: str | Path | None = None,
        *,
        home: str | Path | None = None,
    ) -> StudioProjectFile:
        """Create an empty project directory, optionally referencing an existing pack.

        Args:
            directory: New project root; existing unrelated files are retained.
            name: Human-readable project name.
            pack_path: Optional existing pack directory; assets are referenced,
                never copied. None creates a project without a selected robot.
            home: Optional local library home for resolving selector references.

        Returns:
            Clean, saved project with runs, scripts and results folders. Referenced
            Robot Packs remain in their existing locations or the shared library.

        Raises:
            FileExistsError: A project manifest already exists.
            ProjectFileError: Metadata is invalid or a reserved path is unsafe.
            OSError: Directories or files cannot be created.
        """
        root = Path(directory).expanduser().absolute()
        path = root / PROJECT_FILE_NAME
        if path.exists() or path.is_symlink():
            raise FileExistsError(path)
        _ensure_directories(root)
        project = cls(
            path.resolve(),
            _validate(_Manifest, {"schema_version": "0.1", "name": name}),
            _home_path(home),
            dirty=True,
        )
        if pack_path is not None:
            project = project.add_pack(pack_path)
        project = project.save()
        ignore = root / ".gitignore"
        if not ignore.exists():
            _write_documents({ignore: b"results/\n"})
        return project

    @classmethod
    def open(cls, path: str | Path, *, home: str | Path | None = None) -> StudioProjectFile:
        """Read a project and validate named runs without loading packs or scripts.

        Args:
            path: Project directory or project.modsim.yaml manifest.
            home: Local library home; this resolution context is never serialized.

        Returns:
            Clean project whose declared runs contain strict portable settings.

        Raises:
            ProjectFileError: YAML, schema, references, or project paths are unsafe.
            OSError: The manifest or a referenced run cannot be read.
        """
        source = Path(path).expanduser().absolute()
        if source.is_dir():
            source /= PROJECT_FILE_NAME
        if source.is_symlink():
            raise ProjectFileError("project manifests cannot be symbolic links")
        project = cls(source.resolve(), _validate(_Manifest, _read_yaml(source)), _home_path(home))
        for identifier in project.runs:
            project.load_run(identifier)
        return project

    @property
    def root(self) -> Path:
        """Return the project directory.

        Returns:
            Absolute directory containing the manifest.
        """
        return self.path.parent

    @property
    def name(self) -> str:
        """Return the human-readable project name.

        Returns:
            Name stored in the manifest.
        """
        return self._manifest.name

    @property
    def settings(self) -> ProjectSettings:
        """Return project preferences without resolving their interpreter path.

        Returns:
            Frozen settings stored in the manifest, independently of named runs.
        """
        return self._manifest.settings

    @property
    def robot_packs(self) -> Mapping[str, RobotPackReference]:
        """Return immutable pack reference metadata.

        Returns:
            Reference identifiers mapped to relative paths or library selectors.
        """
        return MappingProxyType(self._manifest.robot_packs)

    @property
    def packs(self) -> Mapping[str, RobotPackReference]:
        """Return the project's pack references.

        Returns:
            The same read-only reference mapping as robot_packs.
        """
        return self.robot_packs

    @property
    def runs(self) -> Mapping[str, str]:
        """Return the named run document locations.

        Returns:
            Read-only run identifiers mapped to project-relative YAML paths.
        """
        return MappingProxyType(self._manifest.runs)

    @property
    def default_run(self) -> str | None:
        """Return the selected named run.

        Returns:
            A run identifier or None when the project has no selected run.
        """
        return self._manifest.default_run

    @property
    def script_paths(self) -> tuple[Path, ...]:
        """Discover Python files directly under scripts without importing them.

        Returns:
            Safe absolute script paths in deterministic filename order.

        Raises:
            ProjectFileError: A discovered script escapes the project via a symlink.
        """
        return tuple(
            self.resolve_script(f"scripts/{path.name}")
            for path in sorted((self.root / "scripts").glob("*.py"))
            if path.is_file()
        )

    def resolve_script(self, script: str | Path) -> Path:
        """Resolve a selected script strictly inside this project's scripts folder.

        Args:
            script: Project-relative script name or an absolute local script path.

        Returns:
            Existing regular Python file inside scripts.

        Raises:
            ProjectFileError: The path escapes, uses a symlink, or is not a Python file.
        """
        value = _as_project_relative(self.root, script)
        _project_relative(value, "scripts", ".py")
        candidate = _inside(self.root, value)
        if not candidate.is_file():
            raise ProjectFileError(f"script does not exist: {value}")
        return candidate

    def resolve_pack(self, reference: str) -> Path:
        """Resolve one explicit pack reference without loading its mechanical assets.

        Args:
            reference: Identifier from robot_packs.

        Returns:
            Local pack directory. Relative external paths are permitted explicitly.

        Raises:
            KeyError: The reference is unknown.
            modsim_robotics.user_data.UserDataError: A selector cannot be resolved.
        """
        ref = self.robot_packs[reference]
        if ref.library_path is not None:
            library = resolve_robot_pack_library(self.home).resolve()
            return _inside(library, ref.library_path)
        return (
            (self.root / ref.path).resolve()
            if ref.path is not None
            else resolve_robot_pack(ref.selector, home=self.home)
        )

    def load_run(self, identifier: str) -> RunConfiguration:
        """Read a saved or staged named run without executing its script.

        Args:
            identifier: Identifier from runs.

        Returns:
            Strict run configuration, including any unsaved staged edit.

        Raises:
            KeyError: The run is unknown.
            ProjectFileError: YAML, pack reference, settings, or script is invalid.
            OSError: A saved run cannot be read.
        """
        relative = self.runs[identifier]
        run = self._pending_runs.get(identifier)
        if run is None:
            run = _validate(RunConfiguration, _read_yaml(_inside(self.root, relative)))
        if run.robot_pack not in self.robot_packs:
            raise ProjectFileError(f"run '{identifier}' references unknown pack '{run.robot_pack}'")
        if run.script is not None:
            self.resolve_script(run.script)
        return run

    def add_pack(
        self,
        path: str | Path | None = None,
        *,
        selector: str | None = None,
        library_path: str | Path | None = None,
        ref: str | None = None,
    ) -> StudioProjectFile:
        """Stage one pack reference without copying or rewriting pack assets.

        Args:
            path: Explicit pack directory, interpreted relative to the working
                directory. Mutually exclusive with selector and library_path.
            selector: Library ID or ID@VERSION; mutually exclusive with path and
                library_path. Selection errors remain explicit at resolution.
            library_path: Exact relative location inside the selected ModSim
                library. It cannot escape or traverse symbolic links.
            ref: Stable project reference ID. None derives a unique readable ID.

        Returns:
            Dirty project snapshot containing the additional reference.

        Raises:
            ProjectFileError: The reference is invalid, duplicated, or ambiguous.
        """
        if sum(value is not None for value in (path, selector, library_path)) != 1:
            raise ProjectFileError("supply exactly one pack path, selector or library_path")
        if path is not None:
            absolute = Path(path).expanduser().absolute()
            reference = _validate(
                RobotPackReference, {"path": Path(os.path.relpath(absolute, self.root)).as_posix()}
            )
            suggested = absolute.name
        elif library_path is not None:
            relative = Path(library_path).as_posix()
            reference = _validate(RobotPackReference, {"library_path": relative})
            library = resolve_robot_pack_library(self.home).resolve()
            _inside(library, relative)
            suggested = PurePosixPath(relative).parent.name or "pack"
        else:
            reference = _validate(RobotPackReference, {"selector": selector})
            suggested = cast(str, selector).partition("@")[0]
        identifier = (
            _identifier(ref) if ref is not None else _unique_id(suggested, self.robot_packs)
        )
        if identifier in self.robot_packs:
            raise ProjectFileError(f"pack reference already exists: {identifier}")
        return self._changed(robot_packs={**self.robot_packs, identifier: reference})

    def add_library_pack(self, path: str | Path, *, ref: str | None = None) -> StudioProjectFile:
        """Stage an exact library association without copying or selecting by identity.

        Args:
            path: Installed pack directory inside the configured Robot Pack library.
            ref: Optional stable project reference ID; None derives a unique ID.

        Returns:
            Dirty project snapshot with a library-relative reference. Moving the
            project or library home does not embed machine-specific absolute paths.

        Raises:
            ProjectFileError: The selected directory is outside the library or
                traverses a symlink, or the reference ID already exists.
            modsim_robotics.user_data.UserDataError: Library configuration is invalid.
        """
        library = resolve_robot_pack_library(self.home).resolve()
        selected = Path(path).expanduser().absolute()
        try:
            relative = selected.relative_to(library).as_posix()
        except ValueError as error:
            raise ProjectFileError(
                "the pack must be inside the configured Robot Pack library"
            ) from error
        return self.add_pack(library_path=relative, ref=ref)

    def save_run(
        self,
        identifier: str,
        config: RuntimeInspectorConfig,
        *,
        robot_pack: str | None = None,
        script: str | Path | None = None,
        name: str | None = None,
    ) -> StudioProjectFile:
        """Stage a named run; call save explicitly to write it to disk.

        Args:
            identifier: Stable run ID, also used for a new run's YAML filename.
            config: Typed runtime settings in canonical SI; pack and machine
                paths are excluded from persistence.
            robot_pack: Project pack reference. None reuses the run's reference
                or selects the project's sole reference.
            script: Optional local Python script, stored relative to the project.
                None uses config.script_path when present, otherwise demo mode.
            name: Display name; None preserves the existing name or uses the ID.

        Returns:
            Dirty snapshot with the staged run selected as default_run.

        Raises:
            ProjectFileError: IDs, settings, selected pack, or script are invalid.
        """
        _identifier(identifier)
        existing = self.load_run(identifier) if identifier in self.runs else None
        reference = robot_pack or (existing.robot_pack if existing is not None else None)
        if reference is None and len(self.robot_packs) == 1:
            reference = next(iter(self.robot_packs))
        if reference not in self.robot_packs:
            raise ProjectFileError("select an existing project Robot Pack reference")
        selected_script = script if script is not None else getattr(config, "script_path", None)
        relative_script = None
        if selected_script is not None:
            relative_script = self.resolve_script(selected_script).relative_to(self.root).as_posix()
        settings = {
            item.name: getattr(config, item.name)
            for item in fields(config)
            if item.name not in _LOCAL_SETTINGS
        }
        run = _validate(
            RunConfiguration,
            {
                "name": name
                if name is not None
                else existing.name
                if existing is not None
                else identifier,
                "robot_pack": reference,
                "settings": settings,
                "script": relative_script,
            },
        )
        changed = self._changed(
            runs={**self.runs, identifier: self.runs.get(identifier, f"runs/{identifier}.yaml")},
            default_run=identifier,
        )
        return replace(
            changed,
            _pending_runs=MappingProxyType({**self._pending_runs, identifier: run}),
            _deleted_runs=self._deleted_runs - {changed.runs[identifier]},
        )

    def delete_run(self, identifier: str) -> StudioProjectFile:
        """Stage removal of a named run and its document.

        Args:
            identifier: Existing run ID.

        Returns:
            Dirty snapshot; deleting the selected run clears default_run.

        Raises:
            KeyError: The run is unknown.
        """
        self.runs[identifier]
        changed = self._changed(
            runs={key: value for key, value in self.runs.items() if key != identifier},
            default_run=None if self.default_run == identifier else self.default_run,
        )
        return replace(
            changed,
            _pending_runs=MappingProxyType(
                {key: run for key, run in self._pending_runs.items() if key != identifier}
            ),
            _deleted_runs=self._deleted_runs | {self.runs[identifier]},
        )

    def with_default_run(self, identifier: str | None) -> StudioProjectFile:
        """Stage the selected named run without reading or executing its script.

        Args:
            identifier: Existing run ID, or None to clear the selection.

        Returns:
            Dirty snapshot with the requested default selection.

        Raises:
            ProjectFileError: The run ID is unknown.
        """
        return self._changed(default_run=identifier)

    def with_name(self, name: str) -> StudioProjectFile:
        """Stage a project display-name edit without rewriting pack metadata.

        Args:
            name: Nonempty human-readable project name.

        Returns:
            Dirty project snapshot with the new name.

        Raises:
            ProjectFileError: The name is empty or is not a string.
        """
        return self._changed(name=name)

    def with_isaacsim_python(self, value: str | None) -> StudioProjectFile:
        """Stage an optional interpreter path without checking or expanding it.

        Args:
            value: Explicit path string, or None to clear it. Surrounding spaces
                are trimmed, and blank strings clear the project preference.

        Returns:
            Dirty immutable snapshot; call save to persist the setting. Named
            run documents and the original project snapshot remain unchanged.

        Raises:
            ProjectFileError: The value is not a string or contains control characters.
        """
        return self._changed(
            settings={**self.settings.model_dump(mode="python"), "isaacsim_python": value}
        )

    def save(self) -> StudioProjectFile:
        """Persist staged run changes and the manifest with atomic file replacement.

        Returns:
            Clean snapshot. The original immutable snapshot remains unchanged.

        Raises:
            ProjectFileError: A staged reference is invalid or a path is unsafe.
            OSError: Staging or replacing a document fails. Already replaced
                documents are restored from staged backups before propagating.
        """
        if not self.dirty:
            return self
        _ensure_directories(self.root)
        documents: dict[Path, bytes | None] = {}
        for identifier, run in self._pending_runs.items():
            self.load_run(identifier)
            documents[_inside(self.root, self.runs[identifier])] = _yaml_bytes(run)
        for relative in self._deleted_runs:
            documents[_inside(self.root, relative)] = None
        documents[self.path] = _yaml_bytes(self._manifest)
        _write_documents(documents)
        return replace(
            self, dirty=False, _pending_runs=MappingProxyType({}), _deleted_runs=frozenset()
        )

    def _changed(self, **updates: object) -> StudioProjectFile:
        data = self._manifest.model_dump(mode="python")
        data.update(updates)
        return replace(self, _manifest=_validate(_Manifest, data), dirty=True)


def _identifier(value: str) -> str:
    if not _IDENTIFIER.fullmatch(value):
        raise ProjectFileError(
            "IDs must start with a letter and contain at most 64 letters, digits, '_' or '-'"
        )
    return value


def _unique_id(value: str, existing: Mapping[str, object]) -> str:
    stem = re.sub(r"[^a-z0-9_-]+", "_", value.lower()).strip("_")[:56] or "pack"
    if not stem[0].isalpha():
        stem = f"pack_{stem}"
    result, number = stem, 2
    while result in existing:
        result, number = f"{stem}_{number}", number + 1
    return result


def _relative_path(value: str, *, allow_parent: bool = False) -> PurePosixPath:
    path = PurePosixPath(value)
    if (
        not value
        or value.startswith(("/", "~"))
        or "\\" in value
        or ":" in value
        or any(ord(char) < 32 or ord(char) == 127 for char in value)
        or path.is_absolute()
        or (not allow_parent and ".." in path.parts)
    ):
        raise ProjectFileError(f"unsafe relative project path: {value!r}")
    return path


def _project_relative(value: str, folder: str, suffix: str) -> None:
    path = _relative_path(value)
    if len(path.parts) < 2 or path.parts[0] != folder or path.suffix != suffix:
        raise ProjectFileError(f"path must identify a {suffix} file inside {folder}/")


def _as_project_relative(root: Path, value: str | Path) -> str:
    path = Path(value)
    if path.is_absolute():
        try:
            return path.relative_to(root).as_posix()
        except ValueError as error:
            raise ProjectFileError("script must be inside the project's scripts folder") from error
    return path.as_posix()


def _inside(root: Path, relative: str) -> Path:
    _relative_path(relative)
    path = root / relative
    current = path
    while current != root:
        if current.is_symlink():
            raise ProjectFileError(f"project document paths cannot use symlinks: {relative}")
        current = current.parent
    if not path.resolve().is_relative_to(root.resolve()):
        raise ProjectFileError(f"path escapes the project: {relative}")
    return path


def _home_path(home: str | Path | None) -> Path | None:
    return None if home is None else Path(home).expanduser().resolve()


def _ensure_directories(root: Path) -> None:
    root.mkdir(parents=True, exist_ok=True)
    for name in ("runs", "scripts", "results"):
        directory = root / name
        if directory.is_symlink():
            raise ProjectFileError(f"project folder cannot be a symlink: {name}")
        directory.mkdir(exist_ok=True)


def _validate(model: type[_Model], value: object) -> _Model:
    try:
        return model.model_validate(value)
    except ValidationError as error:
        raise ProjectFileError(str(error)) from error


def _read_yaml(path: Path) -> object:
    if path.is_symlink():
        raise ProjectFileError(f"project documents cannot be symlinks: {path}")
    if path.stat().st_size > 1_048_576:
        raise ProjectFileError("project YAML documents must be smaller than 1 MiB")
    yaml = YAML(typ="safe", pure=True)
    yaml.allow_duplicate_keys = False
    try:
        return cast(
            object,
            yaml.load(path.read_text(encoding="utf-8")),  # pyright: ignore[reportUnknownMemberType]
        )
    except YAMLError as error:
        raise ProjectFileError(f"invalid project YAML in {path.name}: {error}") from error


def _yaml_bytes(model: BaseModel) -> bytes:
    yaml = YAML(typ="safe", pure=True)
    yaml.default_flow_style = False
    stream = io.StringIO()
    yaml.dump(model.model_dump(mode="json"), stream)  # pyright: ignore[reportUnknownMemberType]
    return stream.getvalue().encode("utf-8")


def _write_documents(documents: Mapping[Path, bytes | None]) -> None:
    staged: dict[Path, Path] = {}
    backups: dict[Path, Path] = {}
    applied: list[Path] = []

    def stage(path: Path, data: bytes) -> Path:
        descriptor, name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=path.parent)
        try:
            with os.fdopen(descriptor, "wb") as stream:
                stream.write(data)
                stream.flush()
                os.fsync(stream.fileno())
        except OSError:
            Path(name).unlink(missing_ok=True)
            raise
        return Path(name)

    try:
        for path, data in documents.items():
            if path.is_symlink():
                raise ProjectFileError(f"project files cannot be symlinks: {path}")
            if path.exists():
                backups[path] = stage(path, path.read_bytes())
            if data is not None:
                staged[path] = stage(path, data)
        for path, data in documents.items():
            if data is None:
                path.unlink(missing_ok=True)
            else:
                os.replace(staged[path], path)
            applied.append(path)
    except OSError:
        for path in reversed(applied):
            if path in backups:
                os.replace(backups[path], path)
            else:
                path.unlink(missing_ok=True)
        raise
    finally:
        for temporary in (*staged.values(), *backups.values()):
            temporary.unlink(missing_ok=True)
