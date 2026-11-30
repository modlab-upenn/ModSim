"""Edit project-local simulation source without importing or executing it."""

from __future__ import annotations

import os
import tempfile
from pathlib import Path

from PySide6.QtWidgets import (
    QDialog,
    QDialogButtonBox,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QVBoxLayout,
    QWidget,
)

SCRIPT_TEMPLATE = '''"""Project simulation: customize the scene and per-step behavior below."""

from dataclasses import replace

from modsim_robotics.core.events import Event
from modsim_robotics.core.scene import SceneSpec
from modsim_robotics.robot_packs import RobotPack
from modsim_robotics.runtime import (
    ReconfigurationPhase,
    ReconfigurationStatus,
    RuntimeInspectorConfig,
    RuntimeSession,
)


def build_scene(pack: RobotPack, config: RuntimeInspectorConfig) -> SceneSpec:
    """Choose the project scene's module placements."""
    module_type = config.module_type or next(iter(pack.hardware_catalog.module_types))
    return SceneSpec.grid(module_type, 1, spacing_m=0.1)


class _Scenario:
    def __init__(self, session: RuntimeSession, config: RuntimeInspectorConfig) -> None:
        self.session = session
        self.config = config
        self.status = ReconfigurationStatus(
            phase=ReconfigurationPhase.HOLDING_INITIAL,
            time_s=session.world.time_s,
            plan_id="project_simulation",
            plan_name="Project simulation",
            action_index=None,
            action_count=0,
            detail="Advancing the project scene",
        )

    def step(self) -> tuple[Event, ...]:
        events = self.session.step(self.config.dt_s)
        finished = self.session.world.time_s >= self.config.duration_s
        self.status = replace(
            self.status,
            time_s=self.session.world.time_s,
            phase=(ReconfigurationPhase.COMPLETE if finished
                   else ReconfigurationPhase.HOLDING_INITIAL),
            detail="Finished" if finished else "Advancing the project scene",
        )
        return events


def build_scenario(session: RuntimeSession, config: RuntimeInspectorConfig) -> _Scenario:
    """Create the behavior that owns this scene's simulation steps."""
    return _Scenario(session, config)
'''


def project_script_path(root: Path, path: str | Path) -> Path:
    """Resolve a Python file inside a project's scripts directory.

    Args:
        root: Project directory containing the scripts directory.
        path: Absolute path or project-relative Python filename.

    Returns:
        A resolved Python-file path beneath the project's scripts directory.

    Raises:
        ValueError: The path escapes scripts, names a directory, or is not Python source.
    """
    root = root.resolve()
    scripts = root / "scripts"
    candidate = Path(path)
    candidate = candidate if candidate.is_absolute() else root / candidate
    resolved = candidate.resolve()
    if (
        not scripts.resolve().is_relative_to(root)
        or not resolved.is_relative_to(scripts.resolve())
        or resolved.suffix != ".py"
        or resolved.is_dir()
    ):
        raise ValueError("Choose a .py file inside this project's scripts directory.")
    return resolved


class ProjectScriptEditor(QDialog):
    """Save syntax-checked project source after an explicit editor action.

    Args:
        root: Project directory owning the script.
        path: Existing source to edit, or None for a new runnable starter.
        parent: Optional dialog owner.
    """

    def __init__(
        self, root: Path, path: str | Path | None = None, parent: QWidget | None = None
    ) -> None:
        super().__init__(parent)
        self.root = root.resolve()
        self.saved_path: Path | None = None
        self.setWindowTitle("Project simulation script")
        self.resize(840, 650)
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel("Save checks Python syntax. Code runs only when you start a run."))
        selected = project_script_path(self.root, path or "scripts/simulation.py")
        self.path_field = QLineEdit(selected.relative_to(self.root).as_posix())
        self.path_field.setAccessibleName("Project script path")
        layout.addWidget(self.path_field)
        self.source = QPlainTextEdit()
        self.source.setAccessibleName("Project script source")
        self.source.setPlainText(selected.read_text() if selected.is_file() else SCRIPT_TEMPLATE)
        layout.addWidget(self.source, 1)
        self.error_label = QLabel()
        self.error_label.setWordWrap(True)
        layout.addWidget(self.error_label)
        self.buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Save | QDialogButtonBox.StandardButton.Cancel
        )
        self.buttons.accepted.connect(self.save_script)
        self.buttons.rejected.connect(self.reject)
        layout.addWidget(self.buttons)

    def save_script(self) -> None:
        """Compile for syntax and atomically write the explicitly selected file."""
        staged: Path | None = None
        try:
            target = project_script_path(self.root, self.path_field.text().strip())
            source = self.source.toPlainText()
            compile(source, str(target), "exec")
            target.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(
                mode="w",
                encoding="utf-8",
                prefix=".script-",
                suffix=".py",
                dir=target.parent,
                delete=False,
            ) as stream:
                staged = Path(stream.name)
                stream.write(source)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(staged, target)
            staged = None
        except (OSError, ValueError, SyntaxError) as error:
            self.error_label.setText(str(error))
            return
        finally:
            if staged is not None:
                staged.unlink(missing_ok=True)
        self.saved_path = target
        self.accept()
