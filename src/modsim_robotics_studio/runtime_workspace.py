"""Configure and run a Robot Pack inside Studio's Runtime workspace."""

from __future__ import annotations

import logging
import os
import re
from collections.abc import Callable
from dataclasses import replace
from pathlib import Path
from typing import TYPE_CHECKING

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFormLayout,
    QFrame,
    QHBoxLayout,
    QInputDialog,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from modsim_robotics.backends.registry import available_backends
from modsim_robotics.robot_packs import RobotPackLoader, ValidationReport
from modsim_robotics.runtime import RuntimeInspectorConfig
from modsim_robotics.runtime.demos import RuntimeDemo
from modsim_robotics.runtime.freesn import FREESN_DEMOS, require_freesn_pack
from modsim_robotics.units import QuantityKind, UnitError
from modsim_robotics_studio.chrome import DetailsSection, property_group
from modsim_robotics_studio.project import StudioProject
from modsim_robotics_studio.project_script_editor import ProjectScriptEditor
from modsim_robotics_studio.quantity_widgets import OptionalQuantityEdit
from modsim_robotics_studio.runtime_launch import (
    add_default_topology_view,
    runtime_config_defaults,
    runtime_has_native_viewer,
    runtime_recipes,
    validate_runtime_launch,
)
from modsim_robotics_studio.runtime_quantity import QuantitySpinBox
from modsim_robotics_studio.studio_settings import load_studio_settings
from modsim_robotics_studio.unit_preferences import UnitManager, units_manager

if TYPE_CHECKING:
    from modsim_robotics_studio.project_file import StudioProjectFile
    from modsim_robotics_studio.runtime_window import RuntimeInspectorWindow

_LOGGER = logging.getLogger("modsim_robotics.studio.runtime_workspace")


def _choice(name: str) -> QComboBox:
    field = QComboBox()
    field.setAccessibleName(name)
    field.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
    field.setMinimumContentsLength(12)
    field.setMinimumWidth(0)
    field.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
    field.currentTextChanged.connect(field.setToolTip)
    return field


def _number(name: str, minimum: float, maximum: float, decimals: int = 3) -> QDoubleSpinBox:
    field = QDoubleSpinBox()
    field.setAccessibleName(name)
    field.setDecimals(decimals)
    field.setRange(minimum, maximum)
    field.setSingleStep(10 ** -min(decimals, 2))
    return field


def _optional_number(field: OptionalQuantityEdit, name: str) -> float | None:
    try:
        return field.value_si()
    except UnitError as error:
        raise ValueError(
            f"{name} must be a number with a compatible unit, or left empty for automatic settings"
        ) from error


class RuntimeWorkspace(QWidget):
    """Own launch settings and one embedded Inspector for the open Studio pack.

    Args:
        project_provider: Return the current in-memory authoring project.
        save_project: Save that project transactionally and report success.
        parent: Studio widget owning this workspace.
        units: Shared display preferences for Studio's selected ModSim home.

    Signals report explicit recipe edits and execution lifetime to the Studio
    shell. The runtime always loads the saved pack; edited authoring objects
    never cross the simulation thread or process boundary.
    """

    project_changed = Signal(object)
    project_file_changed = Signal(object)
    pack_requested = Signal(str)
    runtime_settings_changed = Signal()
    run_selected = Signal(object)
    execution_active_changed = Signal(bool)

    def __init__(
        self,
        project_provider: Callable[[], StudioProject | None],
        save_project: Callable[[], bool],
        parent: QWidget | None = None,
        *,
        units: UnitManager | None = None,
    ) -> None:
        super().__init__(parent)
        self._units = units or units_manager()
        self._studio_settings = load_studio_settings(self._units.home)
        self._isaacsim_python_error: str | None = None
        self._project_provider = project_provider
        self._save_project = save_project
        self._pack_root: Path | None = None
        self._refreshing = False
        self._active = False
        self._project_file: StudioProjectFile | None = None
        self._selected_run_id: str | None = None
        self._run_dirty = False
        self._restoring_run = False
        self.inspector: RuntimeInspectorWindow | None = None
        self.setObjectName("RuntimeWorkspace")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.pages = QStackedWidget()
        layout.addWidget(self.pages)

        self.setup_page = QWidget()
        self.setup_page.setObjectName("Panel")
        setup_layout = QVBoxLayout(self.setup_page)
        setup_body = QWidget()
        setup_body.setMinimumWidth(0)
        setup_body.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        body_layout = QVBoxLayout(setup_body)
        body_layout.setContentsMargins(0, 0, 0, 0)
        title = QLabel("Configure your simulation")
        title.setObjectName("SectionTitle")
        body_layout.addWidget(title)
        self.pack_label = QLabel("Open or create a Robot Pack in the Robot Pack workspace first.")
        self.pack_label.setWordWrap(True)
        body_layout.addWidget(self.pack_label)
        guidance = QLabel(
            "Choose a demonstration, backend, and generated model view. "
            "Runtime validation checks this launch separately from authoring validation."
        )
        guidance.setWordWrap(True)
        guidance.setObjectName("Muted")
        body_layout.addWidget(guidance)
        self.units_notice = QLabel()
        self.units_notice.setWordWrap(True)
        self.units_notice.setObjectName("Muted")
        self.units_notice.hide()
        body_layout.addWidget(self.units_notice)

        self.project_controls = QWidget()
        run_layout = QVBoxLayout(self.project_controls)
        run_layout.setContentsMargins(0, 0, 0, 0)
        run_controls = QHBoxLayout()
        run_controls.setContentsMargins(0, 0, 0, 0)
        run_controls.addWidget(QLabel("Saved run"))
        self.saved_run = _choice("Saved run configuration")
        self.saved_run.currentIndexChanged.connect(self._saved_run_changed)
        run_controls.addWidget(self.saved_run, 1)
        self.new_run_button = QPushButton("New")
        self.new_run_button.clicked.connect(self._new_run)
        self.save_run_button = QPushButton("Save")
        self.save_run_button.clicked.connect(self.save_current_run)
        self.delete_run_button = QPushButton("Delete")
        self.delete_run_button.clicked.connect(self._delete_run)
        run_actions = QHBoxLayout()
        run_actions.addStretch(1)
        for button in (self.new_run_button, self.save_run_button, self.delete_run_button):
            run_actions.addWidget(button)
        run_layout.addLayout(run_controls)
        run_layout.addLayout(run_actions)
        self.project_controls.hide()
        body_layout.addWidget(self.project_controls)

        self.settings = QWidget()
        settings_layout = QVBoxLayout(self.settings)
        settings_layout.setContentsMargins(0, 0, 0, 0)
        form = property_group("Simulation", settings_layout)
        self.backend = _choice("Backend")
        for backend in dict.fromkeys((*available_backends(), "isaacsim")):
            label = {"mujoco": "MuJoCo", "isaacsim": "Isaac Sim"}.get(backend, backend.title())
            self.backend.addItem(label, backend)
        self.backend.setCurrentIndex(self.backend.findData("mujoco"))
        form.addRow("Backend", self.backend)
        self.isaacsim_python_row = QWidget()
        interpreter_layout = QVBoxLayout(self.isaacsim_python_row)
        interpreter_layout.setContentsMargins(0, 0, 0, 0)
        interpreter_controls = QHBoxLayout()
        self.isaacsim_python = QLineEdit()
        self.isaacsim_python.setAccessibleName("Isaac Sim Python")
        self.isaacsim_python.setPlaceholderText("Use ModSim default (no project override)")
        self.isaacsim_python.setToolTip(
            "Select the Python executable from the separate Isaac Sim environment. "
            "Saved in this project's manifest and shared by its runs. "
            "A blank field inherits File > ModSim settings, then MODSIM_ISAACSIM_PYTHON. "
            "Relative project paths are resolved against the project directory."
        )
        self.isaacsim_python.textChanged.connect(self._isaacsim_python_changed)
        interpreter_controls.addWidget(self.isaacsim_python, 1)
        self.isaacsim_python_browse = QPushButton("Browse")
        self.isaacsim_python_browse.clicked.connect(self._select_isaacsim_python)
        interpreter_controls.addWidget(self.isaacsim_python_browse)
        self.isaacsim_python_reset = QPushButton("Use default")
        self.isaacsim_python_reset.clicked.connect(self.isaacsim_python.clear)
        interpreter_controls.addWidget(self.isaacsim_python_reset)
        interpreter_layout.addLayout(interpreter_controls)
        self.isaacsim_python_source = QLabel()
        self.isaacsim_python_source.setTextFormat(Qt.TextFormat.PlainText)
        self.isaacsim_python_source.setObjectName("Muted")
        self.isaacsim_python_source.setWordWrap(True)
        interpreter_layout.addWidget(self.isaacsim_python_source)
        self._refresh_isaacsim_python_source()
        form.addRow("Isaac Sim Python", self.isaacsim_python_row)
        self._simulation_form = form
        form.setRowVisible(self.isaacsim_python_row, False)
        self.demo = _choice("Demonstration")
        for demo in RuntimeDemo:
            self.demo.addItem(demo.value.replace("_", " ").capitalize(), demo.value)
        self.demo.setCurrentIndex(self.demo.findData(RuntimeDemo.DOCK_UNDOCK.value))
        form.addRow("Demonstration", self.demo)
        self.execution_mode = _choice("Execution mode")
        self.execution_mode.addItem("Built-in demonstration", "demo")
        self.execution_mode.addItem("Project script", "script")
        self.execution_mode.currentIndexChanged.connect(self._execution_mode_changed)
        form.addRow("Execution mode", self.execution_mode)
        form.setRowVisible(self.execution_mode, False)
        self.script_row = QWidget()
        script_layout = QHBoxLayout(self.script_row)
        script_layout.setContentsMargins(0, 0, 0, 0)
        self.script = _choice("Project simulation script")
        self.script.currentIndexChanged.connect(self._settings_changed)
        script_layout.addWidget(self.script, 1)
        self.new_script_button = QPushButton("New script")
        self.new_script_button.clicked.connect(lambda: self.edit_project_script())
        self.edit_script_button = QPushButton("Edit")
        self.edit_script_button.clicked.connect(self._edit_selected_script)
        script_layout.addWidget(self.new_script_button)
        script_layout.addWidget(self.edit_script_button)
        form.addRow("Script", self.script_row)
        form.setRowVisible(self.script_row, False)
        self.module_type = _choice("Module type")
        form.addRow("Module type", self.module_type)
        self.model_view = _choice("Model view")
        form.addRow("Model view", self.model_view)
        self.add_view_button = QPushButton("Add topology view")
        self.add_view_button.setToolTip(
            "Add a generic runtime topology recipe to the open Robot Pack. Save persists it."
        )
        self.add_view_button.clicked.connect(self.add_topology_view)
        form.addRow("Missing a model view?", self.add_view_button)
        self.viewer = QCheckBox("Open MuJoCo's native 3D companion")
        form.addRow("Native 3D viewer", self.viewer)
        self.duration = self._quantity("Duration", QuantityKind.TIME, 0.001, 1_000_000)
        self.duration.setSingleStep(1)
        form.addRow("Duration", self.duration)
        self.speed = _number("Playback speed", 0.001, 1000)
        self.speed.setSingleStep(0.25)
        form.addRow("Playback speed", self.speed)

        advanced = QWidget()
        advanced_form = QFormLayout(advanced)
        advanced_form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        advanced_form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        self.timestep = self._quantity("Timestep", QuantityKind.TIME, 0.000001, 1)
        advanced_form.addRow("Timestep", self.timestep)
        self.publish_hz = self._quantity("UI update rate", QuantityKind.FREQUENCY, 0.1, 1000)
        advanced_form.addRow("UI update rate", self.publish_hz)
        self.gravity = QCheckBox("Enable gravity")
        advanced_form.addRow("Gravity", self.gravity)
        self.ground = QCheckBox("Add ground plane")
        advanced_form.addRow("Ground", self.ground)
        self.initial_height = self._quantity("Initial height", QuantityKind.LENGTH, -1000, 1000)
        advanced_form.addRow("Initial height", self.initial_height)
        self.fixed_connector = _choice("Fixed connector")
        self.moving_connector = _choice("Moving connector")
        advanced_form.addRow("Fixed connector", self.fixed_connector)
        advanced_form.addRow("Moving connector", self.moving_connector)
        self.gap = self._optional_quantity("Connector gap", QuantityKind.LENGTH)
        self.gap.setPlaceholderText(f"Automatic ({self.gap.unit})")
        advanced_form.addRow("Connector gap", self.gap)
        self.orientation = self._quantity("Orientation", QuantityKind.ANGLE, -1000, 1000)
        advanced_form.addRow("Orientation", self.orientation)
        self.approach = self._quantity(
            "Approach speed", QuantityKind.LINEAR_VELOCITY, 0.000001, 1000
        )
        advanced_form.addRow("Approach speed", self.approach)
        self.undock_at = self._optional_quantity("Undock at", QuantityKind.TIME)
        self.undock_at.setPlaceholderText(f"Automatic ({self.undock_at.unit})")
        advanced_form.addRow("Undock at", self.undock_at)
        self.retract = self._optional_quantity("Retraction speed", QuantityKind.LINEAR_VELOCITY)
        self.retract.setPlaceholderText(f"Automatic ({self.retract.unit})")
        advanced_form.addRow("Retraction speed", self.retract)
        self.advanced = DetailsSection("Advanced runtime settings", advanced)
        settings_layout.addWidget(self.advanced)
        defaults = QPushButton("Reset demonstration settings")
        defaults.clicked.connect(self._apply_defaults)
        settings_layout.addWidget(defaults)
        settings_layout.addStretch(1)
        body_layout.addWidget(self.settings)

        self.readiness_label = QLabel("Runtime has not been validated")
        self.readiness_label.setWordWrap(True)
        self.readiness_label.setObjectName("ValidationSummary")
        body_layout.addWidget(self.readiness_label)
        self.readiness = QPlainTextEdit()
        self.readiness.setReadOnly(True)
        self.readiness.setMaximumHeight(150)
        self.readiness.setPlaceholderText(
            "Validation checks simulation metadata, the selected backend, "
            "demonstration, and model-view builder. Backend initialization happens on Start."
        )
        body_layout.addWidget(self.readiness)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setWidget(setup_body)
        setup_layout.addWidget(scroll, 1)
        actions = QHBoxLayout()
        self.validate_button = QPushButton("Validate runtime")
        self.start_button = QPushButton("Start simulation")
        self.start_button.setProperty("primary", True)
        self.validate_button.clicked.connect(self.validate_runtime)
        self.start_button.clicked.connect(self.start_simulation)
        actions.addStretch(1)
        actions.addWidget(self.validate_button)
        actions.addWidget(self.start_button)
        setup_layout.addLayout(actions)
        self.pages.addWidget(self.setup_page)

        self.live_page = QWidget()
        live_layout = QVBoxLayout(self.live_page)
        live_layout.setContentsMargins(0, 0, 0, 0)
        live_header = QHBoxLayout()
        self.run_label = QLabel()
        self.run_label.setWordWrap(True)
        live_header.addWidget(self.run_label, 1)
        self.back_button = QPushButton("Back to setup")
        self.back_button.clicked.connect(self._back_to_setup)
        live_header.addWidget(self.back_button)
        live_layout.addLayout(live_header)
        self.inspector_layout = QVBoxLayout()
        self.inspector_layout.setContentsMargins(0, 0, 0, 0)
        live_layout.addLayout(self.inspector_layout, 1)
        self.pages.addWidget(self.live_page)
        self.pages.currentChanged.connect(self._size_current_page)
        self._size_current_page()

        self.backend.currentIndexChanged.connect(self._backend_changed)
        self.demo.currentIndexChanged.connect(self._apply_defaults)
        self.module_type.currentIndexChanged.connect(self._refresh_connectors)
        for combo in (
            self.backend,
            self.demo,
            self.module_type,
            self.model_view,
            self.fixed_connector,
            self.moving_connector,
        ):
            combo.currentIndexChanged.connect(self._settings_changed)
        for spin in (
            self.duration,
            self.speed,
            self.timestep,
            self.publish_hz,
            self.initial_height,
            self.orientation,
            self.approach,
        ):
            spin.valueChanged.connect(self._settings_changed)
            if isinstance(spin, QuantitySpinBox):
                spin.lineEdit().textEdited.connect(self._settings_changed)
        for check in (self.viewer, self.gravity, self.ground):
            check.toggled.connect(self._settings_changed)
        for field in (self.gap, self.undock_at, self.retract):
            field.textChanged.connect(self._settings_changed)
        self._units.changed.connect(self._refresh_units)
        self.refresh_project()

    def _quantity(
        self, name: str, kind: QuantityKind, minimum: float, maximum: float
    ) -> QuantitySpinBox:
        field = QuantitySpinBox(kind=kind, unit=self._units.preferences.unit_for(kind))
        field.setAccessibleName(name)
        field.setRange(minimum, maximum)
        field.setSingleStep(0.01)
        return field

    def _optional_quantity(self, name: str, kind: QuantityKind) -> OptionalQuantityEdit:
        field = OptionalQuantityEdit(None, kind=kind, unit=self._units.preferences.unit_for(kind))
        field.setAccessibleName(name)
        return field

    def _refresh_units(self) -> None:
        preserved = False
        for field in (
            self.duration,
            self.timestep,
            self.publish_hz,
            self.initial_height,
            self.orientation,
            self.approach,
            self.gap,
            self.undock_at,
            self.retract,
        ):
            try:
                if not field.set_unit(self._units.preferences.unit_for(field.kind)):
                    preserved = True
            except UnitError:
                preserved = True
                field.setToolTip(f"This input retains its previous unit: {field.unit}.")
            if isinstance(field, OptionalQuantityEdit):
                field.setPlaceholderText(f"Automatic ({field.unit})")
        self.units_notice.setText(
            "Unfinished inputs retain their previous units. "
            "Correct them before changing their display units again."
        )
        self.units_notice.setVisible(preserved)

    @property
    def is_running(self) -> bool:
        """Return whether a simulation still owns execution resources."""
        return self._active

    @property
    def has_unsaved_runtime_changes(self) -> bool:
        """Report edits that have not been captured in a named run.

        Returns:
            Whether saving the project must first capture the active form.
        """
        return self._run_dirty or self._isaacsim_python_error is not None

    @property
    def selected_run_id(self) -> str | None:
        """Return the selected saved run ID, or None for an unnamed configuration."""
        return self._selected_run_id

    def configure_project(self, project_file: StudioProjectFile | None) -> None:
        """Attach a saved project while preserving drafts when its snapshot changes.

        Args:
            project_file: Project manifest snapshot, or None to detach the project.
        """
        same_project = (
            self._project_file is not None
            and project_file is not None
            and self._project_file.path == project_file.path
        )
        self._project_file = project_file
        self.project_controls.setVisible(project_file is not None)
        self._simulation_form.setRowVisible(self.execution_mode, project_file is not None)
        if not same_project:
            self._selected_run_id = None
            self._run_dirty = False
        elif project_file is not None and self._selected_run_id not in project_file.runs:
            self._selected_run_id = None
        refreshing = self._refreshing
        self._refreshing = True
        try:
            self.isaacsim_python.setText(
                project_file.settings.isaacsim_python or "" if project_file is not None else ""
            )
            self._isaacsim_python_error = None
            self._refresh_isaacsim_python_source()
            self._refresh_saved_runs()
            self._refresh_scripts()
            if project_file is None:
                self.execution_mode.setCurrentIndex(0)
            self._execution_mode_changed()
        finally:
            self._refreshing = refreshing
        if project_file is not None and not same_project:
            selected = project_file.default_run or next(iter(project_file.runs), None)
            if selected is not None:
                self.select_saved_run(selected)

    def _refresh_saved_runs(self) -> None:
        blocked = self.saved_run.blockSignals(True)
        self.saved_run.clear()
        self.saved_run.addItem("Unsaved configuration", None)
        if self._project_file is not None:
            for identifier in self._project_file.runs:
                name = self._project_file.load_run(identifier).name
                self.saved_run.addItem(name, identifier)
        self.saved_run.setCurrentIndex(max(0, self.saved_run.findData(self._selected_run_id)))
        self.saved_run.blockSignals(blocked)
        available = self._project_file is not None and not self._active
        self.project_controls.setEnabled(available)
        self.new_run_button.setEnabled(available and self._project_provider() is not None)
        self.save_run_button.setEnabled(available and self._project_provider() is not None)
        self.delete_run_button.setEnabled(available and self._selected_run_id is not None)

    def _refresh_scripts(self, selected: str | None = None) -> None:
        selected = self.script.currentData() if selected is None else selected
        blocked = self.script.blockSignals(True)
        self.script.clear()
        self.script.addItem("Select a project script", None)
        if self._project_file is not None:
            for path in self._project_file.script_paths:
                relative = path.relative_to(self._project_file.root).as_posix()
                self.script.addItem(relative, relative)
            if selected is not None and self.script.findData(selected) < 0:
                self.script.addItem(f"{selected} (unavailable)", selected)
        self.script.setCurrentIndex(max(0, self.script.findData(selected)))
        self.script.blockSignals(blocked)

    def _execution_mode_changed(self, *_args: object) -> None:
        scripting = self._project_file is not None and self.execution_mode.currentData() == "script"
        self.demo.setEnabled(not scripting)
        self._update_module_control()
        self._simulation_form.setRowVisible(self.script_row, scripting)
        self.edit_script_button.setEnabled(scripting and self.script.currentData() is not None)
        self._settings_changed()

    def _settings_changed(self, *_args: object) -> None:
        if self._refreshing or self._restoring_run:
            return
        self._invalidate_readiness()
        self.edit_script_button.setEnabled(self.script.currentData() is not None)
        if self._project_file is not None:
            self._run_dirty = True
            self.runtime_settings_changed.emit()

    def _saved_run_changed(self, *_args: object) -> None:
        identifier = self.saved_run.currentData()
        if identifier is not None and identifier != self._selected_run_id:
            self.select_saved_run(identifier)
        elif identifier is None and self._selected_run_id is not None:
            if self._confirm_run_change():
                self._selected_run_id = None
                self._run_dirty = False
                self.run_selected.emit(None)
            self._refresh_saved_runs()

    def _confirm_run_change(self) -> bool:
        if not self._run_dirty:
            return True
        choice = QMessageBox.question(
            self,
            "Unsaved run configuration",
            "Keep the current run settings in the project before switching?",
            QMessageBox.StandardButton.Save
            | QMessageBox.StandardButton.Discard
            | QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Cancel,
        )
        if choice == QMessageBox.StandardButton.Cancel:
            return False
        if choice == QMessageBox.StandardButton.Save:
            try:
                return self.capture_active_run() is not None
            except (OSError, ValueError) as error:
                self._project_error(error)
                return False
        return True

    def select_saved_run(self, identifier: str) -> bool:
        """Restore a named run after requesting its pack from the Studio shell.

        Args:
            identifier: Existing project run ID.

        Returns:
            Whether the run was restored. Cancellation keeps the previous form.
        """
        project_file = self._project_file
        if project_file is None or self._active:
            return False
        if identifier == self._selected_run_id:
            return True
        if not self._confirm_run_change():
            self._refresh_saved_runs()
            return False
        # A Save choice above may have replaced the immutable project snapshot.
        project_file = self._project_file
        assert project_file is not None
        try:
            run = project_file.load_run(identifier)
            pack_path = project_file.resolve_pack(run.robot_pack)
            self._restoring_run = True
            try:
                project = self._project_provider()
                if project is None or project.loaded.root.resolve() != pack_path.resolve():
                    self.pack_requested.emit(run.robot_pack)
                project = self._project_provider()
                if project is None or project.loaded.root.resolve() != pack_path.resolve():
                    self._refresh_saved_runs()
                    return False
                self.refresh_project()
                self._apply_saved_config(run.to_runtime_config(pack_path), run.script)
            finally:
                self._restoring_run = False
        except (OSError, ValueError, KeyError) as error:
            self._project_error(error)
            self._refresh_saved_runs()
            return False
        self._selected_run_id = identifier
        self._run_dirty = False
        self._project_file = (
            project_file
            if project_file.default_run == identifier
            else project_file.with_default_run(identifier)
        )
        self._refresh_saved_runs()
        self.project_file_changed.emit(self._project_file)
        self.run_selected.emit(identifier)
        self._invalidate_readiness()
        return True

    @staticmethod
    def _set_choice(field: QComboBox, value: str | None) -> None:
        index = field.findData(value)
        if index < 0:
            field.addItem(
                "Automatic / pack default" if value is None else f"{value} (unavailable)", value
            )
            index = field.count() - 1
        field.setCurrentIndex(index)

    def _apply_saved_config(self, config: RuntimeInspectorConfig, script: str | None) -> None:
        self._refreshing = True
        try:
            self._set_choice(self.backend, config.backend)
            self._set_choice(self.demo, config.demo.value)
            self._set_choice(self.module_type, config.module_type)
            self._refresh_connectors()
            self._set_choice(self.model_view, config.view_id)
            self._set_choice(self.fixed_connector, config.fixed_connector)
            self._set_choice(self.moving_connector, config.moving_connector)
            for field, value in (
                (self.duration, config.duration_s),
                (self.speed, config.real_time_factor),
                (self.timestep, config.dt_s),
                (self.publish_hz, config.publish_hz),
                (self.initial_height, config.height_m),
                (self.orientation, config.orientation_rad),
                (self.approach, config.approach_m_s),
            ):
                field.setValue(value)
            self.gravity.setChecked(config.gravity)
            self.ground.setChecked(config.ground)
            self.viewer.setChecked(config.viewer_enabled)
            for field, value in (
                (self.gap, config.connector_gap_m),
                (self.undock_at, config.undock_at_s),
                (self.retract, config.retract_m_s),
            ):
                field.set_value_si(value)
            self._refresh_scripts(script)
            if script is None:
                self.script.setCurrentIndex(0)
            self.execution_mode.setCurrentIndex(1 if script is not None else 0)
            self._update_backend_controls()
        finally:
            self._refreshing = False
        self._execution_mode_changed()

    def _current_pack_reference(self) -> str:
        project = self._project_provider()
        project_file = self._project_file
        if project is None or project_file is None:
            raise ValueError("Open a project Robot Pack before saving a run.")
        if self._selected_run_id is not None and self._selected_run_id in project_file.runs:
            selected = project_file.load_run(self._selected_run_id).robot_pack
            if project_file.resolve_pack(selected).resolve() == project.loaded.root.resolve():
                return selected
        for identifier in project_file.robot_packs:
            if project_file.resolve_pack(identifier).resolve() == project.loaded.root.resolve():
                return identifier
        raise ValueError("Add the current Robot Pack to this project before saving a run.")

    def _ask_run_name(self) -> tuple[str, str] | None:
        name, accepted = QInputDialog.getText(self, "New run configuration", "Run name")
        if not accepted or not name.strip():
            return None
        identifier = re.sub(r"[^a-z0-9_]+", "_", name.strip().lower()).strip("_")
        if not identifier or not identifier[0].isalpha():
            raise ValueError("A run name must start with a letter.")
        assert self._project_file is not None
        if identifier in self._project_file.runs:
            raise ValueError(f"A run named '{identifier}' already exists.")
        return identifier, name.strip()

    def capture_active_run(self) -> StudioProjectFile | None:
        """Stage pending form edits in the project without writing files.

        Returns:
            The current immutable project snapshot, or None when no project is
            attached or naming a new run was cancelled.

        Raises:
            ValueError: The form or selected pack/script cannot be saved.
            OSError: A referenced project document cannot be read.
        """
        if self._isaacsim_python_error is not None:
            raise ValueError(self._isaacsim_python_error)
        if self._project_file is None or not self._run_dirty:
            return self._project_file
        identifier = self._selected_run_id
        name = None
        if identifier is None:
            selected = self._ask_run_name()
            if selected is None:
                return None
            identifier, name = selected
        updated = self._project_file.save_run(
            identifier,
            self.launch_config(),
            robot_pack=self._current_pack_reference(),
            script=self.script.currentData()
            if self.execution_mode.currentData() == "script"
            else None,
            name=name,
        )
        self._project_file = updated
        self._selected_run_id = identifier
        self._run_dirty = False
        self._refresh_saved_runs()
        self.project_file_changed.emit(updated)
        self.run_selected.emit(identifier)
        return updated

    def _new_run(self) -> None:
        if self._project_file is None or self._active or not self._confirm_run_change():
            return
        try:
            selected = self._ask_run_name()
            if selected is None:
                return
            identifier, name = selected
            updated = self._project_file.save_run(
                identifier,
                self.launch_config(),
                robot_pack=self._current_pack_reference(),
                name=name,
            )
            self._selected_run_id = identifier
            self._run_dirty = False
            self._project_file = updated
            self._refresh_saved_runs()
            self.project_file_changed.emit(updated)
            self.run_selected.emit(identifier)
        except (OSError, ValueError) as error:
            self._project_error(error)

    def save_current_run(self) -> None:
        """Explicitly save the selected run and its project manifest atomically."""
        if self._project_file is None or self._active:
            return
        try:
            if self._selected_run_id is None:
                self._run_dirty = True
            updated = self.capture_active_run()
            if updated is not None:
                self._project_file = updated.save()
                self.project_file_changed.emit(self._project_file)
                self.readiness_label.setText("Run configuration saved")
        except (OSError, ValueError) as error:
            self._project_error(error)

    def _delete_run(self) -> None:
        if self._project_file is None or self._selected_run_id is None or self._active:
            return
        if (
            QMessageBox.question(
                self,
                "Delete run configuration",
                f"Delete '{self._selected_run_id}'?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
            != QMessageBox.StandardButton.Yes
        ):
            return
        try:
            self._project_file = self._project_file.delete_run(self._selected_run_id).save()
            self._selected_run_id = None
            self._run_dirty = False
            self._refresh_saved_runs()
            self.project_file_changed.emit(self._project_file)
            self.run_selected.emit(None)
        except (OSError, ValueError) as error:
            self._project_error(error)

    def _edit_selected_script(self) -> None:
        selected = self.script.currentData()
        if selected is not None:
            self.edit_project_script(Path(selected))

    def edit_project_script(self, path: Path | None = None) -> None:
        """Open a syntax-checking editor; saving never executes project code.

        Args:
            path: Existing absolute/project-relative source, or None for a new script.
        """
        if self._project_file is None or self._active:
            return
        try:
            editor = ProjectScriptEditor(self._project_file.root, path, self)
            if editor.exec() == QDialog.DialogCode.Accepted and editor.saved_path is not None:
                relative = editor.saved_path.relative_to(self._project_file.root).as_posix()
                self._refresh_scripts(relative)
                if self._project_provider() is not None:
                    self.execution_mode.setCurrentIndex(1)
                    self._settings_changed()
                else:
                    self._invalidate_readiness()
                self.project_file_changed.emit(self._project_file)
        except (OSError, ValueError) as error:
            self._project_error(error)

    def _project_error(self, error: Exception) -> None:
        self.readiness_label.setText("Project configuration needs attention")
        self._set_readiness_state("error")
        self.readiness.setPlainText(str(error))

    def _size_current_page(self, *_args: object) -> None:
        for index in range(self.pages.count()):
            page = self.pages.widget(index)
            if page is not None:
                policy = (
                    QSizePolicy.Policy.Expanding
                    if page is self.pages.currentWidget()
                    else QSizePolicy.Policy.Ignored
                )
                page.setSizePolicy(policy, policy)
        self.pages.updateGeometry()

    def refresh_project(self) -> None:
        """Refresh recipe and module selectors after an authoring edit or save."""
        project = self._project_provider()
        self.settings.setEnabled(project is not None and not self._active)
        self.validate_button.setEnabled(project is not None and not self._active)
        self.start_button.setEnabled(project is not None and not self._active)
        if project is None:
            self._pack_root = None
            self.pack_label.setText(
                "Open or create a Robot Pack in the Robot Pack workspace first."
            )
            return
        self.pack_label.setText(f"{project.pack.manifest.name}  ·  {project.loaded.root}")
        new_pack = project.loaded.root != self._pack_root
        if new_pack:
            if self._project_file is not None and not self._restoring_run:
                self._selected_run_id = None
                self._run_dirty = False
                self._refresh_saved_runs()
                self.run_selected.emit(None)
            self._pack_root = project.loaded.root
            self._discard_inspector()
            self.pages.setCurrentWidget(self.setup_page)
        module_id = self.module_type.currentData()
        view_id = self.model_view.currentData()
        self._refreshing = True
        try:
            self.module_type.clear()
            for module_id_value in project.pack.hardware_catalog.module_types:
                self.module_type.addItem(module_id_value, module_id_value)
            if not new_pack and self._project_file is not None:
                self._set_choice(self.module_type, module_id)
            elif not new_pack and self.module_type.findData(module_id) >= 0:
                self.module_type.setCurrentIndex(self.module_type.findData(module_id))
            self.model_view.clear()
            recipes = runtime_recipes(project.pack)
            if not recipes:
                self.model_view.addItem("No runtime model view — add one below", None)
            for recipe in recipes:
                self.model_view.addItem(f"{recipe.name or recipe.id} ({recipe.builder})", recipe.id)
            preferred = next((recipe.id for recipe in recipes if recipe.default), None)
            if not new_pack and self._project_file is not None:
                self._set_choice(self.model_view, view_id)
            else:
                selected = (
                    view_id
                    if not new_pack and self.model_view.findData(view_id) >= 0
                    else preferred
                )
                if self.model_view.findData(selected) >= 0:
                    self.model_view.setCurrentIndex(self.model_view.findData(selected))
        finally:
            self._refreshing = False
        self._refresh_connectors()
        if new_pack and not self._restoring_run:
            try:
                require_freesn_pack(project.pack)
            except ValueError:
                pass
            else:
                blocked = self.demo.blockSignals(True)
                self.demo.setCurrentIndex(self.demo.findData(RuntimeDemo.FREESN_NODE.value))
                self.demo.blockSignals(blocked)
            self._apply_defaults()
        self._update_module_control()
        self._invalidate_readiness()

    def _update_module_control(self) -> None:
        heterogeneous = (
            self.execution_mode.currentData() != "script"
            and self.demo.currentData() in {demo.value for demo in FREESN_DEMOS}
        )
        self.module_type.setEnabled(not heterogeneous)
        self.module_type.setToolTip(
            "This FreeSN scene defines both node and strut module types automatically."
            if heterogeneous
            else "Choose a module type or keep Automatic when the scene defines it."
        )

    def _refresh_connectors(self) -> None:
        project = self._project_provider()
        module_id = self.module_type.currentData()
        if (
            project is not None
            and self._project_file is not None
            and module_id is None
            and len(project.pack.hardware_catalog.module_types) == 1
        ):
            module_id = next(iter(project.pack.hardware_catalog.module_types))
        module = (
            None
            if project is None or module_id is None
            else project.pack.hardware_catalog.module_types.get(module_id)
        )
        for combo in (self.fixed_connector, self.moving_connector):
            selected = combo.currentData()
            blocked = combo.blockSignals(True)
            combo.clear()
            combo.addItem("Automatic / demonstration default", None)
            if module is not None:
                for connector in module.connectors:
                    combo.addItem(connector.id, connector.id)
            if self._project_file is not None:
                self._set_choice(combo, selected)
            elif combo.findData(selected) >= 0:
                combo.setCurrentIndex(combo.findData(selected))
            combo.blockSignals(blocked)

    def _apply_defaults(self, *_args: object) -> None:
        if self._refreshing or self._restoring_run:
            return
        project = self._project_provider()
        if project is None:
            return
        config = runtime_config_defaults(
            project.loaded.root, RuntimeDemo(self.demo.currentData()), self.backend.currentData()
        )
        if config.demo in FREESN_DEMOS:
            blocked = self.module_type.blockSignals(True)
            self._set_choice(self.module_type, None)
            self.module_type.blockSignals(blocked)
        self._update_module_control()
        self.duration.setValue(config.duration_s)
        self.speed.setValue(config.real_time_factor)
        self.timestep.setValue(config.dt_s)
        self.publish_hz.setValue(config.publish_hz)
        self.gravity.setChecked(config.gravity)
        self.ground.setChecked(config.ground)
        self.initial_height.setValue(config.height_m)
        self.viewer.setChecked(config.viewer_enabled)
        self._update_backend_controls()
        self.orientation.setValue(config.orientation_rad)
        self.approach.setValue(config.approach_m_s)
        for field, value in (
            (self.gap, config.connector_gap_m),
            (self.undock_at, config.undock_at_s),
            (self.retract, config.retract_m_s),
        ):
            field.set_value_si(value)
        self.fixed_connector.setCurrentIndex(0)
        self.moving_connector.setCurrentIndex(0)
        if config.view_id is not None:
            index = self.model_view.findData(config.view_id)
            if index >= 0:
                self.model_view.setCurrentIndex(index)
        self._invalidate_readiness()

    def _backend_changed(self, *_args: object) -> None:
        if self._refreshing or self._restoring_run:
            self._update_backend_controls()
            return
        # Comparing engines should preserve the user's scenario and tuning.
        # Only changing the demonstration or explicitly resetting replaces them.
        native_viewer = runtime_has_native_viewer(self.backend.currentData())
        self.viewer.setEnabled(native_viewer)
        self.viewer.setChecked(native_viewer)
        self._update_backend_controls()
        self._invalidate_readiness()

    def _update_backend_controls(self) -> None:
        isaacsim = self.backend.currentData() == "isaacsim"
        self._simulation_form.setRowVisible(self.isaacsim_python_row, isaacsim)
        self.viewer.setEnabled(runtime_has_native_viewer(self.backend.currentData()))
        self.viewer.setText(
            "Open Isaac Sim's native 3D companion"
            if isaacsim
            else f"Open {self.backend.currentText()}'s native 3D companion"
        )

    def _select_isaacsim_python(self) -> None:
        # Reuse the themed dialog and hidden-folder toggle from the Builder.
        from modsim_robotics_studio.main_window import (
            _select_path,  # pyright: ignore[reportPrivateUsage]
        )

        selected = _select_path(
            self, "Select Isaac Sim Python", self._selected_isaacsim_python() or ""
        )
        if selected:
            self.isaacsim_python.setText(selected)

    def _isaacsim_python_override(self) -> str | None:
        if self.backend.currentData() != "isaacsim":
            return None
        if self._isaacsim_python_error is not None:
            raise ValueError(self._isaacsim_python_error)
        return self._selected_isaacsim_python()

    def _selected_isaacsim_python(self) -> str | None:
        selected = self.isaacsim_python.text().strip()
        base = self._project_file.root if self._project_file is not None else self._units.home
        if not selected:
            selected = self._studio_settings.isaacsim_python or ""
            base = self._units.home
        if not selected:
            # Leave environment selection to the backend resolver, as in CLI launches.
            return None
        try:
            path = Path(selected).expanduser()
        except RuntimeError as error:
            raise ValueError(f"Cannot expand Isaac Sim Python path: {selected}") from error
        return str(path if path.is_absolute() else (base / path).absolute())

    def _refresh_isaacsim_python_source(self) -> None:
        override = self.isaacsim_python.text().strip()
        self.isaacsim_python_reset.setEnabled(bool(override))
        if self._isaacsim_python_error is not None:
            text = self._isaacsim_python_error
        elif override or self._studio_settings.isaacsim_python:
            source = "Project override" if override else "Using ModSim default"
            try:
                text = f"{source}: {self._selected_isaacsim_python()}"
            except ValueError as error:
                text = f"{source}: {error}"
        elif environment := os.environ.get("MODSIM_ISAACSIM_PYTHON", "").strip():
            text = f"Using MODSIM_ISAACSIM_PYTHON: {environment}"
        else:
            text = "No interpreter configured. Set a project override or File > ModSim settings."
        self.isaacsim_python_source.setText(text)

    def _isaacsim_python_changed(self) -> None:
        if self._refreshing:
            return
        self._isaacsim_python_error = None
        if self._project_file is not None:
            try:
                updated = self._project_file.with_isaacsim_python(self.isaacsim_python.text())
            except ValueError as error:
                self._isaacsim_python_error = str(error)
            else:
                self._project_file = updated
                self.project_file_changed.emit(updated)
        self._refresh_isaacsim_python_source()
        self._invalidate_readiness()
        self.runtime_settings_changed.emit()

    def refresh_studio_settings(self) -> None:
        """Reload this ModSim home's saved defaults without changing project overrides.

        Refreshes the effective interpreter notice and invalidates launch readiness.
        An already running simulation retains its originally selected interpreter.
        """
        self._studio_settings = load_studio_settings(self._units.home)
        self._refresh_isaacsim_python_source()
        self._invalidate_readiness()

    def launch_config(self) -> RuntimeInspectorConfig:
        """Return the form's literal launch request, with SI units throughout.

        Raises:
            ValueError: No pack is open or an optional numeric input is invalid.
        """
        project = self._project_provider()
        if project is None:
            raise ValueError("Open or create a Robot Pack first")
        script_path = None
        if self.execution_mode.currentData() == "script" and self._project_file is not None:
            selected = self.script.currentData()
            if selected is None:
                raise ValueError("Create or select a project simulation script first.")
            script_path = self._project_file.resolve_script(selected)
        return replace(
            runtime_config_defaults(project.loaded.root),
            demo=RuntimeDemo(self.demo.currentData()),
            backend=self.backend.currentData(),
            module_type=self.module_type.currentData(),
            view_id=self.model_view.currentData(),
            duration_s=self.duration.value_si(),
            real_time_factor=self.speed.value(),
            dt_s=self.timestep.value_si(),
            publish_hz=self.publish_hz.value_si(),
            viewer_enabled=self.viewer.isChecked(),
            gravity=self.gravity.isChecked(),
            ground=self.ground.isChecked(),
            height_m=self.initial_height.value_si(),
            fixed_connector=self.fixed_connector.currentData(),
            moving_connector=self.moving_connector.currentData(),
            connector_gap_m=_optional_number(self.gap, "Connector gap"),
            orientation_rad=self.orientation.value_si(),
            approach_m_s=self.approach.value_si(),
            undock_at_s=_optional_number(self.undock_at, "Undock time"),
            retract_m_s=_optional_number(self.retract, "Retraction speed"),
            script_path=script_path,
        )

    def add_topology_view(self) -> None:
        """Explicitly add a runtime topology recipe as an unsaved authoring edit."""
        project = self._project_provider()
        if project is None or self._active:
            return
        updated = add_default_topology_view(project)
        self.project_changed.emit(updated)
        self.refresh_project()
        self.model_view.setCurrentIndex(
            self.model_view.findData(updated.pack.manifest.model_views[-1].id)
        )
        self.readiness_label.setText("Topology recipe added — save it with the Robot Pack")

    def _invalidate_readiness(self, *_args: object) -> None:
        if self._refreshing:
            return
        self.readiness_label.setText("Runtime settings changed — validate before starting")
        self._set_readiness_state("")
        self.readiness.clear()

    def _set_readiness_state(self, state: str) -> None:
        self.readiness_label.setProperty("state", state)
        self.readiness_label.style().unpolish(self.readiness_label)
        self.readiness_label.style().polish(self.readiness_label)

    def _show_report(self, report: ValidationReport) -> None:
        self.readiness_label.setText(
            "Runtime preflight passed" if report.valid else "Runtime needs attention"
        )
        self._set_readiness_state(
            "error" if report.errors else "warning" if report.warnings else "success"
        )
        lines = [f"{len(report.errors)} errors · {len(report.warnings)} warnings"]
        for issue in report.issues:
            line = (
                f"{issue.severity.value.upper()} · {issue.code} · {issue.location}\n{issue.message}"
            )
            if issue.suggested_fix:
                line += f"\n{issue.suggested_fix}"
            lines.append(line)
        if report.valid:
            lines.append(
                "Ready to initialize the selected backend. Physics is not run by validation."
            )
        project = self._project_provider()
        if project is not None and project.dirty:
            lines.append("Unsaved Robot Pack edits must be saved before starting.")
        self.readiness.setPlainText("\n\n".join(lines))

    def validate_runtime(self) -> ValidationReport | None:
        """Check current in-memory data and launch settings without starting physics."""
        project = self._project_provider()
        if project is None or self._active:
            return None
        try:
            report = validate_runtime_launch(
                project.loaded,
                self.launch_config(),
                isaacsim_python=self._isaacsim_python_override(),
            )
        except Exception as error:
            _LOGGER.exception("Runtime preflight could not complete")
            self.readiness_label.setText("Runtime needs attention")
            self._set_readiness_state("error")
            self.readiness.setPlainText(str(error))
            return None
        self._show_report(report)
        _LOGGER.info(
            "Runtime preflight: errors=%d warnings=%d", len(report.errors), len(report.warnings)
        )
        return report

    def _confirm_save(self) -> bool:
        dialog = QMessageBox(self)
        dialog.setWindowTitle("Save and start")
        dialog.setText("Save Robot Pack edits before starting the simulation?")
        dialog.setInformativeText(
            "The runtime loads the saved pack, including its model-view recipe."
        )
        save = dialog.addButton("Save and start", QMessageBox.ButtonRole.AcceptRole)
        dialog.addButton(QMessageBox.StandardButton.Cancel)
        dialog.setDefaultButton(save)
        dialog.exec()
        return dialog.clickedButton() is save

    def start_simulation(self) -> None:
        """Revalidate, save confirmed edits, and start one embedded Inspector."""
        if self._active:
            return
        report = self.validate_runtime()
        if report is None or not report.valid:
            return
        project = self._project_provider()
        if project is None:
            return
        if project.dirty and (not self._confirm_save() or not self._save_project()):
            return
        try:
            config = self.launch_config()
            # A worker reads files independently. Recheck the exact on-disk
            # input after saving, rather than launching stale in-memory data.
            loaded = RobotPackLoader().load(config.pack_path)
            report = validate_runtime_launch(
                loaded, config, isaacsim_python=self._isaacsim_python_override()
            )
            self._show_report(report)
            if not report.valid:
                return
            from modsim_robotics_studio.runtime_window import RuntimeInspectorWindow

            self._discard_inspector()
            self.inspector = RuntimeInspectorWindow(
                config,
                self.live_page,
                embedded=True,
                auto_start=False,
                units=self._units,
                isaacsim_python=self._isaacsim_python_override(),
            )
            self.inspector.execution_finished.connect(self._execution_finished)
            self.inspector.execution_failed.connect(self._execution_failed)
            self.inspector_layout.addWidget(self.inspector)
            execution = config.demo.value if config.script_path is None else config.script_path.stem
            self.run_label.setText(
                f"{project.pack.manifest.name} · {config.backend} · {execution} · "
                "Saved pack snapshot; authoring edits apply on the next launch."
            )
            self.pages.setCurrentWidget(self.live_page)
            self._set_active(True)
            _LOGGER.info(
                "Starting embedded runtime pack=%s backend=%s execution=%s view=%s",
                config.pack_path,
                config.backend,
                execution,
                config.view_id,
            )
            self.inspector.start()
        except Exception as error:
            _LOGGER.exception("Could not start embedded runtime")
            # A controller may fail after acquiring resources. Keep its widget
            # alive and persistence locked until cooperative shutdown succeeds.
            stopped = self.stop_and_wait()
            self._set_active(not stopped)
            if stopped:
                self.pages.setCurrentWidget(self.setup_page)
            else:
                self.run_label.setText(f"Could not start simulation · {error}")
            self.readiness_label.setText("Could not start simulation")
            self._set_readiness_state("error")
            self.readiness.setPlainText(str(error))

    def _set_active(self, active: bool) -> None:
        self._active = active
        self.back_button.setEnabled(not active)
        self.settings.setEnabled(not active)
        self.validate_button.setEnabled(not active)
        self.start_button.setEnabled(not active)
        self.project_controls.setEnabled(not active)
        self.execution_active_changed.emit(active)

    def _execution_finished(self) -> None:
        self._set_active(False)

    def _execution_failed(self, message: str) -> None:
        self.run_label.setText(f"Simulation failed · {message}")

    def _back_to_setup(self) -> None:
        if not self._active:
            self.pages.setCurrentWidget(self.setup_page)
            self.refresh_project()

    def _discard_inspector(self) -> None:
        if self.inspector is not None:
            if not self.inspector.stop_and_wait():
                raise RuntimeError("The previous runtime is still stopping. Try again shortly.")
            self.inspector_layout.removeWidget(self.inspector)
            self.inspector.close()
            self.inspector.deleteLater()
            self.inspector = None

    def stop_and_wait(self, timeout_ms: int = 10_000) -> bool:
        """Stop execution before Studio closes or replaces the live Inspector.

        Args:
            timeout_ms: Maximum cooperative shutdown wait in milliseconds.

        Returns:
            Whether the runtime released its execution resources in time.
        """
        if self.inspector is None:
            return True
        stopped = self.inspector.stop_and_wait(timeout_ms)
        if stopped:
            self._set_active(False)
        return stopped

    def reset_project(self) -> bool:
        """Release execution and clear the previous project's Inspector and form.

        Returns:
            True after all execution resources are released and project state
            is cleared. False leaves the current Inspector in place for retry.

        Raises:
            RuntimeError: The previous Inspector still owns execution resources.
        """
        if not self.stop_and_wait():
            return False
        self._discard_inspector()
        self.configure_project(None)
        self._pack_root = None
        self.run_label.clear()
        self.readiness.clear()
        self.readiness_label.setText("Open a project and choose a robot to configure a run.")
        self._set_readiness_state("")
        self.pages.setCurrentWidget(self.setup_page)
        self._refreshing = True
        try:
            for choice in (
                self.module_type,
                self.model_view,
                self.fixed_connector,
                self.moving_connector,
            ):
                choice.clear()
        finally:
            self._refreshing = False
        self.pack_label.setText("Open a project and choose a Robot Pack first.")
        self.settings.setEnabled(False)
        self.validate_button.setEnabled(False)
        self.start_button.setEnabled(False)
        return True


__all__ = ["RuntimeWorkspace"]
