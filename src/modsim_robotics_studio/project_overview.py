"""Visible next actions for a project's robot, model view, and saved runs."""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QResizeEvent
from PySide6.QtWidgets import (
    QBoxLayout,
    QFrame,
    QLabel,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)


class ProjectOverview(QWidget):
    """Show a guided project workflow without owning project data or persistence.

    Args:
        parent: Optional owner of this overview page.

    The shell handles the six action signals. Updating this page never imports
    robot assets, executes scripts, or writes project files.
    """

    import_urdf_requested = Signal()
    import_pack_requested = Signal()
    choose_library_requested = Signal()
    edit_pack_requested = Signal()
    model_view_requested = Signal()
    runtime_requested = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("Panel")
        self.setMinimumWidth(0)
        self._configured = False
        self._busy = False
        self._has_pack = False
        self._has_runtime_view = False
        self._action_rows: list[QBoxLayout] = []
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.scroll_area = QScrollArea()
        self.scroll_area.setWidgetResizable(True)
        self.scroll_area.setFrameShape(QFrame.Shape.NoFrame)
        self.scroll_area.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        content = QWidget()
        content.setMinimumWidth(0)
        content.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self._content_layout = QVBoxLayout(content)
        self._content_layout.setContentsMargins(18, 16, 18, 18)
        self._content_layout.setSpacing(16)
        self.title = self._label("Your project", "SectionTitle")
        self._content_layout.addWidget(self.title)
        self.next_step = self._label("Choose a robot to begin.", "Muted")
        self._content_layout.addWidget(self.next_step)
        self.project_location = self._label("", "Muted")
        self.library_location = self._label("", "Muted")
        self._content_layout.addWidget(self.project_location)
        self._content_layout.addWidget(self.library_location)

        robot = self._step(
            "1 · Choose robot",
            "Import a robot into your library or choose an installed Robot Pack. "
            "The project keeps an association with the robot definition.",
        )
        self.robot_status = self._label("No robot selected.")
        robot.addWidget(self.robot_status)
        self.import_urdf_button = self._button("Import URDF", self.import_urdf_requested.emit)
        self.import_pack_button = self._button("Import Robot Pack", self.import_pack_requested.emit)
        self.choose_library_button = self._button(
            "Choose installed Robot Pack", self.choose_library_requested.emit
        )
        self._buttons(
            robot, self.import_urdf_button, self.import_pack_button, self.choose_library_button
        )

        author = self._step(
            "2 · Prepare robot and model view",
            "Review the robot's connectors and select a generated model view "
            "for runtime inspection.",
        )
        self.view_status = self._label("Choose a robot first.")
        author.addWidget(self.view_status)
        self.edit_pack_button = self._button("Edit Robot Pack", self.edit_pack_requested.emit)
        self.model_view_button = self._button("Add model view", self.model_view_requested.emit)
        self._buttons(author, self.edit_pack_button, self.model_view_button)

        runtime = self._step(
            "3 · Configure and run",
            "Choose a built-in demonstration or a project script, save its run configuration, "
            "then validate and start the simulation.",
        )
        self.run_status = self._label("No saved run configurations.")
        runtime.addWidget(self.run_status)
        self.runtime_button = self._button("Open Runtime", self.runtime_requested.emit)
        self._buttons(runtime, self.runtime_button)
        self._content_layout.addStretch(1)
        self.scroll_area.setWidget(content)
        layout.addWidget(self.scroll_area)
        self._update_actions()

    @staticmethod
    def _label(text: str, style: str = "") -> QLabel:
        label = QLabel(text)
        label.setTextFormat(Qt.TextFormat.PlainText)
        label.setWordWrap(True)
        label.setMinimumWidth(0)
        label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        if style:
            label.setObjectName(style)
        return label

    def _step(self, title: str, description: str) -> QVBoxLayout:
        card = QFrame()
        card.setObjectName("Panel")
        card.setMinimumWidth(0)
        layout = QVBoxLayout(card)
        layout.setContentsMargins(14, 12, 14, 14)
        layout.setSpacing(10)
        layout.addWidget(self._label(title, "SectionTitle"))
        layout.addWidget(self._label(description, "Muted"))
        self._content_layout.addWidget(card)
        return layout

    @staticmethod
    def _button(text: str, callback: Callable[[], None]) -> QPushButton:
        button = QPushButton(text)
        button.setAccessibleName(text)
        button.setMinimumHeight(40)
        button.setMinimumWidth(0)
        button.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)

        def clicked(_checked: bool = False) -> None:
            callback()

        button.clicked.connect(clicked)
        return button

    def _buttons(self, layout: QVBoxLayout, *buttons: QPushButton) -> None:
        row = QBoxLayout(QBoxLayout.Direction.TopToBottom)
        row.setSpacing(8)
        for button in buttons:
            row.addWidget(button)
        layout.addLayout(row)
        self._action_rows.append(row)
        self._update_button_layout()

    def _update_button_layout(self) -> None:
        direction = (
            QBoxLayout.Direction.TopToBottom
            if self.width() < 760
            else QBoxLayout.Direction.LeftToRight
        )
        for row in self._action_rows:
            row.setDirection(direction)

    def resizeEvent(self, event: QResizeEvent) -> None:
        """Stack actions when the overview has limited horizontal space.

        Args:
            event: Qt resize event for this overview page.
        """
        super().resizeEvent(event)
        self._update_button_layout()

    def set_project(
        self,
        *,
        name: str,
        project_path: Path,
        library_path: Path | None,
        pack_name: str | None,
        pack_path: Path | None,
        has_runtime_view: bool,
        run_count: int,
        library_error: str = "",
    ) -> None:
        """Render project readiness and its actual storage locations.

        Args:
            name: Project display name.
            project_path: Location of the saved project's association manifest.
            library_path: Selected Robot Pack library, or None if it cannot be resolved.
            pack_name: Selected robot's display name, or None before selection.
            pack_path: Selected Robot Pack directory, or None before selection.
            has_runtime_view: Whether the selected pack supplies a runtime recipe.
            run_count: Number of named run configurations in the project.
            library_error: Actionable library error to display when resolution fails.

        Raises:
            ValueError: run_count is negative.
        """
        if run_count < 0:
            raise ValueError("run_count must be non-negative")
        self._configured = True
        self._has_pack = pack_path is not None
        self._has_runtime_view = has_runtime_view
        self.title.setText(name)
        self.project_location.setText(f"Project associations: {project_path}")
        self.library_location.setText(
            f"Robot Pack library: {library_path}"
            if library_path is not None
            else "Robot Pack library unavailable: "
            + (library_error or "Check the selected ModSim home and its library configuration.")
        )
        self.robot_status.setText(
            "No robot selected. Import one or choose an installed pack below."
            if pack_path is None
            else f"Selected robot: {pack_name or pack_path.name}\nRobot Pack: {pack_path}"
        )
        self.view_status.setText(
            "Choose a robot first."
            if pack_path is None
            else "A runtime model view is available."
            if has_runtime_view
            else "Add a model view so the Runtime Inspector can display this robot."
        )
        self.run_status.setText(
            "No saved run configurations. Create one in Runtime."
            if run_count == 0
            else f"{run_count} saved run {'configuration' if run_count == 1 else 'configurations'}."
        )
        self.next_step.setText(
            "Start with step 1: choose the robot for this project."
            if pack_path is None
            else "Next: prepare a model view, then configure your run."
            if not has_runtime_view
            else "Next: configure and save your first run."
            if run_count == 0
            else "Ready: open Runtime to select, validate, or start a saved run."
        )
        self._update_actions()

    def set_busy(self, busy: bool) -> None:
        """Disable project actions while an execution or operation owns the UI.

        Args:
            busy: Whether to prevent actions until the current operation ends.
        """
        self._busy = busy
        self._update_actions()

    def _update_actions(self) -> None:
        editable = self._configured and not self._busy
        for button in (
            self.import_urdf_button,
            self.import_pack_button,
            self.choose_library_button,
        ):
            button.setEnabled(editable)
        self.edit_pack_button.setEnabled(editable and self._has_pack)
        self.model_view_button.setEnabled(
            editable and self._has_pack and not self._has_runtime_view
        )
        self.runtime_button.setEnabled(editable and self._has_pack)
