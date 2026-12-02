"""Stage project metadata through one editor, without persisting project files."""

from __future__ import annotations

from PySide6.QtCore import QSize, Qt
from PySide6.QtWidgets import (
    QDialog,
    QDialogButtonBox,
    QFormLayout,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from modsim_robotics_studio._window_sizing import manage_window
from modsim_robotics_studio.project_file import StudioProjectFile


class ProjectSettingsDialog(QDialog):
    """Edit one immutable project snapshot for the shell to stage after Apply.

    Args:
        project_file: Current project, including any pending run or metadata edits.
        parent: Optional owner of this modal dialog.

    Both fields are validated before accepting. The dialog never saves files,
    checks an interpreter, or changes the original snapshot. Save Project is
    responsible for persisting the accepted settings together with other edits.
    """

    def __init__(self, project_file: StudioProjectFile, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._project_file = project_file
        self.setWindowTitle("Project settings")
        layout = QVBoxLayout(self)
        content = QWidget()
        content.setMinimumWidth(0)
        content.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        form = QFormLayout(content)
        form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        self.name = QLineEdit(project_file.name)
        self.name.setAccessibleName("Project name")
        form.addRow("Name", self.name)
        location = QLabel(str(project_file.path))
        location.setTextFormat(Qt.TextFormat.PlainText)
        location.setWordWrap(True)
        location.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        form.addRow("Manifest", location)
        interpreter = QWidget()
        interpreter_layout = QHBoxLayout(interpreter)
        interpreter_layout.setContentsMargins(0, 0, 0, 0)
        self.isaacsim_python = QLineEdit(project_file.settings.isaacsim_python or "")
        self.isaacsim_python.setAccessibleName("Project Isaac Sim Python")
        self.isaacsim_python.setMinimumWidth(0)
        self.isaacsim_python.setPlaceholderText("Inherit the ModSim default")
        interpreter_layout.addWidget(self.isaacsim_python, 1)
        self.browse_button = QPushButton("Browse")
        self.browse_button.clicked.connect(self._browse)
        interpreter_layout.addWidget(self.browse_button)
        form.addRow("Isaac Sim Python", interpreter)
        help_text = QLabel(
            "Optional override shared by this project's runs. Leave empty to inherit "
            "File > ModSim settings, then MODSIM_ISAACSIM_PYTHON. Relative paths use "
            "the project directory. Apply stages these changes; Save Project writes them."
        )
        help_text.setWordWrap(True)
        help_text.setObjectName("Muted")
        form.addRow(help_text)
        self.error_label = QLabel()
        self.error_label.setTextFormat(Qt.TextFormat.PlainText)
        self.error_label.setWordWrap(True)
        self.error_label.hide()
        form.addRow(self.error_label)
        for field in (self.name, self.isaacsim_python):
            field.textChanged.connect(self._clear_error)
        self.scroll_area = QScrollArea()
        self.scroll_area.setWidgetResizable(True)
        self.scroll_area.setFrameShape(QFrame.Shape.NoFrame)
        self.scroll_area.setWidget(content)
        layout.addWidget(self.scroll_area, 1)
        self.buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Apply | QDialogButtonBox.StandardButton.Cancel
        )
        apply = self.buttons.button(QDialogButtonBox.StandardButton.Apply)
        assert apply is not None
        apply.clicked.connect(self.accept)
        self.buttons.rejected.connect(self.reject)
        layout.addWidget(self.buttons)
        self._sizing = manage_window(
            self, "project-settings", preferred=QSize(680, 360), persist=False
        )

    def updated_project(self) -> StudioProjectFile:
        """Return validated edits while retaining all pending project data.

        Returns:
            An immutable staged snapshot, or the original snapshot if fields are unchanged.

        Raises:
            ValueError: The name is invalid or interpreter text contains control characters.
        """
        updated = self._project_file.with_name(self.name.text()).with_isaacsim_python(
            self.isaacsim_python.text()
        )
        if (
            updated.name == self._project_file.name
            and updated.settings == self._project_file.settings
        ):
            return self._project_file
        return updated

    def accept(self) -> None:
        """Keep invalid text open for correction before staging either field."""
        try:
            self.updated_project()
        except ValueError as error:
            self.error_label.setText(str(error))
            self.error_label.show()
            return
        super().accept()

    def _clear_error(self) -> None:
        self.error_label.clear()
        self.error_label.hide()

    def _browse(self) -> None:
        from modsim_robotics_studio.main_window import (
            _select_path,  # pyright: ignore[reportPrivateUsage]
        )

        selected = _select_path(
            self, "Select project Isaac Sim Python", self.isaacsim_python.text()
        )
        if selected:
            self.isaacsim_python.setText(selected)
