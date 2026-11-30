"""Edit local Studio defaults without changing project files or launching a backend."""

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
from modsim_robotics_studio.studio_settings import StudioSettings


class StudioSettingsDialog(QDialog):
    """Collect a local interpreter default for the shell to save after acceptance.

    Args:
        settings: Initial local defaults, kept unchanged while the form is edited.
        parent: Optional window owning this modal dialog.

    This dialog never writes settings or checks/executes the selected interpreter.
    Call settings() only after exec() returns Accepted to apply an explicit edit.
    """

    def __init__(self, settings: StudioSettings, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("ModSim settings")
        layout = QVBoxLayout(self)
        content = QWidget()
        content.setMinimumWidth(0)
        content.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        content_layout = QVBoxLayout(content)
        content_layout.setContentsMargins(0, 0, 0, 0)
        introduction = QLabel("Default runtime interpreter")
        introduction.setObjectName("SectionTitle")
        introduction.setWordWrap(True)
        content_layout.addWidget(introduction)
        form = QFormLayout()
        form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        interpreter = QWidget()
        interpreter_layout = QHBoxLayout(interpreter)
        interpreter_layout.setContentsMargins(0, 0, 0, 0)
        self.isaacsim_python = QLineEdit(settings.isaacsim_python or "")
        self.isaacsim_python.setObjectName("defaultIsaacSimPython")
        self.isaacsim_python.setAccessibleName("Default Isaac Sim Python")
        self.isaacsim_python.setMinimumWidth(0)
        self.isaacsim_python.setPlaceholderText("Full path to the dedicated Python executable")
        interpreter_layout.addWidget(self.isaacsim_python, 1)
        self.browse_button = QPushButton("Browse")
        self.browse_button.clicked.connect(self._browse)
        interpreter_layout.addWidget(self.browse_button)
        form.addRow("Isaac Sim Python", interpreter)
        content_layout.addLayout(form)
        help_text = QLabel(
            "Choose the full path to the dedicated Isaac Sim Python executable. "
            "Used unless a project overrides it. Empty uses MODSIM_ISAACSIM_PYTHON. "
            "The executable is checked when you validate or start a run."
        )
        help_text.setObjectName("Muted")
        help_text.setWordWrap(True)
        content_layout.addWidget(help_text)
        self.error_label = QLabel()
        self.error_label.setWordWrap(True)
        self.error_label.setTextFormat(Qt.TextFormat.PlainText)
        self.error_label.hide()
        content_layout.addWidget(self.error_label)
        self.isaacsim_python.textChanged.connect(self._clear_error)
        content_layout.addStretch(1)
        self.scroll_area = QScrollArea()
        self.scroll_area.setFrameShape(QFrame.Shape.NoFrame)
        self.scroll_area.setWidgetResizable(True)
        self.scroll_area.setWidget(content)
        layout.addWidget(self.scroll_area, 1)
        self.buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Save | QDialogButtonBox.StandardButton.Cancel
        )
        self.buttons.accepted.connect(self.accept)
        self.buttons.rejected.connect(self.reject)
        layout.addWidget(self.buttons)
        self._sizing = manage_window(
            self, "studio-settings", preferred=QSize(640, 320), persist=False
        )

    def settings(self) -> StudioSettings:
        """Return the edited local defaults without persisting or applying them.

        Returns:
            A detached immutable settings value with its interpreter normalized.

        Raises:
            ValueError: The interpreter text contains control characters.
        """
        return StudioSettings(isaacsim_python=self.isaacsim_python.text())

    def accept(self) -> None:
        """Accept valid input, keeping invalid text visible for correction."""
        try:
            self.settings()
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
            self, "Select default Isaac Sim Python", self.isaacsim_python.text().strip()
        )
        if selected:
            self.isaacsim_python.setText(selected)
