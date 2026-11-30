"""Project entry points and recent history without document or storage ownership."""

from __future__ import annotations

from collections.abc import Sequence

from PySide6.QtCore import QEvent, QObject, QSize, Qt, QTimer, Signal
from PySide6.QtGui import QResizeEvent
from PySide6.QtWidgets import (
    QBoxLayout,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLayout,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from modsim_robotics_studio._loading import LoadingPanel
from modsim_robotics_studio.recent_projects import RecentProject


class _ProjectNameButton(QPushButton):
    """Keep a recent name readable without widening the landing page."""

    def __init__(self, name: str, path: str) -> None:
        super().__init__(name.replace("&", "&&"))
        self._name = name
        self.setObjectName("RecentProjectButton")
        self.setAccessibleName(f"Open project {name}")
        self.setToolTip(f"{name}\n{path}")
        self.setProperty("projectPath", path)
        self.setMinimumWidth(0)
        self.setMinimumHeight(36)
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)

    def minimumSizeHint(self) -> QSize:
        return QSize(0, super().minimumSizeHint().height())

    def resizeEvent(self, event: QResizeEvent) -> None:
        super().resizeEvent(event)
        self.setText(
            self.fontMetrics()
            .elidedText(self._name, Qt.TextElideMode.ElideRight, max(0, self.width() - 28))
            .replace("&", "&&")
        )


class ProjectLanding(QWidget):
    """Offer explicit project creation/opening and a removable recent-project list.

    Args:
        parent: Optional owner of this landing page.

    The shell owns all dialogs and persistence. Signals carry manifest paths;
    displaying or removing a history entry never opens or modifies its files.
    """

    new_project_requested = Signal()
    open_project_requested = Signal()
    recent_project_requested = Signal(str)
    remove_recent_requested = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("ProjectLanding")
        self.setMinimumWidth(0)
        self._busy = False
        self._reflowing = False
        self._reflow_pending = False
        self._recent_actions: list[tuple[QPushButton, QToolButton, bool]] = []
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
        self._content_layout.setContentsMargins(16, 16, 16, 16)
        self._content_layout.setSizeConstraint(QLayout.SizeConstraint.SetMinimumSize)
        self._body = QBoxLayout(QBoxLayout.Direction.TopToBottom)
        self._body.setSpacing(20)
        self._content_layout.addLayout(self._body)
        self._content_layout.addStretch(1)

        self.cover = LoadingPanel("Your projects")
        self.cover.set_stage("Create a new project or open one to continue.")
        self.cover.set_busy(False)
        actions = QVBoxLayout()
        actions.setSpacing(10)
        self.new_project_button = QPushButton("New Project")
        self.new_project_button.setProperty("primary", True)
        self.new_project_button.clicked.connect(self.new_project_requested.emit)
        self.open_project_button = QPushButton("Open Project")
        self.open_project_button.clicked.connect(self.open_project_requested.emit)
        for button in (self.new_project_button, self.open_project_button):
            button.setAccessibleName(button.text())
            button.setMinimumHeight(40)
            actions.addWidget(button)
        cover_layout = self.cover.copy.layout()
        assert isinstance(cover_layout, QVBoxLayout)
        cover_layout.insertLayout(cover_layout.count() - 1, actions)
        self._body.addWidget(self.cover, 1, Qt.AlignmentFlag.AlignTop)

        self.recent_list = QWidget()
        self.recent_list.setMinimumWidth(0)
        self.recent_list.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self._recent_layout = QVBoxLayout(self.recent_list)
        self._recent_layout.setContentsMargins(0, 0, 0, 0)
        self._recent_layout.setSpacing(12)
        title = self._label("Recent projects", "SectionTitle")
        self._recent_layout.addWidget(title)
        self.empty_label = self._label(
            "No recent projects yet. Create a project or open an existing project file.", "Muted"
        )
        self._recent_layout.addWidget(self.empty_label)
        self._rows = QWidget()
        self._rows.setMinimumWidth(0)
        self._rows_layout = QVBoxLayout(self._rows)
        self._rows_layout.setContentsMargins(0, 0, 0, 0)
        self._rows_layout.setSpacing(10)
        self._recent_layout.addWidget(self._rows)
        self._body.addWidget(self.recent_list, 1, Qt.AlignmentFlag.AlignTop)
        self.scroll_area.setWidget(content)
        layout.addWidget(self.scroll_area)
        self.cover.installEventFilter(self)
        self.set_recent_projects(())

    @staticmethod
    def _label(text: str, style: str = "") -> QLabel:
        label = QLabel(text)
        label.setTextFormat(Qt.TextFormat.PlainText)
        label.setWordWrap(True)
        label.setMinimumWidth(0)
        label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        if style:
            label.setObjectName(style)
        return label

    def set_recent_projects(self, entries: Sequence[RecentProject]) -> None:
        """Display at most ten recent entries in the order supplied by the shell.

        Args:
            entries: Recent project metadata, including each manifest's availability.
                Missing manifests remain visible with only history removal enabled.

        No entry is opened automatically, and no history or project file is written.
        """
        while self._rows_layout.count():
            item = self._rows_layout.takeAt(0)
            if item is not None and (widget := item.widget()) is not None:
                widget.hide()
                widget.setParent(None)
                widget.deleteLater()
        self._recent_actions.clear()
        selected = entries[:10]
        self.empty_label.setVisible(not selected)
        for entry in selected:
            path = str(entry.path)
            row = QFrame()
            row.setObjectName("Panel")
            row.setMinimumWidth(0)
            row_layout = QVBoxLayout(row)
            row_layout.setContentsMargins(10, 8, 10, 10)
            row_layout.setSpacing(6)
            heading = QHBoxLayout()
            name = _ProjectNameButton(entry.name, path)
            name.clicked.connect(
                lambda _checked=False, manifest=path: self.recent_project_requested.emit(manifest)
            )
            heading.addWidget(name, 1)
            remove = QToolButton()
            remove.setText("Remove")
            remove.setAccessibleName(f"Remove {entry.name} from recent projects")
            remove.setToolTip("Remove from recent projects. Project files are kept.")
            remove.setProperty("projectPath", path)
            remove.clicked.connect(
                lambda _checked=False, manifest=path: self.remove_recent_requested.emit(manifest)
            )
            heading.addWidget(remove)
            row_layout.addLayout(heading)
            location = self._label(path, "Muted")
            location.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            row_layout.addWidget(location)
            if not entry.available:
                row_layout.addWidget(
                    self._label("Missing — move it back or remove this entry.", "Muted")
                )
            self._rows_layout.addWidget(row)
            self._recent_actions.append((name, remove, entry.available))
        self._update_actions()
        self._reflow()

    def set_busy(self, busy: bool) -> None:
        """Disable entry actions while the shell is opening or creating a project.

        Args:
            busy: Whether a current operation prevents another project action.
        """
        self._busy = busy
        self._update_actions()

    def _update_actions(self) -> None:
        self.new_project_button.setEnabled(not self._busy)
        self.open_project_button.setEnabled(not self._busy)
        for name, remove, available in self._recent_actions:
            name.setEnabled(not self._busy and available)
            remove.setEnabled(not self._busy)

    def _reflow(self) -> None:
        if self._reflowing:
            return
        self._reflowing = True
        try:
            # The cover derives its minimum height after receiving its new
            # width. A second layout pass places history below that height.
            for _ in range(2):
                self._body.invalidate()
                self._content_layout.invalidate()
                self._content_layout.activate()
        finally:
            self._reflowing = False

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:
        """Reflow after the cover's font or wrapped copy changes its minimum size.

        Args:
            watched: Child object receiving the event.
            event: Qt event for the observed child.

        Returns:
            Whether the normal QWidget event filter consumed the event.
        """
        layout_changed = event.type() in (QEvent.Type.LayoutRequest, QEvent.Type.Resize)
        if watched is self.cover and layout_changed and not self._reflow_pending:
            self._reflow_pending = True
            QTimer.singleShot(0, self, self._reflow_queued)
        return super().eventFilter(watched, event)

    def _reflow_queued(self) -> None:
        self._reflow_pending = False
        self._reflow()

    def resizeEvent(self, event: QResizeEvent) -> None:
        """Place recent projects below the cover when horizontal room is limited.

        Args:
            event: Qt resize event for this landing page.
        """
        super().resizeEvent(event)
        self._body.setDirection(
            QBoxLayout.Direction.LeftToRight
            if self.width() >= 880
            else QBoxLayout.Direction.TopToBottom
        )
        self._reflow()
