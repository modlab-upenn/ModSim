"""Qt event-table widgets for immutable runtime event rows."""

from __future__ import annotations

from PySide6.QtCore import (
    QAbstractTableModel,
    QEvent,
    QModelIndex,
    QObject,
    QPersistentModelIndex,
    Qt,
)
from PySide6.QtWidgets import (
    QAbstractItemView,
    QHeaderView,
    QTableView,
    QVBoxLayout,
    QWidget,
)

from modsim_robotics.runtime.inspection import RuntimeEventRow
from modsim_robotics.units import QuantityKind, UnitPreferences, format_quantity, from_si

_HEADERS = ("Seq", "Sim time (s)", "Event", "Detail")


class TableRowSizing(QObject):
    """Fit a table's default row height without scanning its model."""

    def __init__(self, table: QTableView) -> None:
        super().__init__(table)
        self._table = table
        table.installEventFilter(self)
        self._refresh()

    def _refresh(self) -> None:
        row_height = self._table.fontMetrics().height() + 4
        header = self._table.verticalHeader()
        header.setMinimumSectionSize(row_height)
        header.setDefaultSectionSize(row_height)

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:
        if watched is self._table and event.type() in (
            QEvent.Type.FontChange,
            QEvent.Type.StyleChange,
        ):
            self._refresh()
        return super().eventFilter(watched, event)


class RuntimeEventTableModel(QAbstractTableModel):
    """Read-only table model that efficiently appends ordered event deltas."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._events: tuple[RuntimeEventRow, ...] = ()
        self._units = UnitPreferences()

    def set_units(self, preferences: UnitPreferences) -> None:
        """Refresh display times while leaving ordered event records unchanged."""
        self._units = preferences
        self.headerDataChanged.emit(Qt.Orientation.Horizontal, 1, 1)
        if self._events:
            self.dataChanged.emit(self.index(0, 1), self.index(len(self._events) - 1, 3))

    def _detail(self, event: RuntimeEventRow) -> str:
        if event.measured_force_n is not None and event.force_limit_n is not None:
            quantity = event.overload_quantity or "force_magnitude"
            kind = {
                "force_magnitude": QuantityKind.FORCE,
                "normal_force": QuantityKind.FORCE,
                "shear_force": QuantityKind.FORCE,
                "bending_moment": QuantityKind.TORQUE,
                "torsion_moment": QuantityKind.TORQUE,
                "magnet_height": QuantityKind.LENGTH,
            }.get(quantity)
            if kind is None:
                return event.detail
            unit = self._units.unit_for(kind)
            measured = format_quantity(event.measured_force_n, unit)
            limit = format_quantity(event.force_limit_n, unit)
            label = "" if quantity == "force_magnitude" else f"{quantity.replace('_', ' ')} "
            return f"{event.subject}: {label}{measured} > {limit}"
        return event.detail

    @property
    def events(self) -> tuple[RuntimeEventRow, ...]:
        """Return every event row currently shown."""
        return self._events

    def set_events(self, events: tuple[RuntimeEventRow, ...]) -> None:
        """Replace or append the complete ordered presentation event list."""
        if events is self._events or events == self._events:
            return

        old_count = len(self._events)
        append = len(events) > old_count and all(
            previous is current or previous == current
            for previous, current in zip(self._events, events, strict=False)
        )
        # An unchanged prefix was already validated when it entered the model.
        # Validate only appended rows, without copying or sorting the history.
        first = old_count if append else 0
        previous_sequence = events[first - 1].sequence if first else None
        for index in range(first, len(events)):
            sequence = events[index].sequence
            if previous_sequence is not None and sequence <= previous_sequence:
                raise ValueError("runtime event rows must have unique ascending sequence numbers")
            previous_sequence = sequence
        if append:
            self.beginInsertRows(QModelIndex(), old_count, len(events) - 1)
            self._events = events
            self.endInsertRows()
            return

        self.beginResetModel()
        self._events = events
        self.endResetModel()

    def rowCount(
        self,
        parent: QModelIndex | QPersistentModelIndex = QModelIndex(),  # noqa: B008
    ) -> int:
        if parent.isValid():
            return 0
        return len(self._events)

    def columnCount(
        self,
        parent: QModelIndex | QPersistentModelIndex = QModelIndex(),  # noqa: B008
    ) -> int:
        if parent.isValid():
            return 0
        return len(_HEADERS)

    def data(
        self,
        index: QModelIndex | QPersistentModelIndex,
        role: int = int(Qt.ItemDataRole.DisplayRole),
    ) -> object:
        if not index.isValid() or not 0 <= index.row() < len(self._events):
            return None
        event = self._events[index.row()]
        if role == int(Qt.ItemDataRole.DisplayRole):
            column = index.column()
            if column == 0:
                return str(event.sequence)
            if column == 1:
                return f"{from_si(event.time_s, self._units.time_unit):.6g}"
            if column == 2:
                return event.kind
            return self._detail(event) if column == 3 else None
        if role == int(Qt.ItemDataRole.ToolTipRole):
            return self._detail(event) or event.kind
        if role == int(Qt.ItemDataRole.TextAlignmentRole) and index.column() in (0, 1):
            return int(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        return None

    def headerData(
        self,
        section: int,
        orientation: Qt.Orientation,
        role: int = int(Qt.ItemDataRole.DisplayRole),
    ) -> object:
        if role == int(Qt.ItemDataRole.ToolTipRole) and section == 3:
            return (
                "Structured physical quantities follow display preferences. "
                "Other diagnostic text retains its explicit source units."
            )
        if role != int(Qt.ItemDataRole.DisplayRole):
            return None
        if orientation == Qt.Orientation.Horizontal and 0 <= section < len(_HEADERS):
            if section == 1:
                return f"Sim time ({self._units.time_unit})"
            return _HEADERS[section]
        return str(section + 1) if orientation == Qt.Orientation.Vertical else None


class RuntimeEventLogWidget(QWidget):
    """Table view that follows new events only while already at the bottom."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.table = QTableView()
        self._row_sizing = TableRowSizing(self.table)
        self.model = RuntimeEventTableModel(self.table)
        self.table.setModel(self.model)
        self.table.setAlternatingRowColors(True)
        self.table.setShowGrid(False)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.verticalHeader().setVisible(False)
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(2, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(3, QHeaderView.ResizeMode.Stretch)
        layout.addWidget(self.table)

    def set_events(self, events: tuple[RuntimeEventRow, ...]) -> None:
        """Display a complete accumulated event sequence."""
        if events is self.model.events:
            return
        scrollbar = self.table.verticalScrollBar()
        follow_tail = scrollbar.value() >= scrollbar.maximum() - 1
        self.model.set_events(events)
        if follow_tail:
            self.table.scrollToBottom()

    def set_units(self, preferences: UnitPreferences) -> None:
        """Apply local time display preferences without changing event data."""
        self.model.set_units(preferences)


__all__ = ["RuntimeEventLogWidget", "RuntimeEventTableModel"]
