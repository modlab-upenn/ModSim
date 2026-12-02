"""Event-model validation, cell formatting, and Qt ownership regression tests."""

from __future__ import annotations

import gc
import os
import weakref

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")


from PySide6.QtCore import QEvent, QModelIndex, Qt
from PySide6.QtWidgets import QApplication
from shiboken6 import isValid
from tests import studio_fixtures

from modsim_robotics.runtime.inspection import RuntimeEventRow
from modsim_robotics_studio import runtime_events
from modsim_robotics_studio.runtime_events import RuntimeEventLogWidget, RuntimeEventTableModel

application = studio_fixtures.application_with_events


def test_event_updates_keep_append_signals_and_validate_replacement_contents(
    application: QApplication,
) -> None:
    model = RuntimeEventTableModel()
    inserted: list[tuple[int, int]] = []
    reset: list[bool] = []

    def rows_inserted(_parent: QModelIndex, first: int, last: int) -> None:
        inserted.append((first, last))

    model.rowsInserted.connect(rows_inserted)
    model.modelReset.connect(lambda: reset.append(True))
    rows = tuple(
        RuntimeEventRow(
            sequence=index,
            time_s=(index + 1) * 0.125,
            kind="DockCandidateDetected" if index == 0 else "DockCommitted",
            detail="alpha/front <-> beta/rear" + (" (index 0)" if index else ""),
        )
        for index in range(4)
    )
    with pytest.raises(ValueError, match="unique ascending"):
        model.set_events((rows[0], rows[0]))
    assert model.rowCount() == 0
    model.set_events(rows[:2])
    model.set_events(tuple(row.model_copy() for row in rows[:2]))
    application.processEvents()
    assert model.rowCount() == 2
    assert model.columnCount() == 4
    assert model.data(model.index(0, 0)) == "0"
    assert model.data(model.index(0, 1)) == "0.125"
    assert model.data(model.index(1, 2)) == "DockCommitted"
    assert model.data(model.index(1, 3)) == rows[1].detail
    assert (
        model.headerData(2, Qt.Orientation.Horizontal, int(Qt.ItemDataRole.DisplayRole)) == "Event"
    )
    model.set_events(rows)
    assert inserted == [(0, 1), (2, 3)]
    assert reset == []

    for invalid in ((*rows, rows[-1]), (rows[0], rows[2], rows[1], rows[3])):
        with pytest.raises(ValueError, match="unique ascending"):
            model.set_events(invalid)
        assert model.events is rows
    changed = rows[1].model_copy(update={"detail": "replacement"})
    model.set_events((rows[0], changed, *rows[2:]))
    assert reset == [True]
    assert model.events[1] == changed
    model.set_events((rows[1],))
    assert model.rowCount() == 1
    assert model.events == (rows[1],)
    model.set_events(())
    assert model.rowCount() == 0
    assert reset == [True, True, True]


def test_sequence_and_kind_cells_do_not_format_unrequested_quantities(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    model = RuntimeEventTableModel()
    row = RuntimeEventRow(
        sequence=0,
        time_s=0.1,
        kind="ConnectorOverloaded",
        subject="connection",
        measured_force_n=10.0,
        force_limit_n=2.0,
    )
    model.set_events((row,))

    def unexpected_conversion(*_args: object) -> str:
        raise AssertionError("an unrelated cell formatted a physical quantity")

    monkeypatch.setattr(runtime_events, "format_quantity", unexpected_conversion)
    monkeypatch.setattr(runtime_events, "from_si", unexpected_conversion)
    assert model.data(model.index(0, 0)) == "0"
    assert model.data(model.index(0, 2)) == "ConnectorOverloaded"
    assert model.data(QModelIndex()) is None


def test_repeated_event_widget_teardown_releases_children_and_event_history(
    application: QApplication,
) -> None:
    history_refs: list[weakref.ReferenceType[RuntimeEventRow]] = []
    widget_refs: list[weakref.ReferenceType[RuntimeEventLogWidget]] = []
    for _ in range(20):
        widget = RuntimeEventLogWidget()
        rows = (
            RuntimeEventRow(sequence=0, time_s=0.1, kind="DockCandidateDetected"),
            RuntimeEventRow(sequence=1, time_s=0.2, kind="DockCommitted", detail="docked"),
        )
        widget.set_events(rows)
        application.processEvents()
        history_refs.extend(weakref.ref(row) for row in rows)
        widget_refs.append(weakref.ref(widget))
        table, model = widget.table, widget.model
        assert model.events == rows
        assert table.model() is model
        sizing = table.findChild(runtime_events.TableRowSizing)
        assert sizing is not None
        widget.close()
        widget.deleteLater()
        application.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        assert not isValid(widget)
        assert not isValid(table)
        assert not isValid(model)
        assert not isValid(sizing)
        del widget, rows, table, model, sizing
    gc.collect()
    assert all(reference() is None for reference in widget_refs)
    assert all(reference() is None for reference in history_refs)
