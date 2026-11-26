"""Event-model validation, cell formatting, and Qt ownership regression tests."""

from __future__ import annotations

import gc
import os
import weakref
from collections.abc import Iterator

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6.QtCore import QEvent, QModelIndex
from PySide6.QtWidgets import QApplication
from shiboken6 import isValid

from modsim_robotics.runtime.inspection import RuntimeEventRow
from modsim_robotics_studio import runtime_events
from modsim_robotics_studio.runtime_events import RuntimeEventLogWidget, RuntimeEventTableModel


@pytest.fixture(scope="module")
def application() -> Iterator[QApplication]:
    existing = QApplication.instance()
    app = existing if isinstance(existing, QApplication) else QApplication([])
    yield app
    app.processEvents()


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
        RuntimeEventRow(sequence=index, time_s=index * 0.01, kind="DockCommitted")
        for index in range(4)
    )
    model.set_events(rows[:2])
    model.set_events(tuple(row.model_copy() for row in rows[:2]))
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
    model.set_events(())
    assert model.rowCount() == 0
    assert reset == [True, True]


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
        row = RuntimeEventRow(sequence=0, time_s=0.0, kind="DockCommitted")
        widget.set_events((row,))
        history_refs.append(weakref.ref(row))
        widget_refs.append(weakref.ref(widget))
        table, model = widget.table, widget.model
        sizing = table.findChild(runtime_events.TableRowSizing)
        assert sizing is not None
        widget.close()
        widget.deleteLater()
        application.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        assert not isValid(widget)
        assert not isValid(table)
        assert not isValid(model)
        assert not isValid(sizing)
        del widget, row, table, model, sizing
    gc.collect()
    assert all(reference() is None for reference in widget_refs)
    assert all(reference() is None for reference in history_refs)
