"""Local interpreter defaults persist only after explicit saves, without execution."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import os
import sys
import tomllib
from collections.abc import Iterator
from pathlib import Path
from types import ModuleType
from typing import TYPE_CHECKING, cast

import pytest

from modsim_robotics_studio import studio_settings
from modsim_robotics_studio.studio_settings import (
    StudioSettings,
    load_studio_settings,
    save_studio_settings,
)

if TYPE_CHECKING:
    from PySide6.QtWidgets import QApplication, QWidget

    from modsim_robotics_studio.settings_dialog import StudioSettingsDialog


def test_missing_settings_use_defaults_without_startup_writes(
    tmp_path: Path, caplog: pytest.LogCaptureFixture
) -> None:
    home = tmp_path / "absent-home"
    assert load_studio_settings(home) == StudioSettings()
    assert not home.exists()
    assert not caplog.text


def test_explicit_save_round_trips_quotes_spaces_and_relative_paths(tmp_path: Path) -> None:
    config = tmp_path / "config.toml"
    config.write_text("[paths]\nrobot_packs = 'shared'\n")
    original = config.read_bytes()
    preferences = StudioSettings(isaacsim_python='  environments/Isaac "6.2"/python  ')
    assert preferences.isaacsim_python == 'environments/Isaac "6.2"/python'
    save_studio_settings(preferences, tmp_path)
    assert load_studio_settings(tmp_path) == preferences
    parsed = tomllib.loads((tmp_path / "studio.toml").read_text())
    assert parsed == {"runtime": {"isaacsim_python": preferences.isaacsim_python}}
    assert config.read_bytes() == original
    assert sorted(path.name for path in tmp_path.iterdir()) == ["config.toml", "studio.toml"]


@pytest.mark.parametrize("value", [None, "", "   "])
def test_clearing_default_omits_interpreter_and_does_not_capture_environment(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, value: str | None
) -> None:
    monkeypatch.setenv("MODSIM_ISAACSIM_PYTHON", "/environment/isaac/python")
    save_studio_settings(StudioSettings("/previous/python"), tmp_path)
    save_studio_settings(StudioSettings(value), tmp_path)
    assert load_studio_settings(tmp_path).isaacsim_python is None
    assert "isaacsim_python" not in (tmp_path / "studio.toml").read_text()
    assert os.environ["MODSIM_ISAACSIM_PYTHON"] == "/environment/isaac/python"


def test_selected_home_environment_and_explicit_home_remain_independent(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    selected, legacy, explicit = (tmp_path / name for name in ("selected", "legacy", "explicit"))
    monkeypatch.setenv("MODSIM_PATH", str(selected))
    monkeypatch.setenv("MODSIM_HOME", str(legacy))
    save_studio_settings(StudioSettings("~/isaac/python"))
    save_studio_settings(StudioSettings("/another/python"), home=explicit)
    assert load_studio_settings().isaacsim_python == "~/isaac/python"
    assert load_studio_settings(home=explicit).isaacsim_python == "/another/python"
    assert not legacy.exists()


@pytest.mark.parametrize(
    "payload",
    [
        b"not TOML [",
        b"runtime = 'invalid'\n",
        b"[runtime]\nisaacsim_python = 42\n",
        b"[runtime]\nisaacsim_python = true\n",
        b'[runtime]\nisaacsim_python = "bad\\npython"\n',
        b"\xff\xfe",
    ],
)
def test_corrupt_settings_warn_and_keep_original_bytes(
    tmp_path: Path, caplog: pytest.LogCaptureFixture, payload: bytes
) -> None:
    path = tmp_path / "studio.toml"
    path.write_bytes(payload)
    assert load_studio_settings(tmp_path) == StudioSettings()
    assert path.read_bytes() == payload
    assert "Cannot read Studio settings" in caplog.text


@pytest.mark.parametrize("payload", ["", "[runtime]\n", '[runtime]\nisaacsim_python = " "\n'])
def test_missing_or_empty_runtime_key_means_no_default(tmp_path: Path, payload: str) -> None:
    (tmp_path / "studio.toml").write_text(payload)
    assert load_studio_settings(tmp_path) == StudioSettings()


def test_unreadable_settings_warn_without_rewriting(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    path = tmp_path / "studio.toml"
    path.write_text('[runtime]\nisaacsim_python = "/existing/python"\n')
    before = path.read_bytes()

    def deny_read(_target: Path, _mode: str = "r") -> None:
        raise PermissionError("injected unreadable settings")

    with monkeypatch.context() as blocked:
        blocked.setattr(Path, "open", deny_read)
        assert load_studio_settings(tmp_path) == StudioSettings()
    assert path.read_bytes() == before
    assert "injected unreadable settings" in caplog.text


@pytest.mark.parametrize(
    "value",
    [
        "/bad\npython",
        "/bad\tpython",
        "/bad\x00python",
        "/bad\x7fpython",
        "/bad\x85python",
        42,
        False,
    ],
)
def test_settings_reject_control_characters_and_non_strings(value: object) -> None:
    with pytest.raises(ValueError):
        StudioSettings(isaacsim_python=cast(str, value))


def test_symbolic_link_settings_do_not_follow_or_overwrite_target(
    tmp_path: Path, caplog: pytest.LogCaptureFixture
) -> None:
    target = tmp_path / "external.toml"
    target.write_text("untouched")
    (tmp_path / "studio.toml").symlink_to(target)
    assert load_studio_settings(tmp_path) == StudioSettings()
    assert "symbolic-link" in caplog.text
    with pytest.raises(ValueError, match="symbolic-link"):
        save_studio_settings(StudioSettings(), tmp_path)
    assert target.read_text() == "untouched"


def test_atomic_replace_failure_preserves_previous_settings_and_cleans_staging(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    save_studio_settings(StudioSettings("/original/python"), tmp_path)
    before = (tmp_path / "studio.toml").read_bytes()

    def fail_replace(_source: Path, _target: Path) -> None:
        raise OSError("injected atomic replacement failure")

    monkeypatch.setattr(studio_settings.os, "replace", fail_replace)
    with pytest.raises(OSError, match="injected atomic"):
        save_studio_settings(StudioSettings("/changed/python"), tmp_path)
    assert (tmp_path / "studio.toml").read_bytes() == before
    assert not tuple(tmp_path.glob(".studio-*"))


@pytest.fixture(scope="module")
def application() -> QApplication:
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    pytest.importorskip("PySide6")
    from PySide6.QtWidgets import QApplication

    existing = QApplication.instance()
    return existing if isinstance(existing, QApplication) else QApplication([])


@pytest.fixture
def dialog(application: QApplication) -> Iterator[StudioSettingsDialog]:
    from modsim_robotics_studio.settings_dialog import StudioSettingsDialog

    widget = StudioSettingsDialog(StudioSettings("/previous/python"))
    widget.show()
    application.processEvents()
    yield widget
    widget.close()
    widget.deleteLater()
    application.processEvents()


def test_dialog_save_accepts_normalized_draft_without_persisting(
    dialog: StudioSettingsDialog, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QDialog, QDialogButtonBox

    home = tmp_path / "no-settings-yet"
    monkeypatch.setenv("MODSIM_PATH", str(home))
    save = dialog.buttons.button(QDialogButtonBox.StandardButton.Save)
    assert save is not None
    dialog.isaacsim_python.setText("  /selected/Isaac Python  ")
    QTimer.singleShot(0, save.click)
    assert dialog.exec() == int(QDialog.DialogCode.Accepted)
    assert dialog.settings() == StudioSettings("/selected/Isaac Python")
    assert not home.exists()


def test_dialog_cancel_keeps_existing_preference_on_disk(
    dialog: StudioSettingsDialog, tmp_path: Path
) -> None:
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QDialog, QDialogButtonBox

    save_studio_settings(StudioSettings("/previous/python"), tmp_path)
    cancel = dialog.buttons.button(QDialogButtonBox.StandardButton.Cancel)
    assert cancel is not None
    dialog.isaacsim_python.setText("/unsaved/python")
    QTimer.singleShot(0, cancel.click)
    assert dialog.exec() == int(QDialog.DialogCode.Rejected)
    assert load_studio_settings(tmp_path) == StudioSettings("/previous/python")


def test_dialog_invalid_text_stays_open_for_correction(dialog: StudioSettingsDialog) -> None:
    from PySide6.QtWidgets import QDialog, QDialogButtonBox

    save = dialog.buttons.button(QDialogButtonBox.StandardButton.Save)
    assert save is not None
    dialog.isaacsim_python.setText("/invalid\npython")
    save.click()
    assert dialog.isVisible() and dialog.result() != int(QDialog.DialogCode.Accepted)
    assert "control characters" in dialog.error_label.text()
    dialog.isaacsim_python.clear()
    assert not dialog.error_label.isVisible()
    save.click()
    assert dialog.result() == int(QDialog.DialogCode.Accepted)
    assert dialog.settings().isaacsim_python is None


def test_dialog_browse_reuses_themed_picker_and_keeps_cancelled_selection(
    dialog: StudioSettingsDialog, monkeypatch: pytest.MonkeyPatch
) -> None:
    calls: list[tuple[str, str]] = []
    choices = iter(("/selected/.venv/bin/python", ""))
    module = ModuleType("modsim_robotics_studio.main_window")

    def choose(_parent: QWidget, caption: str, directory: str) -> str:
        calls.append((caption, directory))
        return next(choices)

    module.__dict__["_select_path"] = choose
    monkeypatch.setitem(sys.modules, module.__name__, module)
    dialog.browse_button.click()
    assert dialog.isaacsim_python.text() == "/selected/.venv/bin/python"
    dialog.browse_button.click()
    assert dialog.isaacsim_python.text() == "/selected/.venv/bin/python"
    assert calls == [
        ("Select default Isaac Sim Python", "/previous/python"),
        ("Select default Isaac Sim Python", "/selected/.venv/bin/python"),
    ]


def test_dialog_large_font_scrolls_while_save_and_cancel_remain_reachable(
    application: QApplication,
) -> None:
    from PySide6.QtGui import QFont
    from PySide6.QtTest import QTest
    from PySide6.QtWidgets import QDialogButtonBox

    from modsim_robotics_studio.appearance import theme_manager
    from modsim_robotics_studio.settings_dialog import StudioSettingsDialog

    original = QFont(application.font())
    font = QFont(original)
    font.setPointSize(18)
    application.setFont(font)
    manager = theme_manager()
    manager._apply()
    dialog = StudioSettingsDialog(StudioSettings())
    try:
        dialog.resize(360, 300)
        dialog.show()
        QTest.qWait(20)
        assert dialog.width() <= 360 and dialog.height() <= 300
        assert dialog.scroll_area.verticalScrollBar().maximum() > 0
        for role in (QDialogButtonBox.StandardButton.Save, QDialogButtonBox.StandardButton.Cancel):
            button = dialog.buttons.button(role)
            assert button is not None and button.isVisible()
            assert button.height() >= button.minimumSizeHint().height()
            assert dialog.rect().contains(button.mapTo(dialog, button.rect().center()))
    finally:
        dialog.close()
        dialog.deleteLater()
        application.processEvents()
        application.setFont(original)
        manager._apply()
