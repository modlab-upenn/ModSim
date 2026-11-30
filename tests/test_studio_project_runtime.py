# pyright: reportPrivateUsage=false
"""Saved run forms and script edits remain explicit, portable project actions."""

from __future__ import annotations

import os
import shutil
import time
from collections.abc import Callable, Iterator
from dataclasses import replace
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QDialog, QInputDialog, QMessageBox

from modsim_robotics.runtime import RuntimeDemo, RuntimeInspectorConfig
from modsim_robotics.units import UnitPreferences
from modsim_robotics_studio import runtime_workspace
from modsim_robotics_studio.project import StudioProject
from modsim_robotics_studio.project_file import StudioProjectFile
from modsim_robotics_studio.project_script_editor import SCRIPT_TEMPLATE, ProjectScriptEditor
from modsim_robotics_studio.unit_preferences import UnitManager

_Configured = tuple[runtime_workspace.RuntimeWorkspace, StudioProjectFile, list[StudioProject]]


def _answer(button: QMessageBox.StandardButton) -> Callable[..., QMessageBox.StandardButton]:
    def respond(*_args: object) -> QMessageBox.StandardButton:
        return button

    return respond


def _run_name(*_args: object) -> tuple[str, bool]:
    return "Alternate run", True


@pytest.fixture(scope="module")
def application() -> QApplication:
    existing = QApplication.instance()
    return existing if isinstance(existing, QApplication) else QApplication([])


@pytest.fixture
def configured(
    application: QApplication, copied_pack: Path, tmp_path: Path
) -> Iterator[_Configured]:
    del application
    opened = [StudioProject.open(copied_pack)]
    project = StudioProjectFile.create(tmp_path / "experiment", "Experiment", copied_pack)
    config = RuntimeInspectorConfig(
        copied_pack,
        demo=RuntimeDemo.DOCK,
        backend="mock",
        module_type="generic_cube",
        view_id=opened[0].pack.manifest.model_views[0].id,
        duration_s=42.0,
        dt_s=0.003,
        real_time_factor=3.0,
        publish_hz=12.0,
        height_m=0.06,
        connector_gap_m=0.007,
        orientation_rad=0.6,
        approach_m_s=0.02,
        undock_at_s=1.2,
        retract_m_s=0.015,
        fixed_connector="front",
        moving_connector="front",
    )
    project = project.save_run("first", config).save()
    units = UnitManager(home=tmp_path / "home", preferences=UnitPreferences(length_unit="mm"))
    workspace = runtime_workspace.RuntimeWorkspace(lambda: opened[0], lambda: True, units=units)
    workspace.configure_project(project)
    yield workspace, project, opened
    workspace.stop_and_wait()
    workspace.deleteLater()


def test_saved_run_restores_all_canonical_values_without_demo_defaults(
    configured: _Configured,
) -> None:
    workspace, project, _opened = configured
    expected = project.load_run("first").to_runtime_config(project.resolve_pack("generic_cube"))
    assert workspace.launch_config() == expected
    assert workspace.saved_run.currentData() == "first"
    assert workspace.duration.value_si() == 42
    assert "mm" in workspace.gap.text()
    assert workspace.gap.value_si() == pytest.approx(0.007)
    assert not workspace.has_unsaved_runtime_changes
    assert workspace._project_file is not None and not workspace._project_file.dirty


def test_project_snapshot_refresh_keeps_unfinished_draft_and_capture_does_not_write(
    configured: _Configured,
) -> None:
    workspace, project, _opened = configured
    run_path = project.root / project.runs["first"]
    before = run_path.read_bytes()
    editor = workspace.duration.lineEdit()
    editor.setText("unfinished")
    editor.textEdited.emit("unfinished")
    workspace.configure_project(project.with_name("Renamed"))
    assert editor.text() == "unfinished"
    assert workspace.has_unsaved_runtime_changes
    with pytest.raises(ValueError):
        workspace.capture_active_run()
    assert run_path.read_bytes() == before
    workspace.duration.setValue(17)
    staged = workspace.capture_active_run()
    assert staged is not None and staged.dirty
    assert staged.load_run("first").settings.duration_s == 17
    assert run_path.read_bytes() == before


def test_cancelled_run_switch_preserves_form_and_does_not_request_another_pack(
    configured: _Configured, monkeypatch: pytest.MonkeyPatch
) -> None:
    workspace, project, _opened = configured
    second = replace(workspace.launch_config(), duration_s=84)
    project = project.save_run("second", second).with_default_run("first").save()
    workspace.configure_project(project)
    workspace.duration.setValue(13)
    requests: list[str] = []
    workspace.pack_requested.connect(requests.append)
    monkeypatch.setattr(QMessageBox, "question", _answer(QMessageBox.StandardButton.Cancel))
    assert not workspace.select_saved_run("second")
    assert workspace.duration.value_si() == 13
    assert workspace.saved_run.currentData() == "first"
    assert workspace.has_unsaved_runtime_changes
    assert not requests


def test_switch_can_stage_old_edits_and_restore_other_pack_without_writing(
    configured: _Configured, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    workspace, project, opened = configured
    other_pack = Path(shutil.copytree(opened[0].loaded.root, tmp_path / "other_cube"))
    second = replace(workspace.launch_config(), pack_path=other_pack, duration_s=84, dt_s=0.005)
    project = (
        project.add_pack(other_pack, ref="other")
        .save_run("second", second, robot_pack="other")
        .with_default_run("first")
        .save()
    )
    workspace.configure_project(project)
    original = (project.root / project.runs["first"]).read_bytes()
    workspace.duration.setValue(13)

    def open_pack(reference: str) -> None:
        opened[0] = StudioProject.open(project.resolve_pack(reference))
        workspace.refresh_project()

    workspace.pack_requested.connect(open_pack)
    monkeypatch.setattr(QMessageBox, "question", _answer(QMessageBox.StandardButton.Save))
    assert workspace.select_saved_run("second")
    assert workspace.launch_config() == second
    assert workspace._project_file is not None
    assert workspace._project_file.load_run("first").settings.duration_s == 13
    assert (project.root / project.runs["first"]).read_bytes() == original


def test_manual_pack_change_clears_saved_run_before_capture(
    configured: _Configured, tmp_path: Path
) -> None:
    workspace, _project, opened = configured
    other_pack = Path(shutil.copytree(opened[0].loaded.root, tmp_path / "another_cube"))
    opened[0] = StudioProject.open(other_pack)
    workspace.refresh_project()
    assert workspace.saved_run.currentData() is None
    assert workspace._selected_run_id is None


def test_explicit_save_and_new_run_persist_only_after_save_button(
    configured: _Configured, monkeypatch: pytest.MonkeyPatch
) -> None:
    workspace, project, _opened = configured
    workspace.duration.setValue(21)
    workspace.save_current_run()
    assert StudioProjectFile.open(project.path).load_run("first").settings.duration_s == 21
    monkeypatch.setattr(QInputDialog, "getText", _run_name)
    workspace.new_run_button.click()
    assert workspace.saved_run.currentData() == "alternate_run"
    assert workspace.saved_run.currentText() == "Alternate run"
    assert "alternate_run" not in StudioProjectFile.open(project.path).runs
    workspace.save_run_button.click()
    assert "alternate_run" in StudioProjectFile.open(project.path).runs


def test_script_editor_checks_syntax_and_never_executes_source(
    application: QApplication, tmp_path: Path
) -> None:
    del application
    project = StudioProjectFile.create(tmp_path / "project", "Scripts")
    marker = tmp_path / "executed"
    editor = ProjectScriptEditor(project.root)
    editor.source.setPlainText(f"from pathlib import Path\nPath({str(marker)!r}).touch()\n")
    editor.save_script()
    assert editor.result() == QDialog.DialogCode.Accepted
    assert editor.saved_path is not None and editor.saved_path.is_file()
    assert not marker.exists()
    assert project.script_paths == (editor.saved_path,)
    editor.close()
    broken = ProjectScriptEditor(project.root, editor.saved_path)
    before = editor.saved_path.read_text()
    broken.source.setPlainText("def broken(:\n")
    broken.save_script()
    assert broken.saved_path is None and broken.error_label.text()
    assert editor.saved_path.read_text() == before
    broken.source.setPlainText("pass\n")
    broken.path_field.setText("../outside.py")
    broken.save_script()
    assert broken.saved_path is None and not (tmp_path / "outside.py").exists()
    broken.close()


def test_script_discovery_restore_and_validation_do_not_execute_source(
    configured: _Configured,
) -> None:
    workspace, project, _opened = configured
    marker = project.root / "executed"
    script = project.root / "scripts" / "custom.py"
    script.write_text(
        f"from pathlib import Path\nPath({str(marker)!r}).touch()\n" + SCRIPT_TEMPLATE
    )
    config = replace(workspace.launch_config(), script_path=script)
    project = project.save_run("custom", config, script=script).save()
    workspace.configure_project(None)
    workspace.configure_project(project)
    assert workspace.execution_mode.currentData() == "script"
    assert workspace.launch_config().script_path == script
    assert not workspace.demo.isEnabled()
    assert not marker.exists()
    report = workspace.validate_runtime()
    assert report is not None and report.valid
    assert not marker.exists()


def test_editor_associates_created_script_with_active_run(
    configured: _Configured, monkeypatch: pytest.MonkeyPatch
) -> None:
    workspace, project, _opened = configured
    script = project.root / "scripts" / "created.py"
    script.write_text(SCRIPT_TEMPLATE)

    class SavedEditor:
        def __init__(self, *_args: object) -> None:
            self.saved_path = script

        def exec(self) -> QDialog.DialogCode:
            return QDialog.DialogCode.Accepted

    monkeypatch.setattr(runtime_workspace, "ProjectScriptEditor", SavedEditor)
    workspace.edit_project_script()
    assert workspace.launch_config().script_path == script
    assert workspace.has_unsaved_runtime_changes
    staged = workspace.capture_active_run()
    assert staged is not None and staged.load_run("first").script == "scripts/created.py"


def test_return_to_standalone_pack_keeps_numeric_form_and_disables_project_mode(
    configured: _Configured,
) -> None:
    workspace, _project, _opened = configured
    workspace.duration.setValue(19)
    workspace.configure_project(None)
    assert workspace.duration.value_si() == 19
    assert workspace.project_controls.isHidden()
    assert workspace.execution_mode.currentData() == "demo"
    assert workspace.launch_config().script_path is None


def test_declined_pack_request_preserves_selected_run_form(
    configured: _Configured, tmp_path: Path
) -> None:
    workspace, project, opened = configured
    other_pack = Path(shutil.copytree(opened[0].loaded.root, tmp_path / "other_cube"))
    config = replace(workspace.launch_config(), pack_path=other_pack, duration_s=84)
    project = (
        project.add_pack(other_pack, ref="other")
        .save_run("second", config, robot_pack="other")
        .with_default_run("first")
        .save()
    )
    workspace.configure_project(project)
    requests: list[str] = []
    workspace.pack_requested.connect(requests.append)
    assert not workspace.select_saved_run("second")
    assert requests == ["other"]
    assert workspace.saved_run.currentData() == "first"
    assert workspace.duration.value_si() == 42


def test_delete_requires_confirmation_and_removes_the_named_document(
    configured: _Configured, monkeypatch: pytest.MonkeyPatch
) -> None:
    workspace, project, _opened = configured
    run_path = project.root / project.runs["first"]
    monkeypatch.setattr(QMessageBox, "question", _answer(QMessageBox.StandardButton.No))
    workspace.delete_run_button.click()
    assert run_path.is_file()
    monkeypatch.setattr(QMessageBox, "question", _answer(QMessageBox.StandardButton.Yes))
    workspace.delete_run_button.click()
    assert not run_path.exists()
    assert not StudioProjectFile.open(project.path).runs


def test_project_script_executes_only_when_runtime_is_started(
    configured: _Configured, application: QApplication
) -> None:
    workspace, project, _opened = configured
    marker = project.root / "started"
    script = project.root / "scripts" / "start.py"
    script.write_text(
        f"from pathlib import Path\nPath({str(marker)!r}).touch()\n" + SCRIPT_TEMPLATE
    )
    config = replace(
        workspace.launch_config(), duration_s=0.012, real_time_factor=100, script_path=script
    )
    project = project.save_run("script", config).save()
    workspace.configure_project(None)
    workspace.configure_project(project)
    assert not marker.exists()
    workspace.start_simulation()
    deadline = time.monotonic() + 5
    while workspace.is_running and time.monotonic() < deadline:
        application.processEvents()
        QTest.qWait(10)
    assert not workspace.is_running
    assert marker.is_file()
    assert workspace.inspector is not None
    assert workspace.inspector.last_error is None
    assert workspace.inspector._latest_frame is not None
    assert workspace.inspector._latest_frame.metrics.module_count_total == 1


@pytest.mark.parametrize(
    "module_type,view_id,fixed,moving",
    [
        (None, None, "front", "rear"),
        ("removed_module", "removed_view", "removed_fixed", "removed_moving"),
    ],
)
def test_project_selector_intent_survives_refresh_and_reopen(
    configured: _Configured,
    module_type: str | None,
    view_id: str | None,
    fixed: str,
    moving: str,
) -> None:
    workspace, project, opened = configured
    expected = replace(
        workspace.launch_config(),
        module_type=module_type,
        view_id=view_id,
        fixed_connector=fixed,
        moving_connector=moving,
    )
    saved = project.save_run("restored", expected).save()
    workspace.configure_project(None)
    workspace.configure_project(saved)
    workspace.refresh_project()
    workspace.refresh_project()
    assert workspace.launch_config() == expected
    assert not workspace.has_unsaved_runtime_changes
    assert (
        StudioProjectFile.open(saved.path).load_run("restored").settings.module_type == module_type
    )
    if module_type is None:
        assert workspace.module_type.currentData() is None
        assert "unavailable" not in workspace.fixed_connector.currentText()
        assert "unavailable" not in workspace.moving_connector.currentText()
    else:
        for field in (
            workspace.module_type,
            workspace.model_view,
            workspace.fixed_connector,
            workspace.moving_connector,
        ):
            assert "unavailable" in field.currentText()
        report = workspace.validate_runtime()
        assert report is not None and not report.valid

    reopened = runtime_workspace.RuntimeWorkspace(
        lambda: opened[0], lambda: True, units=workspace._units
    )
    try:
        reopened.configure_project(StudioProjectFile.open(saved.path))
        reopened.refresh_project()
        assert reopened.launch_config() == expected
        assert not reopened.has_unsaved_runtime_changes
    finally:
        reopened.deleteLater()


def test_ambiguous_project_auto_module_keeps_explicit_connector_ids(
    configured: _Configured,
) -> None:
    workspace, project, opened = configured
    original = opened[0]
    module = original.pack.hardware_catalog.module_types["generic_cube"]
    hardware = original.pack.hardware_catalog.model_copy(
        update={"module_types": {"generic_cube": module, "second_cube": module}}
    )
    pack = original.pack.model_copy(update={"hardware_catalog": hardware})
    opened[0] = replace(original, loaded=replace(original.loaded, pack=pack))
    expected = replace(
        workspace.launch_config(),
        module_type=None,
        view_id=None,
        fixed_connector="front",
        moving_connector="rear",
    )
    saved = project.save_run("ambiguous", expected).save()
    workspace.configure_project(None)
    workspace.configure_project(saved)
    workspace.refresh_project()
    assert workspace.launch_config() == expected
    assert "unavailable" in workspace.fixed_connector.currentText()
    report = workspace.validate_runtime()
    assert report is not None and not report.valid
    assert any("module_type" in issue.message for issue in report.errors)


def test_standalone_pack_refresh_keeps_legacy_selector_fallback(configured: _Configured) -> None:
    workspace, _project, _opened = configured
    workspace.configure_project(None)
    workspace._refreshing = True
    try:
        workspace._set_choice(workspace.module_type, None)
        workspace._set_choice(workspace.model_view, "removed_view")
        workspace._set_choice(workspace.fixed_connector, "removed_fixed")
    finally:
        workspace._refreshing = False
    workspace.refresh_project()
    assert workspace.module_type.currentData() == "generic_cube"
    assert workspace.model_view.currentData() == "module_topology"
    assert workspace.fixed_connector.currentData() is None
