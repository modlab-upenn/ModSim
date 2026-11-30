"""Project targets reach Studio without loading scripts or a simulator."""

from __future__ import annotations

import sys
from pathlib import Path
from types import ModuleType

import pytest
from typer.testing import CliRunner

from modsim_robotics.cli import app
from modsim_robotics.user_data import UserDataError, resolve_studio_target
from modsim_robotics_studio import launcher
from modsim_robotics_studio.project_file import StudioProjectFile


@pytest.mark.parametrize("use_directory", [False, True])
@pytest.mark.parametrize("named", [False, True])
@pytest.mark.parametrize("standalone", [False, True])
def test_project_targets_bypass_missing_library_without_executing_scripts(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    use_directory: bool,
    named: bool,
    standalone: bool,
) -> None:
    project = StudioProjectFile.create(tmp_path / "robot experiment", "Robot experiment")
    marker = project.root / "executed"
    (project.root / "scripts" / "simulation.py").write_text(
        f"from pathlib import Path\nPath({str(marker)!r}).touch()\n"
    )
    home = tmp_path / "absent-home"
    monkeypatch.setenv("MODSIM_PATH", str(home))
    target = project.root if use_directory else project.path
    received: list[Path | None] = []
    application = ModuleType("modsim_robotics_studio.app")

    def main(initial_path: Path | None, *, home: Path | None = None) -> int:
        received.append(initial_path)
        return 0

    application.__dict__["main"] = main
    monkeypatch.setitem(sys.modules, application.__name__, application)
    arguments = [*(["--project"] if named else []), str(target)]
    if standalone:
        monkeypatch.setattr(sys, "argv", ["modsim-robotics-studio", *arguments])
        with pytest.raises(SystemExit) as result:
            launcher.cli()
        assert result.value.code == 0
    else:
        result = CliRunner().invoke(app, ["studio", *arguments])
        assert result.exit_code == 0, result.output
    assert received == [project.path]
    assert resolve_studio_target(target) == project.path
    assert not home.exists()
    assert not marker.exists()


@pytest.mark.parametrize(
    "arguments",
    [
        ["some_pack", "--project", "my_project"],
        ["--pack", "some_pack", "--project", "my_project"],
    ],
)
def test_project_and_pack_arguments_are_mutually_exclusive(arguments: list[str]) -> None:
    result = CliRunner().invoke(app, ["studio", *arguments])
    assert result.exit_code == 2
    assert "not both" in result.stderr


@pytest.mark.parametrize("standalone", [False, True])
@pytest.mark.parametrize("option", [None, "--pack", "--project"])
@pytest.mark.parametrize("target", ["id", "versioned_id", "pack_directory", "pack_manifest"])
def test_robot_pack_targets_require_a_project_without_starting_the_gui_or_reading_home(
    tmp_path: Path,
    example_pack_dir: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    standalone: bool,
    option: str | None,
    target: str,
) -> None:
    selection = {
        "id": "generic_cube",
        "versioned_id": "generic_cube@0.1.0",
        "pack_directory": str(example_pack_dir),
        "pack_manifest": str(example_pack_dir / "robot_pack.yaml"),
    }[target]
    home = tmp_path / "home"
    home.mkdir()
    preferences = home / "config.toml"
    contents = b"deliberately invalid TOML; Studio target validation must not read this"
    preferences.write_bytes(contents)
    monkeypatch.setenv("MODSIM_PATH", str(home))
    monkeypatch.setitem(sys.modules, "modsim_robotics_studio.app", None)
    arguments = [*([option] if option is not None else []), selection]
    if standalone:
        monkeypatch.setattr(sys, "argv", ["modsim-robotics-studio", *arguments])
        with pytest.raises(SystemExit) as result:
            launcher.cli()
        assert result.value.code == 2
        message = capsys.readouterr().err
    else:
        result = CliRunner().invoke(app, ["studio", *arguments])
        assert result.exit_code in (1, 2)
        message = result.stderr
    assert "requires a" in message and "project" in message
    assert "import or choose" in message
    assert "--project PATH" in message
    assert "dependencies" not in message
    assert preferences.read_bytes() == contents
    assert list(home.iterdir()) == [preferences]


@pytest.mark.parametrize("directory", [False, True])
def test_missing_project_target_is_rejected_before_gui_startup(
    tmp_path: Path, directory: bool
) -> None:
    target = tmp_path / "missing-project"
    if not directory:
        target /= "project.modsim.yaml"
    with pytest.raises(UserDataError, match="not an existing"):
        resolve_studio_target(target, home=tmp_path / "missing-home")
    assert not target.exists()
    assert not (tmp_path / "missing-home").exists()


def test_legacy_pack_option_does_not_reinterpret_a_saved_project(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    project = StudioProjectFile.create(tmp_path / "experiment", "Experiment")
    monkeypatch.setitem(sys.modules, "modsim_robotics_studio.app", None)
    result = CliRunner().invoke(app, ["studio", "--pack", str(project.path)])
    assert result.exit_code == 2
    assert "Use --project PATH" in result.stderr


def test_studio_help_advertises_projects_without_the_legacy_pack_option() -> None:
    result = CliRunner().invoke(app, ["studio", "--help"])
    assert result.exit_code == 0
    assert "PROJECT" in result.stdout
    assert "--project" in result.stdout
    assert "--pack" not in result.stdout
