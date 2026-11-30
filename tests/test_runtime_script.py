"""Project scripts execute only at Start inside the selected runtime owner."""

from __future__ import annotations

import json
import sys
from dataclasses import replace
from pathlib import Path

import pytest

from modsim_robotics.backends.base import BackendCapabilities, BackendHandleRegistry
from modsim_robotics.backends.mock import MockBackendAdapter
from modsim_robotics.core.scene import SceneSpec, WorldSettings
from modsim_robotics.robot_packs import RobotPack, RobotPackLoader
from modsim_robotics.runtime import RuntimeDemo, RuntimeInspectorConfig, RuntimeInspectorRunner
from modsim_robotics.runtime.inspection_protocol import (
    RuntimeInitialize,
    decode_runtime_message,
    encode_runtime_message,
)
from modsim_robotics.runtime.inspector_runner import (
    RuntimeInspectorSetupError,
    validate_runtime_inspector_config,
)
from modsim_robotics.runtime.script_scenario import RuntimeScriptError
from modsim_robotics_studio.runtime_launch import validate_runtime_launch

_SOURCE = """from dataclasses import dataclass
from modsim_robotics.core.scene import SceneSpec, ConnectionBudget
from modsim_robotics.runtime.reconfiguration import ReconfigurationPhase, ReconfigurationStatus

def build_scene(pack, config):
    module_type = next(iter(pack.hardware_catalog.module_types))
    scene = SceneSpec.grid(module_type, 3, spacing_m=0.2)
    return scene.with_connection_budget(ConnectionBudget(fixed=2))

@dataclass
class Scenario:
    session: object
    config: object
    label: str = "first"

    @property
    def status(self):
        return ReconfigurationStatus(ReconfigurationPhase.APPROACHING, self.session.world.time_s,
                                     "custom", self.label, None, 0, "Script running")

    def step(self):
        return self.session.step(self.config.dt_s)

def build_scenario(session, config):
    return Scenario(session, config)
"""


def _write_script(path: Path, source: str = _SOURCE) -> Path:
    path.write_text(source)
    return path


def _config(pack: Path, script: Path, **settings: object) -> RuntimeInspectorConfig:
    return replace(
        RuntimeInspectorConfig(pack_path=pack, backend="mock", script_path=script), **settings
    )


class _RecordingAdapter(MockBackendAdapter):
    def __init__(self, name: str = "mock") -> None:
        super().__init__()
        self.name = name
        self.scene: SceneSpec | None = None
        self.shutdown_count = 0

    def capabilities(self) -> BackendCapabilities:
        return replace(
            super().capabilities(),
            name=self.name,
            supports_gravity=True,
            supports_ground_plane=True,
        )

    def load(
        self, pack: RobotPack, scene: SceneSpec, *, root: Path | None = None
    ) -> BackendHandleRegistry:
        self.scene = scene
        return super().load(pack, scene, root=root)

    def shutdown(self) -> None:
        self.shutdown_count += 1
        super().shutdown()


def test_preflight_never_imports_script_and_ignores_fallback_demo(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    marker = tmp_path / "executed"
    script = _write_script(
        tmp_path / "custom.py",
        f"from pathlib import Path\nPath({str(marker)!r}).touch()\n"
        "raise RuntimeError('only Start imports')\n",
    )
    config = _config(example_pack_dir, script, demo=RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT)
    validate_runtime_inspector_config(config)
    report = validate_runtime_launch(RobotPackLoader().load(example_pack_dir), config)
    assert report.valid, report.issues
    assert not marker.exists()
    with pytest.raises(RuntimeScriptError, match=r"custom.py.*import failed.*only Start"):
        RuntimeInspectorRunner.create(config)
    assert marker.exists()


@pytest.mark.parametrize("name", ["missing.py", "not_python.txt", "directory.py"])
def test_script_preflight_reports_invalid_local_source(
    tmp_path: Path, example_pack_dir: Path, name: str
) -> None:
    path = tmp_path / name
    if name == "directory.py":
        path.mkdir()
    elif name.endswith(".txt"):
        path.touch()
    with pytest.raises(RuntimeInspectorSetupError, match=r"existing local \.py file"):
        validate_runtime_inspector_config(_config(example_pack_dir, path))


def test_script_preflight_keeps_numeric_world_and_viewer_requirements(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    script = _write_script(tmp_path / "custom.py")
    with pytest.raises(RuntimeInspectorSetupError, match="dt_s must"):
        validate_runtime_inspector_config(_config(example_pack_dir, script, dt_s=0.0))
    with pytest.raises(RuntimeInspectorSetupError, match="does not simulate gravity"):
        validate_runtime_inspector_config(_config(example_pack_dir, script, gravity=True))
    report = validate_runtime_launch(
        RobotPackLoader().load(example_pack_dir),
        _config(example_pack_dir, script, viewer_enabled=True),
    )
    assert not report.valid
    assert any(issue.code == "runtime.viewer" for issue in report.errors)


def test_script_scene_steps_one_injected_session_and_transports_frames(
    tmp_path: Path, example_pack_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import modsim_robotics.runtime.inspector_runner as runner_module

    source = _SOURCE.replace(
        "SceneSpec, ConnectionBudget", "SceneSpec, ConnectionBudget, WorldSettings"
    )
    source = source.replace(
        "return scene.with_connection_budget(ConnectionBudget(fixed=2))",
        "return scene.with_connection_budget(ConnectionBudget(fixed=2)).with_world("
        "WorldSettings(gravity_m_s2=(0.0, 0.0, 0.0), ground=False, "
        "timestep_s=0.1, ground_height_m=0.25))",
    )
    script = _write_script(tmp_path / "custom.py", source)
    adapter = _RecordingAdapter("isaacsim")

    def forbidden_factory(*_args: object, **_kwargs: object) -> None:
        pytest.fail("The injected owner must not construct another backend")

    monkeypatch.setattr(runner_module, "create_backend", forbidden_factory)
    config = _config(
        example_pack_dir,
        script,
        backend="isaacsim",
        gravity=True,
        ground=True,
        dt_s=0.01,
        demo=RuntimeDemo.MBLOCKS_ONLINE_LATTICE,
    )
    runner = RuntimeInspectorRunner.create(config, backend_adapter=adapter)
    try:
        assert runner.session.adapter is adapter
        assert len(runner.session.world.modules) == 3
        assert adapter.scene is not None
        assert adapter.scene.world == WorldSettings(
            gravity_m_s2=(0.0, 0.0, -9.81), ground=True, timestep_s=0.01, ground_height_m=0.25
        )
        assert adapter.scene.connection_budget.fixed == 2
        assert adapter.scene.connection_budget.hinge is None
        runner.step()
        frame = runner.frame()
        assert frame.view.source.world_time_s == pytest.approx(0.01)
        assert frame.scenario is not None and frame.scenario.plan_id == "custom"
        assert runner.fixed_connector is runner.moving_connector is None
    finally:
        runner.shutdown()
        runner.shutdown()
    assert adapter.shutdown_count == 1


@pytest.mark.parametrize(
    "source, message",
    [
        ("value = 1\n", "must define build_scene"),
        (
            _SOURCE.replace(
                "return scene.with_connection_budget(ConnectionBudget(fixed=2))",
                "return None",
            ),
            "nonempty SceneSpec",
        ),
        (
            _SOURCE.replace(
                "return Scenario(session, config)", "raise RuntimeError('bad builder')"
            ),
            "build_scenario failed.*bad builder",
        ),
        (
            _SOURCE.replace("return Scenario(session, config)", "return object()"),
            "ReconfigurationStatus status",
        ),
        (
            _SOURCE.replace(
                "from dataclasses import dataclass",
                "from dataclasses import dataclass\nfrom types import SimpleNamespace",
            ).replace(
                "return Scenario(session, config)",
                "return SimpleNamespace(status=Scenario(session, config).status, "
                "step=lambda: (), session=object())",
            ),
            "supplied RuntimeSession",
        ),
    ],
    ids=["missing-builders", "invalid-scene", "builder-error", "invalid-status", "wrong-session"],
)
def test_script_setup_errors_name_source_and_cleanup_loaded_backend(
    tmp_path: Path, example_pack_dir: Path, source: str, message: str
) -> None:
    script = _write_script(tmp_path / "broken.py", source)
    adapter = _RecordingAdapter()
    before = {name for name in sys.modules if name.startswith("_modsim_runtime_script_")}
    with pytest.raises(RuntimeScriptError, match=f"broken.py.*{message}"):
        RuntimeInspectorRunner.create(_config(example_pack_dir, script), backend_adapter=adapter)
    assert adapter.shutdown_count == int(adapter.scene is not None)
    assert before == {name for name in sys.modules if name.startswith("_modsim_runtime_script_")}


def test_script_is_reloaded_on_explicit_start_even_for_same_size_edits(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    script = _write_script(tmp_path / "editable.py")
    for label in ("first", "other"):
        _write_script(script, _SOURCE.replace('"first"', repr(label)))
        runner = RuntimeInspectorRunner.create(_config(example_pack_dir, script))
        try:
            assert runner.scenario.status.plan_name == label
        finally:
            runner.shutdown()


def test_script_step_error_identifies_source_and_preserves_explicit_cleanup(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    source = _SOURCE.replace(
        "return self.session.step(self.config.dt_s)", "raise RuntimeError('step broke')"
    )
    script = _write_script(tmp_path / "step_error.py", source)
    adapter = _RecordingAdapter()
    runner = RuntimeInspectorRunner.create(
        _config(example_pack_dir, script), backend_adapter=adapter
    )
    try:
        with pytest.raises(RuntimeScriptError, match=r"step_error.py.*step failed.*step broke"):
            runner.step()
    finally:
        runner.shutdown()
    assert adapter.shutdown_count == 1


def test_protocol_v4_script_path_is_optional_and_preserves_legacy_initialize_shape(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    config = RuntimeInspectorConfig(pack_path=example_pack_dir, backend="mock")
    legacy = encode_runtime_message(RuntimeInitialize(config=config))
    document = json.loads(legacy.split(b" ", 1)[1])
    assert "script_path" not in document["config"]
    decoded = decode_runtime_message(legacy)
    assert isinstance(decoded, RuntimeInitialize) and decoded.config.script_path is None
    selected = replace(config, script_path=tmp_path / "custom.py")
    decoded = decode_runtime_message(encode_runtime_message(RuntimeInitialize(config=selected)))
    assert isinstance(decoded, RuntimeInitialize) and decoded.config == selected


def test_script_mode_does_not_require_a_builtin_module_selection(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    script = _write_script(tmp_path / "custom.py")
    config = _config(example_pack_dir, script, module_type="unused_builtin_choice")
    report = validate_runtime_launch(RobotPackLoader().load(example_pack_dir), config)
    assert report.valid
    runner = RuntimeInspectorRunner.create(config)
    try:
        assert runner.module_type == "generic_cube"
    finally:
        runner.shutdown()


def test_script_protocol_rejects_an_invalid_step_result_with_its_source_path(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    script = _write_script(
        tmp_path / "bad_result.py",
        _SOURCE.replace("return self.session.step(self.config.dt_s)", "return None"),
    )
    runner = RuntimeInspectorRunner.create(_config(example_pack_dir, script))
    try:
        with pytest.raises(RuntimeScriptError, match=r"bad_result.py.*tuple of canonical Event"):
            runner.step()
    finally:
        runner.shutdown()


def test_script_status_failure_reports_source_at_frame_and_completion_boundaries(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    source = _SOURCE.replace(
        "    def status(self):\n",
        "    def status(self):\n"
        "        if self.session.world.time_s > 0.0:\n"
        "            raise RuntimeError('status broke')\n",
    )
    script = _write_script(tmp_path / "bad_status.py", source)
    runner = RuntimeInspectorRunner.create(_config(example_pack_dir, script))
    try:
        runner.step()
        with pytest.raises(RuntimeScriptError, match=r"bad_status.py.*frame failed.*status broke"):
            runner.frame()
        with pytest.raises(RuntimeScriptError, match=r"bad_status.py.*status failed.*status broke"):
            _ = runner.execution_finished
    finally:
        runner.shutdown()
