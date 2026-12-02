"""Tests for named backend selection."""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import pytest

from modsim_robotics.backends.base import BackendAdapter, BackendCapabilities, BackendError
from modsim_robotics.backends.mock import MockBackendAdapter
from modsim_robotics.backends.registry import (
    BACKEND_ENV_VAR,
    DEFAULT_BACKEND,
    BackendEntry,
    BackendUnavailableError,
    UnknownBackendError,
    available_backends,
    backend_capabilities,
    backend_entry,
    create_backend,
    describe_backends,
    installed_backends,
    register_backend,
    resolve_backend_name,
)


def test_builtin_backends_are_registered() -> None:
    assert "mock" in available_backends()
    assert "mujoco" in available_backends()
    assert "isaacsim" in available_backends()


def test_the_mock_backend_is_always_installed() -> None:
    assert "mock" in installed_backends()


def test_create_backend_defaults_to_the_mock(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv(BACKEND_ENV_VAR, raising=False)
    adapter = create_backend()

    assert isinstance(adapter, MockBackendAdapter)
    assert isinstance(adapter, BackendAdapter)
    assert adapter.capabilities().name == DEFAULT_BACKEND


def test_the_environment_variable_selects_a_backend(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv(BACKEND_ENV_VAR, "mock")
    assert resolve_backend_name() == "mock"

    monkeypatch.setenv(BACKEND_ENV_VAR, "mujoco")
    assert resolve_backend_name() == "mujoco"


def test_an_explicit_name_beats_the_environment(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv(BACKEND_ENV_VAR, "mujoco")
    assert resolve_backend_name("mock") == "mock"


def test_a_blank_environment_value_falls_back_to_the_default(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setenv(BACKEND_ENV_VAR, "   ")
    assert resolve_backend_name() == DEFAULT_BACKEND


def test_unknown_backends_list_what_is_available() -> None:
    with pytest.raises(UnknownBackendError, match="available: isaacsim, mock, mujoco"):
        create_backend("not_a_backend")


def test_rejected_options_name_the_backend() -> None:
    with pytest.raises(BackendError, match="backend 'mock' rejected the supplied options"):
        create_backend("mock", gravity=(0.0, 0.0, 0.0))


def test_a_missing_dependency_reports_an_install_hint() -> None:
    def fail() -> None:
        raise ImportError("no module named 'pretend_engine'")

    register_backend(
        BackendEntry(
            name="pretend",
            summary="Test-only backend.",
            loader=fail,  # pyright: ignore[reportArgumentType]
            install_hint="Install with: pip install pretend",
        ),
        replace=True,
    )
    try:
        entry = backend_entry("pretend")
        assert not entry.installed
        with pytest.raises(BackendUnavailableError, match="pip install pretend"):
            create_backend("pretend")
    finally:
        register_backend(
            BackendEntry(name="pretend", summary="", loader=fail),  # pyright: ignore[reportArgumentType]
            replace=True,
        )


def test_registering_a_duplicate_name_requires_replace() -> None:
    with pytest.raises(BackendError, match="already registered"):
        register_backend(
            BackendEntry(name="mock", summary="duplicate", loader=lambda: MockBackendAdapter)
        )


def test_describe_backends_reports_name_installed_and_summary() -> None:
    described = {name: (installed, summary) for name, installed, summary in describe_backends()}

    assert described["mock"][0] is True
    assert "Kinematic" in described["mock"][1]
    assert described["isaacsim"][0] is True
    assert "dedicated Isaac Python" in described["isaacsim"][1]


def test_isaac_entry_and_inert_construction_do_not_import_nvidia_or_desktop() -> None:
    environment = os.environ.copy()
    environment["PYTHONPATH"] = str(Path(__file__).resolve().parents[1] / "src")
    source = """
import sys
from modsim_robotics.backends.registry import backend_entry, create_backend
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication
assert backend_entry('isaacsim').installed
adapter = create_backend('isaacsim', application=IsaacSimApplication())
assert adapter.capabilities().name == 'isaacsim'
assert not any(name.split('.')[0] in {'isaacsim','omni','pxr','PySide6','mujoco',
                                     'modsim_robotics_studio'} for name in sys.modules)
"""
    child = subprocess.run(
        [sys.executable, "-c", source],
        env=environment,
        capture_output=True,
        text=True,
        timeout=15,
        check=False,
    )
    assert child.returncode == 0, child.stderr


def test_isaac_registry_construction_requires_an_explicit_host_application() -> None:
    with pytest.raises(BackendError, match=r"required.*application"):
        create_backend("isaacsim")


def test_lazy_capabilities_metadata_takes_precedence_and_rechecks_local_availability(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from modsim_robotics.backends import registry

    monkeypatch.setattr(
        registry, "_REGISTRY", {name: backend_entry(name) for name in available_backends()}
    )
    available = False
    queries: list[bool] = []

    def forbidden_loader() -> None:
        raise AssertionError("Metadata discovery must not import or construct an adapter")

    def capabilities() -> BackendCapabilities:
        queries.append(available)
        return BackendCapabilities(
            name="optional-feedback",
            supports_constraint_forces=available,
            supports_constraint_torques=available,
        )

    register_backend(
        BackendEntry(
            name="optional-feedback",
            summary="Test-only optional native component.",
            loader=forbidden_loader,  # pyright: ignore[reportArgumentType]
            capabilities=BackendCapabilities(name="stale-declaration"),
            capabilities_loader=capabilities,
        )
    )
    for available in (False, True, False):
        reported = backend_capabilities("optional-feedback")
        assert reported.name == "optional-feedback"
        assert reported.supports_constraint_forces is available
        assert reported.supports_constraint_torques is available
    assert queries == [False, True, False]


@pytest.mark.parametrize("available", [False, True])
def test_isaac_metadata_tracks_optional_bridge_without_importing_an_engine_or_factory(
    monkeypatch: pytest.MonkeyPatch, available: bool
) -> None:
    from modsim_robotics_backend_isaacsim import _native_bridge
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
    from modsim_robotics_backend_isaacsim.application import IsaacSimApplication

    def forbidden_factory(_entry: BackendEntry) -> None:
        raise AssertionError("Isaac metadata must not construct an adapter")

    monkeypatch.setattr(BackendEntry, "factory", forbidden_factory)
    monkeypatch.setattr(_native_bridge, "bridge_available", lambda: available)
    reported = backend_capabilities("isaacsim")
    assert reported.supports_constraint_forces is available
    assert reported.supports_constraint_torques is available
    assert reported == IsaacSimBackendAdapter(IsaacSimApplication()).capabilities()
