"""Check optional bridge discovery, own C ABI validation, and explicit offline builds."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import ctypes
import hashlib
import os
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path
from threading import Thread
from typing import Any

import pytest

from modsim_robotics.backends.base import BackendError
from modsim_robotics_backend_isaacsim import _native_bridge as bridge


class _Function:
    def __init__(self, operation: Callable[..., object]) -> None:
        self.operation = operation
        self.argtypes: list[object] = []
        self.restype: object = None

    def __call__(self, *arguments: object) -> Any:
        return self.operation(*arguments)


class _Library:
    def __init__(
        self,
        *,
        status: int = 1,
        identity: bytes = bridge._BUILD_ID,
        nonfinite: bool = False,
        joint_type: int = bridge.PHYSX_JOINT_TYPE,
    ) -> None:
        self.calls: list[int] = []
        self.modsim_joint_wrench_build_id = _Function(lambda: identity)
        self.modsim_joint_object_type = _Function(lambda: joint_type)

        def read(object_id: int, output: Any) -> int:
            self.calls.append(object_id)
            for index, value in enumerate((1.0, -2.0, 3.0, 0.4, -0.5, 0.6)):
                output[index] = value
            if nonfinite:
                output[0] = float("nan")
            return status

        self.modsim_read_joint_wrench = _Function(read)


def _load(monkeypatch: pytest.MonkeyPatch, library: _Library) -> bridge.NativeConstraintBridge:
    def open_library(_path: str) -> _Library:
        return library

    monkeypatch.setattr(ctypes, "CDLL", open_library)
    return bridge.NativeConstraintBridge(Path("/explicit/bridge.so"))


def test_discovery_is_read_only_and_never_loads_native_code(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    home = tmp_path / "new-modsim-home"
    monkeypatch.delenv(bridge._BRIDGE_ENV, raising=False)
    monkeypatch.setenv("MODSIM_PATH", str(home))
    monkeypatch.setattr(bridge.platform, "system", lambda: "Linux")
    monkeypatch.setattr(bridge.platform, "machine", lambda: "x86_64")

    def forbidden(_path: str) -> None:
        raise AssertionError("Static discovery must not load a native library")

    monkeypatch.setattr(ctypes, "CDLL", forbidden)
    assert bridge.bridge_path() == (
        home / "native/isaacsim-6.2-physx-110.4.4/linux-x86_64/libmodsim_isaac_joint_wrench.so"
    )
    assert not bridge.bridge_available()
    assert not home.exists()
    selected = tmp_path / "explicit.so"
    selected.write_bytes(b"not loaded during discovery")
    monkeypatch.setenv(bridge._BRIDGE_ENV, str(selected))
    assert bridge.bridge_path() == selected
    assert bridge.bridge_available()
    monkeypatch.setenv(bridge._BRIDGE_ENV, "  ")
    assert not bridge.bridge_available()
    with pytest.raises(ValueError, match="must name a shared library"):
        bridge.bridge_path()


def test_private_bridge_import_does_not_import_sdk_or_compile(tmp_path: Path) -> None:
    environment = os.environ.copy()
    environment["PYTHONPATH"] = str(Path(__file__).resolve().parents[1] / "src")
    environment["MODSIM_PATH"] = str(tmp_path / "untouched-home")
    child = subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys; from modsim_robotics_backend_isaacsim import _native_bridge; "
            "assert not any(name.split('.')[0] in {'isaacsim', 'omni', 'PySide6'} "
            "for name in sys.modules)",
        ],
        env=environment,
        cwd=tmp_path,
        text=True,
        capture_output=True,
        check=False,
        timeout=20,
    )
    assert child.returncode == 0, child.stderr
    assert not (tmp_path / "untouched-home").exists()


def test_own_c_abi_has_typed_arguments_and_returns_raw_six_component_wrench(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    library = _Library()
    loaded = _load(monkeypatch, library)
    wrench = loaded.read_wrench(719)
    assert wrench is not None
    assert wrench[0] == pytest.approx((1.0, -2.0, 3.0))
    assert wrench[1] == pytest.approx((0.4, -0.5, 0.6))
    assert library.calls == [719]
    assert library.modsim_read_joint_wrench.argtypes == [
        ctypes.c_uint64,
        ctypes.POINTER(ctypes.c_float),
    ]
    assert library.modsim_read_joint_wrench.restype is ctypes.c_int


@pytest.mark.parametrize("status", [-1, -2, -3, -4])
def test_unavailable_native_feedback_is_an_error_not_zero_load(
    monkeypatch: pytest.MonkeyPatch, status: int
) -> None:
    loaded = _load(monkeypatch, _Library(status=status))
    with pytest.raises(BackendError, match=f"status {status}"):
        loaded.read_wrench(1)


def test_destroyed_native_joint_is_absent_and_nonfinite_feedback_is_rejected(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    assert _load(monkeypatch, _Library(status=0)).read_wrench(42) is None
    with pytest.raises(BackendError, match="non-finite"):
        _load(monkeypatch, _Library(nonfinite=True)).read_wrench(42)


@pytest.mark.parametrize("identifier", [-1, 2**64, True, 1.5, "7"])
def test_invalid_object_ids_never_reach_native_code(
    monkeypatch: pytest.MonkeyPatch, identifier: Any
) -> None:
    library = _Library()
    loaded = _load(monkeypatch, library)
    with pytest.raises(BackendError, match="unsigned 64-bit integer"):
        loaded.read_wrench(identifier)
    assert not library.calls


def test_read_from_a_worker_is_rejected_before_native_access(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    library = _Library()
    loaded = _load(monkeypatch, library)
    errors: list[Exception] = []

    def read() -> None:
        try:
            loaded.read_wrench(7)
        except Exception as error:
            errors.append(error)

    worker = Thread(target=read)
    worker.start()
    worker.join(timeout=5)
    assert not worker.is_alive()
    assert len(errors) == 1 and isinstance(errors[0], BackendError)
    assert "main thread" in str(errors[0])
    assert not library.calls


def test_incompatible_binary_and_missing_library_have_actionable_errors(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    with pytest.raises(BackendError, match="Incompatible"):
        _load(monkeypatch, _Library(identity=b"another ABI"))
    with pytest.raises(BackendError, match="Incompatible Isaac native joint type"):
        _load(monkeypatch, _Library(joint_type=99))
    with pytest.raises(BackendError, match="Build it explicitly"):
        bridge.load_native_bridge(tmp_path / "missing.so")


def _sdk(tmp_path: Path) -> tuple[Path, Path, Path]:
    kit, omni, physx = (tmp_path / name for name in ("kit", "omni", "physx"))
    for path in (
        kit / "dev/include/carb/Framework.h",
        kit / "libcarb.so",
        omni / "omni/physx/IPhysx.h",
        physx / "PxConstraint.h",
        physx / "extensions/PxJoint.h",
    ):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("SDK fixture", encoding="utf-8")
    return kit, omni, physx


@pytest.mark.parametrize("successful", [True, False])
def test_explicit_offline_build_preserves_existing_binary_on_failure(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, successful: bool
) -> None:
    kit, omni, physx = _sdk(tmp_path)
    output = tmp_path / "cache/bridge.so"
    output.parent.mkdir()
    output.write_bytes(b"previous valid binary")
    commands: list[list[str]] = []
    monkeypatch.setattr(bridge.platform, "system", lambda: "Linux")
    monkeypatch.setattr(bridge, "_IPHYSX_SHA256", hashlib.sha256(b"SDK fixture").hexdigest())

    def compile_source(command: list[str], **_kwargs: object) -> subprocess.CompletedProcess[str]:
        commands.append(command)
        Path(command[command.index("-o") + 1]).write_bytes(b"compiled output")
        return subprocess.CompletedProcess(command, 0 if successful else 1, "", "compiler detail")

    monkeypatch.setattr(subprocess, "run", compile_source)
    if successful:
        assert bridge.build_native_bridge(kit, omni, physx, output=output) == output
        assert output.read_bytes() == b"compiled output"
    else:
        with pytest.raises(BackendError, match="compiler detail"):
            bridge.build_native_bridge(kit, omni, physx, output=output)
        assert output.read_bytes() == b"previous valid binary"
    assert len(commands) == 1
    command = commands[0]
    assert str(omni) in command and str(physx) in command
    assert str(kit / "dev/include") in command
    assert "-lcarb" in command and f"-Wl,-rpath,{kit}" in command
    assert command[0] == "c++"
    assert not tuple(output.parent.glob("*.tmp"))


def test_missing_sdk_fails_before_creating_cache_or_invoking_compiler(tmp_path: Path) -> None:
    output = tmp_path / "uncreated/bridge.so"
    with pytest.raises(BackendError, match="Missing matching native SDK dependency"):
        bridge.build_native_bridge(
            tmp_path / "kit", tmp_path / "omni", tmp_path / "physx", output=output
        )
    assert not output.parent.exists()


def test_different_omni_interface_headers_are_refused_before_compilation(tmp_path: Path) -> None:
    kit, omni, physx = _sdk(tmp_path)
    output = tmp_path / "uncreated/bridge.so"
    with pytest.raises(BackendError, match=r"does not match the exact Omni PhysX 110\.4\.4"):
        bridge.build_native_bridge(kit, omni, physx, output=output)
    assert not output.parent.exists()
