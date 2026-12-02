"""Load an optional native joint-wrench bridge, or explicitly build it offline.

The universal ModSim wheel ships C++ source, never a platform shared library.
Run this module explicitly with --kit-root, --omni-include, and --physx-include
pointing at the matching Isaac Sim 6.2 / Omni PhysX 110.4.4 / PhysX 5.9.2 SDKs.
The build writes only its selected output/cache; importing this module neither
loads native libraries nor invokes a compiler or downloads dependencies.

The bridge is a global backend component, independent of Studio projects. Its
cache follows MODSIM_PATH, MODSIM_HOME, or ~/.modsim. A custom --home build output
does not change a running Studio process's backend home; select that alternate
library explicitly with MODSIM_ISAACSIM_NATIVE_BRIDGE.
"""

from __future__ import annotations

import argparse
import ctypes
import hashlib
import math
import os
import platform
import subprocess
import threading
from pathlib import Path
from typing import cast

from modsim_robotics.backends.base import BackendError
from modsim_robotics.core.transforms import Vec3

_BRIDGE_ENV = "MODSIM_ISAACSIM_NATIVE_BRIDGE"
_BUILD_ID = b"modsim-joint-wrench-1;isaacsim-6.2;omni-physx-110.4.4;physx-5.9.2"
_LIBRARY_NAME = "libmodsim_isaac_joint_wrench.so"
_IPHYSX_SHA256 = "8db0fcb5e360aeee4692a5af5be2b73f6e58d8a917bf5d11324536aab68726c2"
PHYSX_JOINT_TYPE = 6
"""ePTJoint from the pinned Omni PhysX 110.4.4 header, checked by the native bridge."""


def bridge_path(home: str | Path | None = None) -> Path:
    """Resolve the configured library or versioned local cache without writes.

    Args:
        home: Selected ModSim home, or None for MODSIM_PATH, MODSIM_HOME, ~/.modsim.
            MODSIM_ISAACSIM_NATIVE_BRIDGE takes precedence over the home cache.

    Returns:
        Absolute library path. Its existence or binary compatibility is not checked.

    Raises:
        ValueError: A configured environment override is empty.
    """
    override = os.environ.get(_BRIDGE_ENV)
    if override is not None:
        if not override.strip():
            raise ValueError(f"{_BRIDGE_ENV} must name a shared library")
        return Path(override.strip()).expanduser().absolute()
    if home is None:
        for variable in ("MODSIM_PATH", "MODSIM_HOME"):
            selected = os.environ.get(variable)
            if selected is not None:
                if not selected.strip():
                    raise ValueError(f"{variable} must name a directory")
                home = selected
                break
        else:
            home = Path.home() / ".modsim"
    target = f"{platform.system().lower()}-{platform.machine().lower()}"
    return (
        Path(home).expanduser().resolve(strict=False)
        / "native"
        / "isaacsim-6.2-physx-110.4.4"
        / target
        / _LIBRARY_NAME
    )


def bridge_available(home: str | Path | None = None) -> bool:
    """Check local bridge discovery without loading native code or creating files.

    Args:
        home: Selected ModSim home, or None for normal home/environment resolution.

    Returns:
        Whether the configured bridge path is a file. ABI compatibility is verified
        only when the owning Isaac process explicitly loads it.
    """
    try:
        return bridge_path(home).is_file()
    except (OSError, ValueError, RuntimeError):
        return False


class NativeConstraintBridge:
    """Read raw solver wrenches by live native joint ID after physics fetch.

    Args:
        path: Explicit compiled bridge library, compatible with the owning Kit process.

    Raises:
        BackendError: The library is missing, cannot load, or has an incompatible ABI.
    """

    def __init__(self, path: Path) -> None:
        try:
            self._library = ctypes.CDLL(str(path))
            identity = self._library.modsim_joint_wrench_build_id
            identity.argtypes = []
            identity.restype = ctypes.c_char_p
            if identity() != _BUILD_ID:
                raise BackendError(f"Incompatible Isaac native bridge: {path}")
            object_type = self._library.modsim_joint_object_type
            object_type.argtypes = []
            object_type.restype = ctypes.c_int
            if object_type() != PHYSX_JOINT_TYPE:
                raise BackendError(f"Incompatible Isaac native joint type: {path}")
            self._read = self._library.modsim_read_joint_wrench
            self._read.argtypes = [ctypes.c_uint64, ctypes.POINTER(ctypes.c_float)]
            self._read.restype = ctypes.c_int
        except (OSError, AttributeError) as error:
            raise BackendError(f"Could not load Isaac native bridge {path}: {error}") from error

    def read_wrench(self, object_id: int) -> tuple[Vec3, Vec3] | None:
        """Read the most recent raw PhysX force and torque without retaining a pointer.

        Call on the application's owning thread, between completed solver steps.
        The ID must come from an ePTJoint creation callback for a still-live joint,
        and be discarded only on the corresponding matching destruction callback.
        The adapter owns conversion of the SDK's sign and moment reference point
        into ModSim's constraint-wrench contract; this function does not infer it.

        Args:
            object_id: Native joint ObjectId from the owning IPhysx creation callback.

        Returns:
            SDK force in N and torque in N m, or None when no constraint exists.

        Raises:
            BackendError: The ID is invalid, the owning interface is unavailable,
                or native feedback is not finite.
        """
        if type(object_id) is not int or not 0 <= object_id < 2**64:
            raise BackendError("Native joint ID must be an unsigned 64-bit integer")
        if threading.current_thread() is not threading.main_thread():
            raise BackendError(
                "Read Isaac constraint feedback on the owning application main thread"
            )
        values = (ctypes.c_float * 6)()
        status = self._read(object_id, values)
        if status == 0:
            return None
        if status != 1:
            raise BackendError(f"Isaac native constraint feedback failed (status {status})")
        result = tuple(float(value) for value in values)
        if not all(math.isfinite(value) for value in result):
            raise BackendError("Isaac native constraint feedback contains a non-finite value")
        return cast("Vec3", result[:3]), cast("Vec3", result[3:])


def load_native_bridge(
    path: str | Path | None = None, *, home: str | Path | None = None
) -> NativeConstraintBridge:
    """Load the optional bridge only inside its owning initialized Isaac process.

    Args:
        path: Explicit library; None uses environment or versioned home cache.
        home: Selected ModSim home used only when path and environment are absent.

    Returns:
        Bridge bound to this process's matching Carbonite and PhysX runtime.

    Raises:
        BackendError: The optional library is absent, unloadable, or incompatible.
        ValueError: An empty environment override names no library.
    """
    selected = Path(path).expanduser().absolute() if path is not None else bridge_path(home)
    if not selected.is_file():
        raise BackendError(
            f"Isaac constraint feedback requires the optional native bridge at {selected}. "
            "Build it explicitly with python -m modsim_robotics_backend_isaacsim._native_bridge "
            "using the matching native SDK headers, or configure " + _BRIDGE_ENV + "."
        )
    return NativeConstraintBridge(selected)


def build_native_bridge(
    kit_root: Path,
    omni_include: Path,
    physx_include: Path,
    *,
    output: Path | None = None,
    home: str | Path | None = None,
    compiler: str = "c++",
) -> Path:
    """Explicitly compile the private bridge from matching local SDK headers.

    No SDK is downloaded and no Isaac application is started. The universal wheel
    remains source-only; the shared library is local to the target runtime/cache.
    Currently this developer build supports Linux with GCC or Clang.

    Args:
        kit_root: Owning Isaac kit directory with dev/include and libcarb.so.
        omni_include: Exact Omni PhysX 110.4.4 include directory with IPhysx.h.
        physx_include: Exact PhysX 5.9.2 include directory with PxConstraint.h.
        output: Shared-library destination, or None for environment/home cache path.
        home: Selected ModSim home when output is None and no environment override exists.
        compiler: C++ compiler executable. It is invoked without a shell.

    Returns:
        Absolute shared-library path after a successful explicit build.

    Raises:
        BackendError: The platform/SDK is unsuitable or compilation fails.
        OSError: The compiler cannot launch or output storage cannot be prepared.
    """
    if platform.system() != "Linux":
        raise BackendError("The Isaac native bridge developer build currently requires Linux")
    kit_root, omni_include, physx_include = (
        path.expanduser().resolve() for path in (kit_root, omni_include, physx_include)
    )
    required = (
        kit_root / "dev/include/carb/Framework.h",
        kit_root / "libcarb.so",
        omni_include / "omni/physx/IPhysx.h",
        physx_include / "PxConstraint.h",
        physx_include / "extensions/PxJoint.h",
    )
    for path in required:
        if not path.is_file():
            raise BackendError(f"Missing matching native SDK dependency: {path}")
    interface_header = omni_include / "omni/physx/IPhysx.h"
    if hashlib.sha256(interface_header.read_bytes()).hexdigest() != _IPHYSX_SHA256:
        raise BackendError("IPhysx.h does not match the exact Omni PhysX 110.4.4 SDK")
    destination = output.expanduser().absolute() if output is not None else bridge_path(home)
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = destination.with_name(destination.name + f".{os.getpid()}.tmp")
    command = [
        compiler,
        "-std=c++17",
        "-O2",
        "-DNDEBUG",
        "-fPIC",
        "-shared",
        "-fvisibility=hidden",
        "-I",
        str(kit_root / "dev/include"),
        "-I",
        str(omni_include),
        "-I",
        str(physx_include),
        str(Path(__file__).with_name("_native_joint_wrench.cpp")),
        "-L",
        str(kit_root),
        "-lcarb",
        f"-Wl,-rpath,{kit_root}",
        "-o",
        str(temporary),
    ]
    try:
        completed = subprocess.run(command, text=True, capture_output=True, check=False)
        if completed.returncode != 0:
            raise BackendError(
                "Native Isaac bridge compilation failed:\n" + completed.stderr[-12000:]
            )
        temporary.replace(destination)
    finally:
        temporary.unlink(missing_ok=True)
    return destination


def _main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kit-root", required=True, type=Path)
    parser.add_argument("--omni-include", required=True, type=Path)
    parser.add_argument("--physx-include", required=True, type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--home", type=Path)
    parser.add_argument("--compiler", default="c++")
    args = parser.parse_args()
    print(
        build_native_bridge(
            args.kit_root,
            args.omni_include,
            args.physx_include,
            output=args.output,
            home=args.home,
            compiler=args.compiler,
        )
    )


if __name__ == "__main__":
    _main()
