"""Isaac Sim backend foundations, isolated from core and desktop imports.

Importing this package does not import NVIDIA modules or start Kit. Application
ownership and process launch are exposed here. The adapter submodule loads
URDF Robot Packs, steps CPU PhysX, and confirms fixed docking joints inside
that host. Studio's registered Isaac backend uses the dedicated runtime host
and the same Inspector protocol as the other runtime execution sources.
"""

from modsim_robotics_backend_isaacsim.application import (
    ISAAC_SIM_VERSION,
    IsaacSimApplication,
    IsaacSimApplicationError,
)
from modsim_robotics_backend_isaacsim.process import (
    ISAAC_SIM_PYTHON_ENV,
    IsaacSimProcessError,
    IsaacSimProcessResult,
    check_isaacsim_process,
)

__all__ = [
    "ISAAC_SIM_PYTHON_ENV",
    "ISAAC_SIM_VERSION",
    "IsaacSimApplication",
    "IsaacSimApplicationError",
    "IsaacSimProcessError",
    "IsaacSimProcessResult",
    "check_isaacsim_process",
]
