"""Verify FreeSN soft-weld inertia normalization and its native USD recipe."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import math
import os
import subprocess
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from modsim_robotics.backends.base import BackendError, ConnectionRequest
from modsim_robotics.core.ids import ConnectionId, ConnectorInstanceId, ModuleInstanceId
from modsim_robotics.core.transforms import Transform
from modsim_robotics.robot_packs.schema import PhysicalConnectionSpec, PhysicalConstraintType
from modsim_robotics_backend_isaacsim import _freesn_constraints as welds
from modsim_robotics_backend_isaacsim.process import ISAAC_SIM_PYTHON_ENV


def test_composite_inertia_uses_native_prim_frames_and_parallel_axis_terms() -> None:
    poses = np.array([[0, 0, 0, 0, 0, 0, 1], [1, 0, 0, 0, 0, 2**-0.5, 2**-0.5]])
    masses = np.array([[2.0], [3.0]])
    coms = np.array([[0.1, 0, 0, 0, 0, 2**-0.5, 2**-0.5], [0.2, 0, 0, 0, 0, 2**-0.5, 2**-0.5]])
    second = np.array([[4, 0.1, 0.2], [0.1, 5, 0.3], [0.2, 0.3, 6]])
    first = np.array([[1.0, 0, 0], [0, 2.0, 0], [0, 0, 3.0]])
    inertias = np.array([first.flatten(order="F"), second.flatten(order="F")])
    composite = welds._module_composite((0, 1), poses, masses, coms, inertias)
    assert composite.mass_kg == 5
    np.testing.assert_allclose(composite.center_world_m, [0.64, 0.12, 0], atol=1e-15)
    # Independent analytic result: rotate the second full tensor by90deg,
    # then add the two parallel-axis terms about the weighted COM.
    expected = np.array([[6.048, -0.316, -0.3], [-0.316, 6.972, 0.2], [-0.3, 0.2, 10.02]])
    np.testing.assert_allclose(np.linalg.inv(composite.inverse_inertia_world), expected, atol=1e-12)


def _body(mass: float = 2.0) -> welds._Composite:
    return welds._Composite(mass, np.zeros(3), np.array([[2.0, 0, 0], [0, 1.0, 0], [0, 0, 0.5]]))


def test_critical_springs_have_mass_normalized_response_and_native_angular_units() -> None:
    springs = welds._spring_coefficients(Transform.identity(), (_body(), None), 0.02)
    assert springs["transX"] == springs["transY"] == springs["transZ"] == (5000, 200)
    assert springs["rotX"] == (1250, 50)
    assert springs["rotY"] == (2500, 100)
    assert springs["rotZ"] == (5000, 200)
    rotated = Transform.from_rpy((0, 0, 0), (0, 0, math.pi / 2))
    turn = welds._spring_coefficients(rotated, (_body(), None), 0.02)
    assert turn["rotX"] == pytest.approx(springs["rotY"])
    assert turn["rotY"] == pytest.approx(springs["rotX"])


def test_anchor_leverage_and_both_movable_modules_contribute_inverse_inertia() -> None:
    springs = welds._spring_coefficients(
        Transform.from_translation((0.1, 0, 0)), (_body(), None), 0.02
    )
    assert springs["transX"] == (5000, 200)
    assert springs["transY"] == pytest.approx((1 / 0.505 / 0.02**2, 2 / 0.505 / 0.02))
    assert springs["transZ"] == pytest.approx((1 / 0.51 / 0.02**2, 2 / 0.51 / 0.02))
    other = welds._Composite(
        3, np.zeros(3), np.array([[2 / 3, 0, 0], [0, 1 / 3, 0], [0, 0, 1 / 6]])
    )
    pair = welds._spring_coefficients(Transform.identity(), (_body(), other), 0.02)
    assert pair["transX"] == pytest.approx((3000, 120))
    assert pair["rotX"] == pytest.approx((937.5, 37.5))


@pytest.mark.parametrize("tau", [True, 0, -0.01, math.inf, math.nan, 1e-300, 1e200])
def test_invalid_or_unrepresentable_spring_response_is_refused(tau: float) -> None:
    with pytest.raises(BackendError, match=r"time constant|spring coefficients"):
        welds._spring_coefficients(Transform.identity(), (_body(), None), tau)


def test_two_fixed_modules_cannot_claim_a_dynamic_weld_response() -> None:
    with pytest.raises(BackendError, match="movable module"):
        welds._spring_coefficients(Transform.identity(), (None, None), 0.02)


def test_corrupt_native_link_inertia_is_refused() -> None:
    poses = np.array([[0.0, 0, 0, 0, 0, 0, 1]])
    coms = np.array([[0.0, 0, 0, 0, 0, 0, 1]])
    for mass, inertia in (
        (0.0, np.eye(3)),
        (1.0, np.array([[1.0, 0, 0], [0, -1.0, 0], [0, 0, 1.0]])),
        (1.0, np.array([[1.0, 1.0, 0], [0, 1, 0], [0, 0, 1]])),
    ):
        with pytest.raises(BackendError, match=r"mass|tensor"):
            welds._module_composite(
                (0,), poses, np.array([[mass]]), coms, np.array([inertia.flatten(order="F")])
            )


def test_invalid_endpoint_maps_fail_before_importing_vendor_apis(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    request = ConnectionRequest(
        ConnectionId("x"),
        ModuleInstanceId("a"),
        "root",
        ConnectorInstanceId("a/p"),
        Transform.identity(),
        ModuleInstanceId("b"),
        "root",
        ConnectorInstanceId("b/s"),
        Transform.identity(),
        Transform.identity(),
        PhysicalConnectionSpec(constraint=PhysicalConstraintType.FIXED),
    )

    def forbidden(_name: str) -> Any:
        raise AssertionError("Bad maps must not reach USD imports")

    monkeypatch.setattr(welds.importlib, "import_module", forbidden)
    with pytest.raises(BackendError, match="endpoints"):
        welds.configure_freesn_connection(None, "/joint", request, None, {}, ())


_USD_LIMITS = r"""
import importlib.util
import math
import sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from pxr import Gf, Plug, Usd, UsdGeom, UsdPhysics
spec = importlib.util.find_spec('isaacsim')
assert spec is not None and spec.submodule_search_locations
root = Path(next(iter(spec.submodule_search_locations)))
for path in (root/'extscache').glob('omni.usd.schema.physx-*/plugins/*/resources'):
    Plug.Registry().RegisterPlugins(str(path))
sys.path.insert(0, sys.argv[1])
from modsim_robotics.backends.base import BackendError,ConnectionRequest
from modsim_robotics.core.ids import ModuleInstanceId,ConnectionId,ConnectorInstanceId
from modsim_robotics.core.transforms import Transform
from modsim_robotics.robot_packs.schema import PhysicalConnectionSpec,PhysicalConstraintType
from modsim_robotics_backend_isaacsim._freesn_constraints import configure_freesn_connection
s = Usd.Stage.CreateInMemory()
UsdGeom.SetStageMetersPerUnit(s,1)
UsdPhysics.SetStageKilogramsPerUnit(s,1)
j = UsdPhysics.Joint.Define(s,'/Joint')
j.CreateBody0Rel().SetTargets(['/A'])
j.CreateBody1Rel().SetTargets(['/B'])
j.CreateLocalPos0Attr((0,0,0))
j.CreateLocalRot0Attr(Gf.Quatf(1,0,0,0))
a,b = ModuleInstanceId('a'),ModuleInstanceId('b')
r = ConnectionRequest(ConnectionId('x'),a,'root',ConnectorInstanceId('a/p'),
    Transform.identity(),b,'root',ConnectorInstanceId('b/s'),Transform.identity(),
    Transform.identity(),PhysicalConnectionSpec(constraint=PhysicalConstraintType.FIXED))
view = SimpleNamespace(get_transforms=lambda:np.array([[0,0,0,0,0,0,1],[1,0,0,0,0,0,1]]),
    get_masses=lambda:np.array([[2],[3]]),
    get_coms=lambda:np.array([[0,0,0,0,0,0,1],[0,0,0,0,0,0,1]]),
    get_inertias=lambda:np.array([[.5,0,0,0,1,0,0,0,2]]*2))
configure_freesn_connection(s,'/Joint',r,view,{(a,'root'):0,(b,'root'):1},(b,))
for axis in ('transX','transY','transZ','rotX','rotY','rotZ'):
    limit=UsdPhysics.LimitAPI(j,axis)
    assert limit.GetLowAttr().Get()==limit.GetHighAttr().Get()==0
    assert 'PhysxLimitAPI:'+axis in j.GetPrim().GetAppliedSchemas()
    k=j.GetPrim().GetAttribute('physxLimit:'+axis+':stiffness').Get()
    c=j.GetPrim().GetAttribute('physxLimit:'+axis+':damping').Get()
    assert k=={'rotX':1250,'rotY':2500}.get(axis,5000),(axis,k)
    assert c=={'rotX':50,'rotY':100}.get(axis,200),(axis,c)
    assert j.GetPrim().GetAttribute('physxLimit:'+axis+':restitution').Get()==0
assert j.GetExcludeFromArticulationAttr().Get()
before=s.GetRootLayer().ExportToString()
view.get_masses=lambda:np.array([[math.nan],[3]])
try:
    configure_freesn_connection(s,'/Joint',r,view,{(a,'root'):0,(b,'root'):1},(b,))
except BackendError:
    pass
else:
    raise AssertionError('nonfinite native mass accepted')
assert s.GetRootLayer().ExportToString()==before
assert not {'omni','carb'} & {n.split('.')[0] for n in sys.modules}
print('FreeSN soft weld USD recipe verified without Kit')
"""


def test_installed_sdk_authors_real_external_soft_limit_schemas_without_kit() -> None:
    selected = os.environ.get(ISAAC_SIM_PYTHON_ENV)
    if not selected:
        pytest.skip(f"Set {ISAAC_SIM_PYTHON_ENV} for the installed SDK USD-only check.")
    result = subprocess.run(
        [selected, "-c", _USD_LIMITS, str(Path(__file__).resolve().parents[1] / "src")],
        capture_output=True,
        text=True,
        check=False,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert "FreeSN soft weld USD recipe verified without Kit" in result.stdout
