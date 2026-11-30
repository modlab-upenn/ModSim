"""Load Robot Pack URDF trees, step CPU PhysX, and create fixed docking joints.

The adapter advances physics explicitly while the Kit timeline stays stopped.
NVIDIA imports remain inside methods called after application startup. Declared
angular effort commands use native articulation torques. Native PhysX creation
notifications confirm fixed docking joints before ModSim commits a connection.
"""

from __future__ import annotations

import importlib
import math
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

from modsim_robotics.backends.base import (
    BackendCapabilities,
    BackendError,
    BackendHandleRegistry,
    ConnectionOutcome,
    ConnectionRequest,
)
from modsim_robotics.core.entities import JointCommand
from modsim_robotics.core.ids import (
    ConstraintHandle,
    JointInstanceId,
    ModuleInstanceId,
    split_joint_instance_id,
)
from modsim_robotics.core.scene import ModulePlacement, SceneSpec, WorldSettings
from modsim_robotics.core.snapshot import BackendStateSnapshot, BodyState, JointState
from modsim_robotics.core.transforms import (
    ZERO_VEC3,
    Transform,
    Vec3,
    quat_normalize,
    quat_rotate,
    vec_add,
    vec_cross,
    vec_sub,
)
from modsim_robotics.robot_packs.schema import (
    AssetCatalogKind,
    ControlMode,
    JointSpec,
    JointType,
    PhysicalConstraintType,
    RobotPack,
)
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication

_SCENE_ROOT = "/World/ModSim"


class IsaacSimBackendAdapter:
    """Implement scene loading, controlled stepping, and measured link states.

    The host starts and owns the application. This adapter owns only its scene
    subtree and converted temporary assets, which ``shutdown()`` releases before
    the host closes Isaac. Loading configures the host's fresh stage to metre,
    kilogram, Z-up conventions; it is not a merge into arbitrary existing USD
    scenes. No Robot Pack files are modified. Use a fresh adapter for each scene;
    failed native loading also ends its lifetime.

    Args:
        application: Application owned by the dedicated host process. It must
            be running on the main thread before loading or sampling the scene.
        gravity: Optional world acceleration override in metres per second
            squared. None uses the scene setting, then Earth gravity along
            negative Z. A zero vector disables gravity.
        timestep_s: Optional positive finite fixed solver interval override in
            seconds. None uses the scene setting, then 1/240. Requested step
            intervals are rounded to whole solver steps.
        ground: Optional static Z-up ground plane override. None uses the scene
            setting, which defaults to false.
        ground_height_m: Optional finite world Z position override for the
            ground in metres. None uses the scene setting, defaulting to zero.
        contact_profile: Optional ``"smores_ep"`` drive-contact bootstrap for
            the online demos. Adds tire/skid primitives, contact filtering, and
            drivetrain inertia/damping in the temporary stage. With ground
            enabled, measured wheel contacts receive dissipative longitudinal
            traction forces at their actual contact points. None preserves the
            imported URDF contacts. Source Robot Pack files are never edited.

    Raises:
        ValueError: Gravity, timestep, ground settings, or contact profile is invalid.
    """

    def __init__(
        self,
        application: IsaacSimApplication,
        *,
        gravity: Vec3 | None = None,
        timestep_s: float | None = None,
        ground: bool | None = None,
        ground_height_m: float | None = None,
        contact_profile: str | None = None,
    ) -> None:
        if gravity is not None and (
            len(gravity) != 3
            or any(isinstance(value, bool) or not math.isfinite(value) for value in gravity)
            or not math.isfinite(math.hypot(*gravity))
        ):
            raise ValueError("gravity must contain three finite acceleration components")
        if timestep_s is not None and (
            isinstance(timestep_s, bool) or not math.isfinite(timestep_s) or timestep_s <= 0
        ):
            raise ValueError("timestep_s must be finite and positive")
        if ground is not None and type(ground) is not bool:
            raise ValueError("ground must be a boolean")
        if ground_height_m is not None and (
            isinstance(ground_height_m, bool) or not math.isfinite(ground_height_m)
        ):
            raise ValueError("ground_height_m must be finite")
        if contact_profile not in (None, "smores_ep"):
            raise ValueError("contact_profile must be 'smores_ep' or None")
        self._application = application
        self._gravity_override = gravity
        self._timestep_override_s = timestep_s
        self._ground_override = ground
        self._ground_height_override_m = ground_height_m
        self._configure_world(WorldSettings())
        self._contact_profile = contact_profile
        # Vendor objects are imported only inside the Isaac host.
        self._stage: Any = None
        self._timeline: Any = None
        self._settings: Any = None
        self._usd_writeback = False
        self._bodies: dict[tuple[ModuleInstanceId, str], Any] = {}
        self._module_roots: dict[ModuleInstanceId, str] = {}
        self._fixed_modules: frozenset[ModuleInstanceId] = frozenset()
        self._articulations: dict[ModuleInstanceId, Any] = {}
        self._joints: dict[tuple[ModuleInstanceId, str], Any] = {}
        self._joint_indices: dict[ModuleInstanceId, dict[str, int]] = {}
        self._joint_effort_limits: dict[tuple[ModuleInstanceId, str], float] = {}
        self._joint_efforts: dict[tuple[ModuleInstanceId, str], float] = {}
        self._wrenches: dict[ModuleInstanceId, tuple[Vec3, Vec3]] = {}
        self._assets: tempfile.TemporaryDirectory[str] | None = None
        self._simulation: Any = None
        self._physx: Any = None
        self._object_subscription: int | None = None
        self._native_joints: set[str] = set()
        self._constraints: dict[ConstraintHandle, str] = {}
        self._next_constraint = 0
        self._simulation_view: Any = None
        self._body_view: Any = None
        self._wheel_contacts: Any = None
        self._contact_body_indices: dict[str, int] = {}
        self._body_indices: dict[tuple[ModuleInstanceId, str], int] = {}
        self._step_count = 0
        self._time_s = 0.0
        self._loaded = False
        self._closed = False

    def capabilities(self) -> BackendCapabilities:
        """Return the adapter's conservative optional-capability declaration.

        Returns:
            Fixed runtime connections, removal, and declared angular effort
            commands are supported. Constraint forces and other joint control
            modes are not advertised.
        """
        return BackendCapabilities(
            name="isaacsim",
            supports_runtime_constraints=True,
            supports_constraint_removal=True,
            supports_module_pose_write=True,
            supports_joint_commands=True,
            supported_joint_control_modes=frozenset({ControlMode.EFFORT}),
            supports_gravity=True,
            supports_ground_plane=True,
            supports_contact_dynamics=True,
            supported_constraint_types=frozenset({PhysicalConstraintType.FIXED}),
        )

    def _configure_world(self, world: WorldSettings) -> None:
        """Resolve constructor overrides before scene values and engine defaults."""
        self._gravity = (
            self._gravity_override
            if self._gravity_override is not None
            else world.gravity_m_s2
            if world.gravity_m_s2 is not None
            else (0.0, 0.0, -9.81)
        )
        self._timestep_s = (
            self._timestep_override_s
            if self._timestep_override_s is not None
            else world.timestep_s
            if world.timestep_s is not None
            else 1.0 / 240.0
        )
        self._ground = self._ground_override if self._ground_override is not None else world.ground
        self._ground_height_m = (
            self._ground_height_override_m
            if self._ground_height_override_m is not None
            else world.ground_height_m
        )

    def load(
        self,
        pack: RobotPack,
        scene: SceneSpec,
        *,
        root: Path | None = None,
    ) -> BackendHandleRegistry:
        """Import URDF assets and instantiate the requested module placements.

        Supports single-link and articulated URDF trees, using numeric connector
        offsets. Honors an explicit ``isaacsim`` URDF mapping or the pack's
        existing ``urdf`` mapping. Native USD catalogs and named connector
        frames are deferred. The dedicated stage uses metres, kilograms, and
        a Z-up world. Attaches CPU PhysX without warm-up physics steps, so
        initial simulation time is zero. The timeline must remain stopped;
        application updates render/process events without advancing physics.

        Args:
            pack: Semantic Robot Pack supplying module types, assets, and mappings.
            scene: Module instances with initial world poses in metres and
                scalar-first ``wxyz`` quaternions, plus shared world settings.
                Explicit constructor overrides take precedence. Connection
                budgets are unused because PhysX allocates joints on demand.
                Fixed placements have scene-owned world anchors; their internal
                joints remain active while the root is held at its placed pose.
            root: Required filesystem root of the pack's mechanical assets.

        Returns:
            Registry mapping each semantic module/root-link pair to its actual
            namespaced USD rigid-body and mechanical-joint prim paths. Revolute
            and continuous joints are native articulation DOFs with imported
            implicit motor drives disabled. Declared bounded effort commands
            apply explicit torques; uncommanded joints remain passive. Fixed
            source joints are retained.

        Raises:
            BackendError: The asset/root/subset is unsupported, the adapter was
                already used, its scene root exists, or native import fails.
            modsim_robotics.core.scene.SceneError: Scene placements are invalid.
            modsim_robotics_backend_isaacsim.application.IsaacSimApplicationError:
                The application is not running on the host's main thread.
        """
        self._application.require_running()
        if self._closed or self._loaded:
            raise BackendError("Use a fresh Isaac adapter to load another scene.")
        scene.validate_against(pack)
        self._configure_world(scene.world)
        self._fixed_modules = frozenset(
            placement.instance_id for placement in scene.placements if placement.fixed
        )
        prepared = self._prepare_assets(pack, scene, root)
        if self._contact_profile == "smores_ep":
            from modsim_robotics_backend_isaacsim._smores_contact import (
                SMORES_JOINT_IDS,
                SMORES_LINK_IDS,
            )

            if any(
                set(links) != SMORES_LINK_IDS or set(joints) != SMORES_JOINT_IDS
                for _, _, links, joints in prepared
            ):
                raise BackendError(
                    "The smores_ep contact profile requires the five-link SMORES-EP model."
                )
        try:
            omni_usd = importlib.import_module("omni.usd")
            Usd = importlib.import_module("pxr.Usd")
            UsdGeom = importlib.import_module("pxr.UsdGeom")
            UsdPhysics = importlib.import_module("pxr.UsdPhysics")
            Gf = importlib.import_module("pxr.Gf")
            PhysxSchema = importlib.import_module("pxr.PhysxSchema")
            physx = importlib.import_module("omni.physx")
            tensors = importlib.import_module("omni.physics.tensors")
            timeline = importlib.import_module("omni.timeline").get_timeline_interface()
            urdf = importlib.import_module("isaacsim.asset.importer.urdf")
        except ImportError as error:
            raise BackendError(f"Isaac URDF/USD APIs are unavailable: {error}") from error
        stage = omni_usd.get_context().get_stage()
        if stage is None:
            raise BackendError("Isaac has no open USD stage.")
        if stage.GetPrimAtPath(_SCENE_ROOT):
            raise BackendError(f"Isaac stage already contains {_SCENE_ROOT}.")
        if timeline.is_playing() or any(prim.IsA(UsdPhysics.Scene) for prim in stage.Traverse()):
            raise BackendError(
                "Isaac loading requires a stopped timeline and no existing physics scene."
            )
        self._stage = stage
        self._timeline = timeline
        self._assets = tempfile.TemporaryDirectory(prefix="modsim-isaacsim-assets-")
        try:
            UsdGeom.SetStageMetersPerUnit(stage, 1.0)
            UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
            UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
            UsdGeom.Xform.Define(stage, _SCENE_ROOT)
            physics_scene = UsdPhysics.Scene.Define(stage, f"{_SCENE_ROOT}/PhysicsScene")
            magnitude = math.hypot(*self._gravity)
            direction = (
                tuple(value / magnitude for value in self._gravity) if magnitude else (0, 0, -1)
            )
            physics_scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(*direction))
            physics_scene.CreateGravityMagnitudeAttr().Set(magnitude)
            physics_api = PhysxSchema.PhysxSceneAPI.Apply(physics_scene.GetPrim())
            physics_api.CreateEnableGPUDynamicsAttr().Set(False)
            physics_api.CreateBroadphaseTypeAttr().Set("MBP")
            physics_api.CreateTimeStepsPerSecondAttr().Set(1.0 / self._timestep_s)
            if self._ground:
                plane = UsdGeom.Plane.Define(stage, f"{_SCENE_ROOT}/Ground")
                plane.CreateAxisAttr().Set("Z")
                plane.CreateWidthAttr().Set(20.0)
                plane.CreateLengthAttr().Set(20.0)
                plane.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, self._ground_height_m))
                UsdPhysics.CollisionAPI.Apply(plane.GetPrim())
            converted: dict[Path, str] = {}
            articulation_paths: dict[ModuleInstanceId, str] = {}
            for index, (placement, source, link_map, joint_map) in enumerate(prepared):
                if source not in converted:
                    output = Path(self._assets.name) / f"asset_{len(converted)}"
                    output.mkdir()
                    config = urdf.URDFImporterConfig(
                        urdf_path=str(source),
                        usd_path=str(output),
                        fix_base=False,
                        merge_fixed_joints=False,
                        merge_mesh=False,
                        collision_from_visuals=False,
                        run_asset_transformer=False,
                        joint_target_type="none",
                    )
                    converted[source] = str(urdf.URDFImporter(config).import_urdf())
                # Indices keep arbitrary semantic instance IDs out of USD paths;
                # the registry preserves those exact IDs independently.
                module_path = f"{_SCENE_ROOT}/module_{index}"
                module = UsdGeom.Xform.Define(stage, module_path)
                module.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(
                    Gf.Vec3d(*placement.pose.translation)
                )
                w, x, y, z = placement.pose.rotation
                module.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(
                    Gf.Quatd(w, Gf.Vec3d(x, y, z))
                )
                reference = stage.DefinePrim(f"{module_path}/asset", "Xform")
                reference.GetReferences().AddReference(converted[source])
                prims = list(Usd.PrimRange(reference))
                bodies = {
                    prim.GetName(): prim for prim in prims if prim.HasAPI(UsdPhysics.RigidBodyAPI)
                }
                joints = {prim.GetName(): prim for prim in prims if prim.IsA(UsdPhysics.Joint)}
                if set(bodies) != set(link_map.values()) or set(joints) != set(joint_map.values()):
                    raise BackendError(
                        "Imported Isaac links/joints must match the pack's mechanical mapping."
                    )
                self._module_roots[placement.instance_id] = pack.hardware_catalog.module_types[
                    placement.module_type_id
                ].root_link
                for semantic, native in link_map.items():
                    self._bodies[(placement.instance_id, semantic)] = bodies[native]
                for semantic, native in joint_map.items():
                    self._joints[(placement.instance_id, semantic)] = joints[native]
                roots = [prim for prim in prims if prim.HasAPI(UsdPhysics.ArticulationRootAPI)]
                if joint_map:
                    if len(roots) != 1:
                        raise BackendError(
                            "Isaac requires one floating articulation per jointed module."
                        )
                    articulation_paths[placement.instance_id] = str(roots[0].GetPath())
                if placement.fixed:
                    # The world anchor belongs to our scene, leaving the imported
                    # mechanical mapping and source URDF unchanged.
                    root_link = self._module_roots[placement.instance_id]
                    root_body = self._bodies[(placement.instance_id, root_link)]
                    anchor = UsdPhysics.FixedJoint.Define(stage, f"{module_path}/world_anchor")
                    anchor.CreateBody1Rel().SetTargets([root_body.GetPath()])
                    root_pose = UsdGeom.XformCache().GetLocalToWorldTransform(root_body)
                    anchor.CreateLocalPos0Attr().Set(Gf.Vec3f(root_pose.ExtractTranslation()))
                    anchor.CreateLocalRot0Attr().Set(Gf.Quatf(root_pose.ExtractRotationQuat()))
                    anchor.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
                    anchor.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
                    # A fixed articulation's root must contain its world joint.
                    # The instance wrapper contains this anchor and imported links.
                    for imported_root in roots:
                        imported_root.RemoveAPI(UsdPhysics.ArticulationRootAPI)
                    UsdPhysics.ArticulationRootAPI.Apply(module.GetPrim())
                    if joint_map:
                        articulation_paths[placement.instance_id] = module_path
            if self._contact_profile == "smores_ep":
                from modsim_robotics_backend_isaacsim._smores_contact import (
                    configure_smores_contacts,
                )

                configure_smores_contacts(stage, self._bodies, self._joints)
            self._settings = importlib.import_module("carb.settings").get_settings()
            self._usd_writeback = self._settings.get_as_bool("/physics/updateToUsd")
            self._settings.set_bool("/physics/updateToUsd", True)
            self._simulation = physx.get_physx_simulation_interface()
            self._physx = physx.get_physx_interface()
            self._object_subscription = self._physx.subscribe_object_changed_notifications(
                object_creation_fn=self._on_object_created,
                object_destruction_fn=self._on_object_destroyed,
                stop_callback_when_sim_stopped=False,
            )
            stage_id = omni_usd.get_context().get_stage_id()
            if not self._simulation.attach_stage(stage_id):
                self._simulation = None
                raise BackendError("Could not attach the Isaac stage to PhysX.")
            # Finish inserting articulations before constructing tensor views.
            # This processes scene edits without taking a hidden physics step.
            self._simulation.flush_changes()
            self._simulation_view = tensors.create_simulation_view(
                "numpy", stage_id=stage_id, backend="physx"
            )
            self._simulation_view.set_subspace_roots("/")
            self._body_view = self._simulation_view.create_rigid_body_view(
                [str(prim.GetPath()) for prim in self._bodies.values()]
            )
            paths = {path: index for index, path in enumerate(self._body_view.prim_paths)}
            self._body_indices = {
                key: paths[str(prim.GetPath())] for key, prim in self._bodies.items()
            }
            if self._contact_profile == "smores_ep" and self._ground:
                wheel_paths = [
                    str(prim.GetPath())
                    for (_owner, link), prim in self._bodies.items()
                    if link in {"left_wheel_1", "right_wheel_1"}
                ]
                self._wheel_contacts = self._simulation_view.create_rigid_contact_view(
                    wheel_paths,
                    [[f"{_SCENE_ROOT}/Ground"]] * len(wheel_paths),
                    max_contact_data_count=16 * len(wheel_paths),
                )
                if set(self._wheel_contacts.sensor_paths) != set(wheel_paths):
                    raise BackendError("Isaac ground contacts did not map to the SMORES wheels.")
                self._contact_body_indices = {path: paths[path] for path in wheel_paths}
            for module_id, native_path in articulation_paths.items():
                view = self._simulation_view.create_articulation_view(native_path)
                if view.count != 1 or bool(view.get_metatype(0).fixed_base) != (
                    module_id in self._fixed_modules
                ):
                    raise BackendError(
                        "Isaac requires one articulation whose fixed base matches its placement."
                    )
                self._articulations[module_id] = view
                dofs = {path: index for index, path in enumerate(view.dof_paths[0])}
                self._joint_indices[module_id] = {
                    joint_id: dofs[str(prim.GetPath())]
                    for (owner, joint_id), prim in self._joints.items()
                    if owner == module_id and str(prim.GetPath()) in dofs
                }
                module = pack.hardware_catalog.module_types[
                    next(p.module_type_id for p in scene.placements if p.instance_id == module_id)
                ]
                angular = {
                    joint.id
                    for joint in module.joints
                    if joint.type in {JointType.REVOLUTE, JointType.CONTINUOUS}
                }
                if (
                    set(self._joint_indices[module_id]) != angular
                    or len(dofs) != len(angular)
                    or len(view.get_metatype(0).dof_types) != len(angular)
                    or any(
                        kind != tensors.DofType.Rotation for kind in view.get_metatype(0).dof_types
                    )
                ):
                    raise BackendError(
                        "Isaac angular joints must each map to one native rotational DOF."
                    )
                for joint in module.joints:
                    if ControlMode.EFFORT in joint.control_modes:
                        key = (module_id, joint.id)
                        self._joint_effort_limits[key] = self._maximum_effort(joint)
                        self._joint_efforts[key] = 0.0
            self._loaded = True
            return BackendHandleRegistry(
                bodies={key: str(prim.GetPath()) for key, prim in self._bodies.items()},
                joints={key: str(prim.GetPath()) for key, prim in self._joints.items()},
            )
        except Exception as error:
            self.shutdown()
            raise BackendError(f"Isaac scene loading failed: {error}") from error

    def snapshot(self) -> BackendStateSnapshot:
        """Read measured world poses and twists from PhysX, without stepping.

        Tensor readback avoids stale USD/Fabric transforms. PhysX's scalar-last
        quaternions become ModSim's scalar-first representation. Its world
        centre-of-mass linear velocity is shifted to the link origin. Numeric
        connector frames are composed by ModSim from these link measurements.

        Returns:
            Actual solver time in seconds and world link states in metres,
            ``wxyz`` quaternions, metres/second, and radians/second. Angular
            joint position, velocity, and native applied actuation effort use
            rad, rad/s, and N*m. Effort is the explicit applied torque, not a
            constraint reaction or joint wrench. Constraint reaction forces
            are not reported.

        Raises:
            BackendError: No scene is loaded or an imported rigid body was removed.
            modsim_robotics_backend_isaacsim.application.IsaacSimApplicationError:
                The application is not running on the host's main thread.
        """
        self._require_loaded()
        if not self._simulation_view.is_valid:
            raise BackendError("Isaac physics view is no longer valid.")
        poses = self._body_view.get_transforms()
        velocities = self._body_view.get_velocities()
        coms = self._body_view.get_coms()
        states: dict[ModuleInstanceId, dict[str, BodyState]] = {}
        for (module_id, link), prim in self._bodies.items():
            if not prim.IsValid():
                raise BackendError(f"Imported Isaac body was removed: {module_id}/{link}")
            index = self._body_indices[(module_id, link)]
            native_pose = poses[index]
            velocity = velocities[index]
            pose = Transform(
                translation=(float(native_pose[0]), float(native_pose[1]), float(native_pose[2])),
                rotation=quat_normalize(
                    (
                        float(native_pose[6]),
                        float(native_pose[3]),
                        float(native_pose[4]),
                        float(native_pose[5]),
                    )
                ),
            )
            angular: Vec3 = (float(velocity[3]), float(velocity[4]), float(velocity[5]))
            linear_com: Vec3 = (float(velocity[0]), float(velocity[1]), float(velocity[2]))
            local_com: Vec3 = (float(coms[index][0]), float(coms[index][1]), float(coms[index][2]))
            linear_origin = vec_sub(
                linear_com, vec_cross(angular, quat_rotate(pose.rotation, local_com))
            )
            states.setdefault(module_id, {})[link] = BodyState(
                pose=pose, linear_velocity_m_s=linear_origin, angular_velocity_rad_s=angular
            )
        joint_states: dict[ModuleInstanceId, dict[str, JointState]] = {}
        for module_id, view in self._articulations.items():
            positions = view.get_dof_positions()[0]
            velocities = view.get_dof_velocities()[0]
            efforts = view.get_dof_actuation_forces()[0]
            joint_states[module_id] = {
                joint_id: JointState(
                    position=float(positions[index]),
                    velocity=float(velocities[index]),
                    effort=float(efforts[index]),
                )
                for joint_id, index in self._joint_indices[module_id].items()
            }
        return BackendStateSnapshot(
            time_s=self._time_s, link_states=states, joint_states=joint_states
        )

    def step(self, dt_s: float) -> None:
        """Advance CPU PhysX by whole fixed solver intervals and wait for results.

        Persistent joint torques are applied before every interval. The explicit
        SMORES contact profile also uses the previous interval's measured
        ground contacts to apply bounded longitudinal wheel friction, in N,
        at native world contact points in metres. No root pose is prescribed.

        Args:
            dt_s: Nonnegative finite requested simulated seconds. Zero is a
                no-op. Positive intervals round to the nearest whole solver
                step, with halves rounded up and a minimum of one step, matching
                MuJoCo's interval policy. Snapshot time reports the actual total.

        Raises:
            BackendError: No scene is loaded or the requested interval is invalid.
            modsim_robotics_backend_isaacsim.application.IsaacSimApplicationError:
                The application is not running on the host's main thread.
        """
        self._require_loaded()
        if isinstance(dt_s, bool) or not math.isfinite(dt_s) or dt_s < 0:
            raise BackendError("dt_s must be finite and nonnegative")
        if dt_s == 0:
            return
        ratio = dt_s / self._timestep_s
        if not math.isfinite(ratio):
            raise BackendError("dt_s is too large for the configured timestep")
        steps = max(1, math.floor(ratio + 0.5))
        for _ in range(steps):
            self._apply_joint_efforts()
            self._apply_wrenches()
            if self._wheel_contacts is not None and self._step_count:
                from modsim_robotics_backend_isaacsim._smores_contact import (
                    apply_smores_traction,
                )

                apply_smores_traction(
                    self._body_view,
                    self._wheel_contacts,
                    self._contact_body_indices,
                    self._timestep_s,
                )
            self._simulation.simulate(self._timestep_s, self._time_s)
            self._simulation.fetch_results()
            self._step_count += 1
            self._time_s = self._step_count * self._timestep_s

    def set_joint_commands(self, commands: tuple[JointCommand, ...]) -> None:
        """Accept one atomic batch of persistent, bounded angular torques.

        Args:
            commands: Unique semantic joint targets in effort mode and N*m.
                Each joint must declare effort control and a finite positive
                maximum. Targets are applied before every fixed solver step
                until replaced or cleared. An empty tuple is a no-op.

        Raises:
            BackendError: The scene or a target is missing, a target repeats,
                the mode is unsupported, or a torque is nonfinite/out of bounds.
            modsim_robotics_backend_isaacsim.application.IsaacSimApplicationError:
                Called outside the running host's main thread.
        """
        self._require_loaded()
        updates: dict[tuple[ModuleInstanceId, str], float] = {}
        for command in commands:
            if command.mode is not ControlMode.EFFORT:
                raise BackendError("Isaac currently supports only effort joint commands.")
            key = self._effort_joint(command.joint)
            if key in updates:
                raise BackendError(f"Duplicate Isaac joint command: {command.joint}")
            if (
                isinstance(command.value, bool)
                or not math.isfinite(command.value)
                or abs(command.value) > self._joint_effort_limits[key]
            ):
                raise BackendError(
                    f"Isaac joint '{command.joint}' requires a finite bounded torque."
                )
            updates[key] = float(command.value)
        self._joint_efforts.update(updates)

    def clear_joint_commands(self, joints: tuple[JointInstanceId, ...] | None = None) -> None:
        """Clear persistent torque targets without resetting joint state.

        Args:
            joints: Unique declared effort-joint IDs to clear, or None for all
                targets. An empty tuple is a no-op. Cleared targets apply zero
                torque starting with the next fixed solver step.

        Raises:
            BackendError: No scene is loaded or a target is missing/repeated.
            modsim_robotics_backend_isaacsim.application.IsaacSimApplicationError:
                Called outside the running host's main thread.
        """
        self._require_loaded()
        keys = (
            tuple(self._joint_efforts)
            if joints is None
            else tuple(self._effort_joint(joint) for joint in joints)
        )
        if len(set(keys)) != len(keys):
            raise BackendError("Duplicate Isaac joint clear target.")
        self._joint_efforts.update(dict.fromkeys(keys, 0.0))

    def _effort_joint(self, joint: JointInstanceId) -> tuple[ModuleInstanceId, str]:
        try:
            key = split_joint_instance_id(joint)
        except ValueError as error:
            raise BackendError(str(error)) from error
        if key not in self._joint_effort_limits:
            raise BackendError(f"Isaac joint '{joint}' has no declared effort actuator.")
        return key

    def _apply_joint_efforts(self) -> None:
        if not self._joint_efforts:
            return
        np = importlib.import_module("numpy")
        indices = np.array([0], dtype=np.uint32)
        for module_id, view in self._articulations.items():
            efforts = np.zeros((1, view.max_dofs), dtype=np.float32)
            for joint_id, index in self._joint_indices[module_id].items():
                efforts[0, index] = self._joint_efforts.get((module_id, joint_id), 0.0)
            view.set_dof_actuation_forces(efforts, indices)
            if np.any(efforts):
                self._body_view.wake_up(np.array([self._root_index(module_id)], dtype=np.uint32))

    @staticmethod
    def _maximum_effort(joint: JointSpec) -> float:
        maximum = joint.limits.max_effort_nm if joint.limits is not None else None
        if (
            joint.type not in {JointType.REVOLUTE, JointType.CONTINUOUS}
            or isinstance(maximum, bool)
            or maximum is None
            or not math.isfinite(maximum)
            or maximum <= 0
        ):
            raise BackendError(
                f"Effort joint '{joint.id}' requires a finite positive max_effort_nm."
            )
        return float(maximum)

    def set_module_pose(self, module_id: ModuleInstanceId, pose: Transform) -> None:
        """Place a module's root in the world and clear its velocities.

        This teleports state for scene setup; ordinary physics motion should
        use forces. An articulated module retains its current joint positions.

        Args:
            module_id: Loaded semantic module instance.
            pose: Finite world position in metres and nonzero ``wxyz`` quaternion.

        Raises:
            BackendError: The module/scene is missing, the module is placed fixed,
                or the pose is invalid.
            modsim_robotics_backend_isaacsim.application.IsaacSimApplicationError:
                The application is not running on the host's main thread.
        """
        self._require_loaded()
        self._require_movable(module_id)
        self._validate_vector(pose.translation, "pose translation")
        if len(pose.rotation) != 4 or any(
            isinstance(value, bool) or not math.isfinite(value) for value in pose.rotation
        ):
            raise BackendError("pose quaternion must contain finite numbers")
        magnitude = math.hypot(*pose.rotation)
        if not math.isfinite(magnitude) or magnitude == 0:
            raise BackendError("pose quaternion must have a finite nonzero magnitude")
        w, x, y, z = (value / magnitude for value in pose.rotation)
        index = self._root_index(module_id)
        np = importlib.import_module("numpy")
        self._simulation.flush_changes()
        articulation = self._articulations.get(module_id)
        if articulation is not None:
            indices = np.array([0], dtype=np.uint32)
            articulation.set_root_transforms(
                np.array([[*pose.translation, x, y, z, w]], dtype=np.float32), indices
            )
            articulation.set_dof_velocities(
                np.zeros((1, articulation.max_dofs), dtype=np.float32), indices
            )
        else:
            transforms = self._body_view.get_transforms().copy()
            transforms[index] = (*pose.translation, x, y, z, w)
            self._body_view.set_transforms(transforms, np.array([index], dtype=np.uint32))
        self.set_module_twist(module_id)
        self._sync_root_pose(module_id)

    def _sync_root_pose(self, module_id: ModuleInstanceId) -> None:
        # SDK tensor writes do not publish a fresh USD pose until physics runs.
        # Mirror the measured root using existing op values: changing op order
        # can rebuild native bodies and invalidate the live tensor views.
        UsdGeom = importlib.import_module("pxr.UsdGeom")
        Gf = importlib.import_module("pxr.Gf")
        root = self._module_roots[module_id]
        pose = self.snapshot().link_states[module_id][root].pose
        w, x, y, z = pose.rotation
        world = Gf.Matrix4d().SetRotate(Gf.Quatd(w, Gf.Vec3d(x, y, z)))
        world.SetTranslateOnly(Gf.Vec3d(*pose.translation))
        prim = self._bodies[(module_id, root)]
        xform = UsdGeom.Xformable(prim)
        parent = UsdGeom.XformCache().GetLocalToWorldTransform(prim.GetParent())
        local = world if xform.GetResetXformStack() else world * parent.GetInverse()
        for operation in xform.GetOrderedXformOps():
            kind = operation.GetOpType()
            if kind == UsdGeom.XformOp.TypeTransform:
                operation.Set(local)
            elif kind == UsdGeom.XformOp.TypeTranslate:
                operation.Set(local.ExtractTranslation())
            elif kind == UsdGeom.XformOp.TypeOrient:
                rotation = local.ExtractRotationQuat()
                operation.Set(
                    Gf.Quatf(rotation)
                    if operation.GetPrecision() == UsdGeom.XformOp.PrecisionFloat
                    else rotation
                )
            elif kind != UsdGeom.XformOp.TypeScale or tuple(operation.Get()) != (1.0, 1.0, 1.0):
                raise BackendError(
                    "Isaac pose setup requires unscaled translate/orient transforms."
                )
        self._simulation.flush_changes()

    def set_module_twist(
        self,
        module_id: ModuleInstanceId,
        *,
        linear_m_s: Vec3 = ZERO_VEC3,
        angular_rad_s: Vec3 = ZERO_VEC3,
    ) -> None:
        """Set one module root's world twist for initialization or testing.

        Args:
            module_id: Loaded semantic module instance.
            linear_m_s: World linear velocity at the root link origin in m/s.
            angular_rad_s: World angular velocity in rad/s. Defaults to zero,
                as does linear velocity. Internal joint velocities are preserved.

        Raises:
            BackendError: The module/scene is missing, the module is placed fixed,
                or a vector is invalid.
            modsim_robotics_backend_isaacsim.application.IsaacSimApplicationError:
                The application is not running on the host's main thread.
        """
        self._require_loaded()
        self._require_movable(module_id)
        self._validate_vector(linear_m_s, "linear_m_s")
        self._validate_vector(angular_rad_s, "angular_rad_s")
        index = self._root_index(module_id)
        np = importlib.import_module("numpy")
        self._simulation.flush_changes()
        native_pose = self._body_view.get_transforms()[index]
        rotation = (
            float(native_pose[6]),
            float(native_pose[3]),
            float(native_pose[4]),
            float(native_pose[5]),
        )
        com = self._body_view.get_coms()[index]
        local_com: Vec3 = (float(com[0]), float(com[1]), float(com[2]))
        linear_com = vec_add(linear_m_s, vec_cross(angular_rad_s, quat_rotate(rotation, local_com)))
        articulation = self._articulations.get(module_id)
        if articulation is not None:
            articulation.set_root_velocities(
                np.array([[*linear_com, *angular_rad_s]], dtype=np.float32),
                np.array([0], dtype=np.uint32),
            )
            self._body_view.wake_up(np.array([index], dtype=np.uint32))
        else:
            velocities = self._body_view.get_velocities().copy()
            velocities[index] = (*linear_com, *angular_rad_s)
            indices = np.array([index], dtype=np.uint32)
            self._body_view.set_velocities(velocities, indices)
            self._body_view.wake_up(indices)

    def apply_module_wrench(
        self,
        module_id: ModuleInstanceId,
        *,
        force_n: Vec3 = ZERO_VEC3,
        torque_nm: Vec3 = ZERO_VEC3,
    ) -> None:
        """Set a persistent world wrench on a module root's centre of mass.

        The force is applied before each fixed solver step until replaced or
        cleared. This changes acceleration through physics, without pose writes.

        Args:
            module_id: Loaded semantic module instance.
            force_n: Finite world force in newtons, defaulting to zero.
            torque_nm: Finite world torque in newton metres, defaulting to zero.

        Raises:
            BackendError: The module/scene is missing, the module is placed fixed,
                or a vector is invalid.
            modsim_robotics_backend_isaacsim.application.IsaacSimApplicationError:
                The application is not running on the host's main thread.
        """
        self._require_loaded()
        self._require_movable(module_id)
        self._root_index(module_id)
        self._validate_vector(force_n, "force_n")
        self._validate_vector(torque_nm, "torque_nm")
        self._wrenches[module_id] = (force_n, torque_nm)

    def clear_wrenches(self) -> None:
        """Clear every persistent external wrench without changing velocity.

        Raises:
            BackendError: No scene is loaded.
            modsim_robotics_backend_isaacsim.application.IsaacSimApplicationError:
                The application is not running on the host's main thread.
        """
        self._require_loaded()
        self._wrenches.clear()

    def _apply_wrenches(self) -> None:
        if not self._wrenches:
            return
        np = importlib.import_module("numpy")
        forces = np.zeros((self._body_view.count, 3), dtype=np.float32)
        torques = np.zeros_like(forces)
        positions = np.zeros_like(forces)
        selected: list[int] = []
        states = self.snapshot()
        for module_id, (force, torque) in self._wrenches.items():
            index = self._root_index(module_id)
            forces[index] = force
            torques[index] = torque
            state = states.link_states[module_id][self._module_roots[module_id]]
            com = self._body_view.get_coms()[index]
            positions[index] = state.pose.apply_point((float(com[0]), float(com[1]), float(com[2])))
            selected.append(index)
        indices = np.array(selected, dtype=np.uint32)
        self._body_view.wake_up(indices)
        self._body_view.apply_forces_and_torques_at_position(
            forces, torques, positions, indices, is_global=True
        )

    def _root_index(self, module_id: ModuleInstanceId) -> int:
        try:
            return self._body_indices[(module_id, self._module_roots[module_id])]
        except KeyError as error:
            raise BackendError(f"Unknown Isaac module: {module_id}") from error

    def _require_movable(self, module_id: ModuleInstanceId) -> None:
        if module_id in self._fixed_modules:
            raise BackendError(
                f"module '{module_id}' is placed fixed to the world; it cannot be moved"
            )

    @property
    def physics_timestep_s(self) -> float:
        """Report the actual configured PhysX integration step.

        Returns:
            Fixed solver interval in seconds after constructor and scene overrides.

        Raises:
            BackendError: No scene is loaded or its timeline is running.
            modsim_robotics_backend_isaacsim.application.IsaacSimApplicationError:
                The application is not running on the host's main thread.
        """
        self._require_loaded()
        return self._timestep_s

    @staticmethod
    def _validate_vector(value: Vec3, name: str) -> None:
        if len(value) != 3 or any(
            isinstance(part, bool) or not math.isfinite(part) for part in value
        ):
            raise BackendError(f"{name} must contain three finite numbers")

    def create_physical_connection(self, request: ConnectionRequest) -> ConnectionOutcome:
        """Create and confirm a measured-pose fixed joint without advancing time.

        Only the two connected rigid links have mutual collision disabled by
        this joint. Existing collision filters are not edited. The joint stays
        outside each robot's articulation. A buffered USD edit alone is not
        acceptance: PhysX must emit the native joint creation notification.

        Args:
            request: Link-local connector poses and desired connector-relative
                transform in metres and ``wxyz`` quaternions. Nominal snapping,
                compliance, non-fixed constraints, and additional link-pair
                contact exclusions are currently refused.

        Returns:
            Confirmed native joint handle, or a refusal with any partial USD
            joint removed. Logical connections remain owned by ModSim.

        Raises:
            BackendError: No scene is loaded or a failed joint cannot be removed.
            modsim_robotics_backend_isaacsim.application.IsaacSimApplicationError:
                The application is not running on the host's main thread.
        """
        self._require_loaded()
        if request.extra_contact_exclusions:
            return ConnectionOutcome.refused(
                "Isaac cannot honor additional contact exclusions; only the two fixed-joint "
                "links have mutual collision disabled."
            )
        if request.physical_connection.constraint is not PhysicalConstraintType.FIXED:
            return ConnectionOutcome.refused("Isaac currently supports fixed docking joints only.")
        if request.physical_connection.compliance is not None or request.snap_to_nominal:
            return ConnectionOutcome.refused(
                "Isaac docking currently requires measured rigid alignment."
            )
        handle = ConstraintHandle(f"fixed:{request.connection_id}")
        if handle in self._constraints:
            return ConnectionOutcome.refused(
                f"Isaac connection already exists: {request.connection_id}"
            )
        body_a = self._bodies.get((request.module_a, request.link_a))
        body_b = self._bodies.get((request.module_b, request.link_b))
        if body_a is None or body_b is None or not body_a.IsValid() or not body_b.IsValid():
            return ConnectionOutcome.refused("Isaac docking requires two loaded rigid links.")
        if body_a.GetPath() == body_b.GetPath():
            return ConnectionOutcome.refused("Isaac cannot dock a body to itself.")
        UsdPhysics = importlib.import_module("pxr.UsdPhysics")
        Gf = importlib.import_module("pxr.Gf")
        path = f"{_SCENE_ROOT}/Connections/dock_{self._next_constraint}"
        self._next_constraint += 1
        try:
            joint = UsdPhysics.FixedJoint.Define(self._stage, path)
            joint.CreateBody0Rel().SetTargets([body_a.GetPath()])
            joint.CreateBody1Rel().SetTargets([body_b.GetPath()])
            # A * connectorA * relative == B * connectorB. The two joint
            # frames therefore coincide at the measured latch pose.
            frame_a = request.connector_a_local.compose(request.relative_transform)
            frame_b = request.connector_b_local
            for frame, position_attr, rotation_attr in (
                (frame_a, joint.CreateLocalPos0Attr(), joint.CreateLocalRot0Attr()),
                (frame_b, joint.CreateLocalPos1Attr(), joint.CreateLocalRot1Attr()),
            ):
                position_attr.Set(Gf.Vec3f(*frame.translation))
                w, x, y, z = frame.rotation
                rotation_attr.Set(Gf.Quatf(w, x, y, z))
            joint.CreateExcludeFromArticulationAttr().Set(True)
            joint.CreateCollisionEnabledAttr().Set(False)
            self._simulation.flush_changes()
            if path not in self._native_joints:
                raise BackendError("PhysX did not confirm creation of the fixed joint.")
        except Exception as error:
            self._stage.RemovePrim(path)
            self._simulation.flush_changes()
            if path in self._native_joints:
                raise BackendError("Could not roll back an uncommitted Isaac joint.") from error
            return ConnectionOutcome.refused(f"Isaac fixed joint creation failed: {error}")
        self._constraints[handle] = path
        return ConnectionOutcome.accepted(handle)

    def remove_physical_connection(self, handle: ConstraintHandle) -> bool:
        """Remove an owned joint and confirm native destruction before release.

        Args:
            handle: Previously accepted fixed-joint handle.

        Returns:
            True after PhysX confirms removal; false for an unknown handle.
            Removal applies no separating impulse and preserves existing filters.

        Raises:
            BackendError: No scene is loaded or native joint removal fails.
            modsim_robotics_backend_isaacsim.application.IsaacSimApplicationError:
                The application is not running on the host's main thread.
        """
        self._require_loaded()
        path = self._constraints.get(handle)
        if path is None:
            return False
        self._stage.RemovePrim(path)
        self._simulation.flush_changes()
        if path in self._native_joints:
            raise BackendError(f"PhysX did not confirm joint removal: {handle}")
        del self._constraints[handle]
        return True

    def shutdown(self) -> None:
        """Remove owned scene prims and temporary assets, leaving Isaac running.

        Idempotent. The host must release the session before closing its
        application. Unrelated USD prims and source Robot Pack files are preserved.

        Raises:
            modsim_robotics_backend_isaacsim.application.IsaacSimApplicationError:
                A loaded scene is being released outside its live owning main thread.
        """
        if self._closed:
            return
        if self._stage is not None:
            # A window-exit request stops Kit's event loop before the host
            # tears down its owned scene and closes the native application.
            self._application.require_owner()
            self._wheel_contacts = None
            self._body_view = None
            if self._simulation_view is not None:
                self._simulation_view.invalidate()
                self._simulation_view = None
            if self._simulation is not None:
                self._simulation.detach_stage()
                self._simulation = None
            if self._object_subscription is not None:
                self._physx.unsubscribe_object_change_notifications(self._object_subscription)
                self._object_subscription = None
            self._physx = None
            if self._settings is not None:
                self._settings.set_bool("/physics/updateToUsd", self._usd_writeback)
                self._settings = None
            self._stage.RemovePrim(_SCENE_ROOT)
        self._bodies.clear()
        self._constraints.clear()
        self._native_joints.clear()
        self._body_indices.clear()
        self._contact_body_indices.clear()
        self._module_roots.clear()
        self._fixed_modules = frozenset()
        self._articulations.clear()
        self._joints.clear()
        self._joint_indices.clear()
        self._joint_effort_limits.clear()
        self._joint_efforts.clear()
        self._wrenches.clear()
        self._stage = None
        self._timeline = None
        if self._assets is not None:
            self._assets.cleanup()
            self._assets = None
        self._loaded = False
        self._closed = True

    def _on_object_created(self, path: int, object_id: int, physx_type: int) -> None:
        # Only fixed-joint prims are authored in our Connections subtree.
        # Match the native notification to that exact schema/path, avoiding
        # undocumented numeric SDK object-type constants.
        tools = importlib.import_module("pxr.PhysicsSchemaTools")
        native_path = str(tools.intToSdfPath(path))
        if native_path.startswith(f"{_SCENE_ROOT}/Connections/"):
            UsdPhysics = importlib.import_module("pxr.UsdPhysics")
            if self._stage.GetPrimAtPath(native_path).IsA(UsdPhysics.FixedJoint):
                self._native_joints.add(native_path)

    def _on_object_destroyed(self, path: int, object_id: int, physx_type: int) -> None:
        tools = importlib.import_module("pxr.PhysicsSchemaTools")
        self._native_joints.discard(str(tools.intToSdfPath(path)))

    def _require_loaded(self) -> None:
        self._application.require_running()
        if not self._loaded or self._closed:
            raise BackendError("Load an Isaac scene before sampling or stepping it.")
        if self._timeline is not None and self._timeline.is_playing():
            raise BackendError("Keep the Isaac timeline stopped; ModSim owns physics stepping.")

    @staticmethod
    def _prepare_assets(
        pack: RobotPack, scene: SceneSpec, root: Path | None
    ) -> list[tuple[ModulePlacement, Path, dict[str, str], dict[str, str]]]:
        if root is None:
            raise BackendError("Isaac URDF loading requires the Robot Pack root directory.")
        prepared: list[tuple[ModulePlacement, Path, dict[str, str], dict[str, str]]] = []
        try:
            if root.is_symlink():
                raise BackendError("The Robot Pack root must not be a symbolic link.")
            pack_root = root.resolve(strict=True)
            for placement in scene.placements:
                module = pack.hardware_catalog.module_types[placement.module_type_id]
                if any(connector.frame is not None for connector in module.connectors):
                    raise BackendError("Isaac requires numeric connector frames.")
                if any(
                    joint.type not in {JointType.FIXED, JointType.REVOLUTE, JointType.CONTINUOUS}
                    for joint in module.joints
                ):
                    raise BackendError(
                        "Isaac currently supports fixed, revolute, and continuous URDF joints."
                    )
                for joint in module.joints:
                    if ControlMode.EFFORT in joint.control_modes:
                        IsaacSimBackendAdapter._maximum_effort(joint)
                mapping = pack.backend_mappings.get("isaacsim") or pack.backend_mappings.get("urdf")
                if mapping is not None and mapping.asset_catalog != AssetCatalogKind.URDF:
                    raise BackendError("This Isaac increment imports URDF assets, not native USD.")
                entry = mapping.module_types.get(placement.module_type_id) if mapping else None
                asset_id = entry.asset_ref if entry and entry.asset_ref else module.asset_ref
                relative = pack.manifest.assets.urdf.get(asset_id)
                if relative is None:
                    raise BackendError(f"No URDF asset is declared for {asset_id!r}.")
                candidate = pack_root / relative
                if any(
                    path.is_symlink()
                    for path in (candidate, *candidate.parents)
                    if path.is_relative_to(pack_root)
                ):
                    raise BackendError("URDF assets must not use symlinks inside the Robot Pack.")
                source = candidate.resolve(strict=True)
                if not source.is_relative_to(pack_root) or not source.is_file():
                    raise BackendError("URDF assets must be regular files inside the Robot Pack.")
                robot = ET.parse(source).getroot()
                link_map = {
                    link: entry.link_map.get(link, link) if entry else link
                    for link in scene.module_links(pack)[placement.instance_id]
                }
                joint_map = {
                    joint.id: entry.joint_map.get(joint.id, joint.source_joint_name)
                    if entry
                    else joint.source_joint_name
                    for joint in module.joints
                }
                links = robot.findall("link")
                joints = robot.findall("joint")
                if (
                    robot.tag != "robot"
                    or len(links) != len(link_map)
                    or {link.get("name") for link in links} != set(link_map.values())
                    or len(joints) != len(joint_map)
                    or {joint.get("name") for joint in joints} != set(joint_map.values())
                ):
                    raise BackendError(
                        "URDF links and joints must match the Robot Pack's mechanical mapping."
                    )
                source_joints = {joint.get("name"): joint for joint in joints}
                children: set[str] = set()
                edges: dict[str, list[str]] = {}
                for joint in module.joints:
                    mechanical = source_joints[joint_map[joint.id]]
                    parent, child = mechanical.find("parent"), mechanical.find("child")
                    if (
                        mechanical.get("type") != joint.type.value
                        or parent is None
                        or child is None
                        or parent.get("link") != link_map[joint.parent_link]
                        or child.get("link") != link_map[joint.child_link]
                        or link_map[joint.child_link] in children
                    ):
                        raise BackendError(
                            "URDF joint types and endpoints must match a rooted tree."
                        )
                    children.add(link_map[joint.child_link])
                    edges.setdefault(link_map[joint.parent_link], []).append(
                        link_map[joint.child_link]
                    )
                if set(link_map.values()) - children != {link_map[module.root_link]}:
                    raise BackendError("URDF must be a single tree rooted at the module root link.")
                pending = [link_map[module.root_link]]
                reached: set[str] = set()
                while pending:
                    link = pending.pop()
                    if link in reached:
                        raise BackendError("URDF joint tree must not contain a cycle.")
                    reached.add(link)
                    pending.extend(edges.get(link, ()))
                if reached != set(link_map.values()):
                    raise BackendError("URDF joint tree must connect every mapped link.")
                prepared.append((placement, source, link_map, joint_map))
        except (OSError, ET.ParseError) as error:
            raise BackendError(f"Could not read Isaac URDF assets: {error}") from error
        return prepared
