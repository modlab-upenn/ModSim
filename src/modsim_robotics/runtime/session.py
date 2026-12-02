"""The runtime loop that binds a Robot Pack, a world, and a backend together."""

from __future__ import annotations

import math
import warnings
from collections.abc import Iterable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from modsim_robotics.backends.base import (
    BackendAdapter,
    BackendCapabilities,
    BackendError,
    BackendHandleRegistry,
    ReportsPhysicsTimestep,
    SupportsJointCommands,
)
from modsim_robotics.backends.registry import create_backend
from modsim_robotics.connectors.docking import DockingManager, DockProposal
from modsim_robotics.connectors.guards import magnet_release_exceeded
from modsim_robotics.core.entities import JointCommand
from modsim_robotics.core.events import ConnectorOverloaded, DockCommitted, Event, UndockCommitted
from modsim_robotics.core.ids import (
    ConnectionId,
    ConnectorInstanceId,
    ConstraintHandle,
    JointInstanceId,
)
from modsim_robotics.core.scene import SceneSpec
from modsim_robotics.core.snapshot import BackendStateSnapshot
from modsim_robotics.core.state import WorldState
from modsim_robotics.core.transforms import vec_dot, vec_norm, vec_normalize, vec_scale, vec_sub
from modsim_robotics.robot_packs.schema import (
    ConnectorLimits,
    ControlMode,
    JointSpec,
    JointType,
    LoadedRobotPack,
    RobotPack,
)
from modsim_robotics.runtime.metrics import DockingMetrics, collect_metrics
from modsim_robotics.runtime.surface_slide import (
    SlideReport,
    SurfaceSlideCommand,
    SurfaceSlideDriver,
)

_AXIS_LIMITS = (
    ("normal_force", "max_normal_force_n"),
    ("shear_force", "max_shear_force_n"),
    ("bending_moment", "max_bending_moment_nm"),
    ("torsion_moment", "max_torsion_moment_nm"),
)


def _governing_break_limits(
    first: ConnectorLimits | None,
    second: ConnectorLimits | None,
) -> dict[str, float]:
    """Return the lower declared limit per quantity; a joint is as strong as its weaker half."""
    result: dict[str, float] = {}
    for quantity, field_name in _AXIS_LIMITS:
        declared = [
            value
            for limits in (first, second)
            if limits is not None
            for value in (getattr(limits, field_name),)
            if value is not None
        ]
        if declared:
            result[quantity] = min(declared)
    return result


def _warn_on_coarse_timestep(pack: RobotPack, scene: SceneSpec, adapter: BackendAdapter) -> None:
    """Warn when the backend steps more coarsely than a module type in the scene allows.

    ``ModuleType.max_timestep_s`` states the largest step at which the type's
    assets behave as authored. Only a backend that reports its step
    (``ReportsPhysicsTimestep``) is checked; the kinematic mock has none.
    """
    if not isinstance(adapter, ReportsPhysicsTimestep):
        return
    step_s = adapter.physics_timestep_s
    for type_id in sorted({placement.module_type_id for placement in scene.placements}):
        limit = pack.hardware_catalog.module_types[type_id].max_timestep_s
        if limit is not None and step_s > limit * (1.0 + 1e-9):
            warnings.warn(
                f"module type '{type_id}' needs a physics timestep of at most {limit:g} s, "
                f"but backend '{adapter.capabilities().name}' steps at {step_s:g} s; set "
                "WorldSettings.timestep_s, or its simulation will not behave as authored",
                RuntimeWarning,
                stacklevel=3,
            )


def _check_break_limit_support(pack: RobotPack, capabilities: BackendCapabilities) -> None:
    """Refuse a pack whose moment break limits this backend cannot measure.

    Skipping the check silently would let a connection carry any moment, so a
    moment limit on a backend without moment telemetry is an explicit error.
    """
    if capabilities.supports_constraint_torques:
        return
    for type_id, connector_type in pack.hardware_catalog.connector_types.items():
        limits = connector_type.effective_docking_policy.break_limits
        if limits is None:
            continue
        if limits.max_bending_moment_nm is not None or limits.max_torsion_moment_nm is not None:
            raise BackendError(
                f"connector type '{type_id}' declares moment break limits, but backend "
                f"'{capabilities.name}' does not report constraint moments"
            )


class JointCommandError(ValueError):
    """Raised when a joint-command batch is invalid or unsupported."""


def _is_finite_command_number(value: object) -> bool:
    """Return whether a command value is a real finite scalar, excluding bool."""
    return not isinstance(value, bool) and isinstance(value, int | float) and math.isfinite(value)


@dataclass(slots=True)
class RuntimeSession:
    """One running world: semantic state in ModSim, physics in the backend."""

    world: WorldState
    """Canonical measured state, committed connections, assemblies, and events."""

    adapter: BackendAdapter
    """Backend that advances mechanics and owns the physical constraints."""

    docking: DockingManager = field(default_factory=DockingManager)
    """Connector evaluation, queued requests, and connection lifecycle manager."""

    handles: BackendHandleRegistry = field(default_factory=BackendHandleRegistry)
    surface_slides: SurfaceSlideDriver = field(default_factory=SurfaceSlideDriver)
    _changed_at_step: dict[ConnectionId, int] = field(
        default_factory=dict[ConnectionId, int], init=False, repr=False
    )
    _change_delay_steps: int | None = field(default=None, init=False, repr=False)
    _axis_limits: dict[tuple[str, str], dict[str, float]] | None = field(
        default=None, init=False, repr=False
    )
    """Governing per-axis break limits by connector-type pair, built on first use."""
    _releases_on_magnet_height: bool | None = field(default=None, init=False, repr=False)
    """Whether any connector type declares ``magnet_release_height_m``, found on first use."""

    @classmethod
    def create(
        cls,
        source: LoadedRobotPack | RobotPack,
        scene: SceneSpec,
        adapter: BackendAdapter | str | None = None,
        *,
        root: Path | None = None,
        docking: DockingManager | None = None,
        **backend_options: Any,
    ) -> RuntimeSession:
        """Load a scene into a backend and build the matching world state.

        The returned world contains the backend's initial measured snapshot.
        Call ``shutdown()`` when finished to release the backend resources.

        Args:
            source: Loaded pack with its asset directory, or an in-memory
                semantic pack. Asset-reading backends require a directory.
            scene: Module instances and their initial world-frame poses.
            adapter: Existing adapter or registered backend name. ``None``
                uses ``MODSIM_BACKEND``, falling back to ``mock``.
            root: Asset directory overriding the loaded pack's root. Supply
                this for an in-memory pack when the backend reads assets.
            docking: Docking manager for this session. ``None`` creates one.
            **backend_options: Constructor options forwarded when creating a
                named or default backend. Ignored for an existing adapter.

        Returns:
            A session owning the initialized world, backend, and docking manager.

        Raises:
            modsim_robotics.core.scene.SceneError: The scene is empty, repeats
                instance IDs, or names module types absent from the pack.
            BackendError: Backend selection, construction, or loading fails,
                including missing dependencies or a required asset directory.

        Examples:
            After installing Generic Cube with ``modsim-robotics setup``, create
            two touching cubes, request docking, and release the backend:

            .. code-block:: python

                from modsim_robotics import RobotPackLoader, RuntimeSession, SceneSpec
                from modsim_robotics.core.ids import ConnectorInstanceId
                from modsim_robotics.user_data import resolve_robot_pack

                loaded = RobotPackLoader().load(resolve_robot_pack("generic_cube"))
                scene = SceneSpec.grid("generic_cube", 2, spacing_m=0.1)
                session = RuntimeSession.create(loaded, scene, adapter="mock")
                try:
                    session.request_dock(
                        ConnectorInstanceId("generic_cube_0/front"),
                        ConnectorInstanceId("generic_cube_1/rear"),
                    )
                    events = session.step(0.01)
                    print([event.kind for event in events])
                finally:
                    session.shutdown()
        """
        pack = source.pack if isinstance(source, LoadedRobotPack) else source
        pack_root = root if root is not None else getattr(source, "root", None)
        scene.validate_against(pack)
        resolved = (
            adapter
            if isinstance(adapter, BackendAdapter) and not isinstance(adapter, str)
            else create_backend(adapter, **backend_options)
        )
        problems = resolved.capabilities().world_support_problems(scene.world)
        if problems:
            raise BackendError("; ".join(problems))
        _check_break_limit_support(pack, resolved.capabilities())
        handles = resolved.load(pack, scene, root=pack_root)
        _warn_on_coarse_timestep(pack, scene, resolved)
        world = WorldState.from_scene(pack, scene)
        session = cls(
            world=world,
            adapter=resolved,
            docking=docking if docking is not None else DockingManager(),
            handles=handles,
        )
        world.ingest(resolved.snapshot())
        return session

    # ------------------------------------------------------------------
    # commands
    # ------------------------------------------------------------------

    def request_dock(
        self,
        connector_a: ConnectorInstanceId,
        connector_b: ConnectorInstanceId,
    ) -> None:
        """Queue a connector pair for the next docking pass.

        This queues intent without moving modules or creating a constraint.
        ``process_docking()`` or a connector-enabled ``step()`` evaluates the
        pair against measured geometry and lifecycle rules. Inspect its returned
        events to see whether the attempt commits or fails.

        Args:
            connector_a: First runtime connector ID, in ``<module>/<connector>``
                form, such as ``generic_cube_0/front``.
            connector_b: Second runtime connector ID in the same form.
        """
        self.docking.request_dock(connector_a, connector_b)

    def request_undock(self, connection: ConnectionId) -> None:
        """Queue a connection release for the next docking pass.

        The constraint remains active until ``process_docking()`` or a
        connector-enabled ``step()`` processes the request. Release removes the
        constraint; it does not move the modules apart or apply a separating
        force. An unknown connection produces an ``UndockFailed`` event during
        processing rather than an immediate exception here.

        Args:
            connection: Runtime connection ID from ``world.connections`` or a
                ``DockCommitted`` event.
        """
        self.docking.request_undock(connection)

    def set_joint_commands(self, commands: Iterable[JointCommand]) -> None:
        """Validate and submit one atomic batch of scalar joint commands.

        Every command is checked before the backend sees any of them. This
        prevents a bad second target from leaving the first target applied and
        makes Robot Pack modes and limits the single safety boundary shared by
        every physics engine.

        Commands persist in the backend until replaced or cleared. Angular
        joints use radians, radians per second, or newton-metres for position,
        velocity, or effort; linear joints use metres, metres per second, or
        newtons. Supported modes depend on both the pack and backend; MuJoCo
        currently implements effort commands.

        Args:
            commands: Iterable of joint targets, consumed once. Each runtime
                joint ID may occur at most once. An empty iterable is a no-op.

        Raises:
            JointCommandError: A target is unknown or duplicated, its value is
                non-finite or outside declared limits, or its mode is unsupported.
            BackendError: The backend advertises command support without the
                required protocol, or rejects a target during submission.
        """
        batch = tuple(commands)
        if not batch:
            return

        capabilities = self.adapter.capabilities()
        seen: set[JointInstanceId] = set()
        for command in batch:
            if command.joint in seen:
                raise JointCommandError(
                    f"joint command batch contains duplicate target '{command.joint}'"
                )
            seen.add(command.joint)
            spec = self._resolve_joint_spec(command.joint)
            self._validate_joint_command(command, spec, capabilities)

        adapter = self._joint_command_adapter(capabilities)
        adapter.set_joint_commands(batch)

    def clear_joint_commands(
        self,
        joints: Iterable[JointInstanceId] | None = None,
    ) -> None:
        """Clear persistent commands for selected joints, or for all joints.

        Selected joint IDs are validated before the request reaches the backend.
        This clears command targets without resetting poses or joint velocities.
        The MuJoCo backend sets the corresponding effort targets to zero.

        Args:
            joints: Runtime joint IDs to clear. ``None`` clears all targets;
                an empty iterable is a no-op.

        Raises:
            JointCommandError: A selected joint is unknown or duplicated, or the
                backend does not support joint commands.
            BackendError: The backend lacks its advertised command protocol or
                cannot resolve a selected target to an actuator.
        """
        batch = None if joints is None else tuple(joints)
        if batch == ():
            return

        if batch is not None:
            seen: set[JointInstanceId] = set()
            for joint in batch:
                if joint in seen:
                    raise JointCommandError(
                        f"joint clear batch contains duplicate target '{joint}'"
                    )
                seen.add(joint)
                self._resolve_joint_spec(joint)

        capabilities = self.adapter.capabilities()
        adapter = self._joint_command_adapter(capabilities)
        adapter.clear_joint_commands(batch)

    def set_surface_slide(
        self,
        connection: ConnectionId,
        command: SurfaceSlideCommand,
    ) -> None:
        """Slide a ``driven_fixed`` point-to-surface connection until told otherwise.

        The command persists across steps. It is validated now: an unknown
        connection, a connection that is not ``driven_fixed`` (``ball`` and
        ``static_fixed`` cannot be driven), a backend that cannot retarget,
        or non-finite values raise :class:`SurfaceSlideError`.

        Args:
            connection: Existing committed point-to-surface connection ID.
            command: Persistent tangential velocity in metres per second and
                spin rate in radians per second, in the attachment frame.
        """
        self.surface_slides.set(self.world, self.adapter, connection, command)

    def drive_surface_slide_from_wheels(self, connection: ConnectionId) -> SurfaceSlideCommand:
        """Slide a ``driven_fixed`` connection by its own wheels' measured rates.

        Each step, the slide update reads the point module's left and right
        wheel velocities from that step's sample and integrates
        ``differential_slide_command`` of them under the connector's
        ``surface_drive``, so the attachment follows wheel odometry. The
        validation of :meth:`set_surface_slide` applies, and the connector must
        declare a ``surface_drive`` whose wheels the backend reports. A later
        ``set_surface_slide`` or ``clear_surface_slide`` ends it. Returns the
        command for the current rates.

        Args:
            connection: Existing driven-fixed connection whose point connector
                declares the left/right wheel joints and geometry.

        Returns:
            Initial slide command computed from the current measured wheel rates.
        """
        return self.surface_slides.set_from_wheels(self.world, self.adapter, connection)

    def clear_surface_slide(self, connections: Iterable[ConnectionId] | None = None) -> None:
        """Stop sliding selected connections, or all of them.

        Args:
            connections: IDs whose persistent slide intent is cleared. None
                clears all slide commands without releasing the physical bonds.
        """
        self.surface_slides.clear(connections)

    @property
    def surface_slide_report(self) -> SlideReport:
        """Report what the last step's slide update clamped or refused.

        Returns:
            Immutable clamp and refusal records from the latest slide update.
        """
        return self.surface_slides.last_report

    def proposals(self) -> tuple[DockProposal, ...]:
        """Return the current candidate evaluations without committing any.

        Returns:
            Deterministically ordered connector proposals evaluated against the
            current measured world. No connection or lifecycle event is committed.
        """
        return self.docking.detect(self.world)

    def process_docking(self) -> tuple[Event, ...]:
        """Process queued docking commands against the current backend snapshot.

        This does not step physics or advance time. It exists for deterministic
        scenario staging: once connector frames are exact-aligned, a runtime
        may establish the physical constraint before an unconstrained contact
        step can push the pair apart. Compatibility, acceptance, guards,
        backend two-phase commit, canonical events, and assembly updates still
        go through the ordinary :class:`DockingManager` pipeline.

        Returns:
            Lifecycle events generated by this pass, in application order.

        Raises:
            BackendError: A backend operation fails while creating or removing
                a constraint. Ordinary docking refusals are returned as events.
        """
        return self.record_connection_changes(self.docking.run(self.world, self.adapter))

    # ------------------------------------------------------------------
    # physical effect of connection changes
    # ------------------------------------------------------------------

    def connection_change_pending(self, connection_id: ConnectionId) -> bool:
        """Return whether the next ``step`` may still be solved without the latest change.

        A dock or undock changes ModSim's logical topology at once, but a
        backend may enforce it only after a declared delay (rule 5 of the
        timing contract in ``modsim_robotics.backends.base``). While this returns True,
        a controller must not apply a load that relies on the change: braking
        against a released face that the engine still holds, for example.
        Steps are counted as time-advancing snapshots ingested by the world
        (``WorldState.advancing_samples``), so this holds however the backend
        is driven. Counting whole steps is conservative, because each covers at
        least one internal step.

        Args:
            connection_id: Committed connection identifier, including a recently
                removed connection whose physical release may still be pending.

        Returns:
            True while the backend's declared connection-change delay remains.
        """
        changed = self._changed_at_step.get(connection_id)
        if changed is None:
            return False
        return self.world.advancing_samples < changed + self._connection_change_delay()

    def connection_changes_pending(self) -> bool:
        """Return whether any recent dock or undock may not act in the next step.

        Returns:
            True when at least one recorded change still has a physical delay.
        """
        return any(self.connection_change_pending(c) for c in tuple(self._changed_at_step))

    def _connection_change_delay(self) -> int:
        if self._change_delay_steps is None:
            self._change_delay_steps = self.adapter.capabilities().connection_change_delay_substeps
        return self._change_delay_steps

    def record_connection_changes(self, events: tuple[Event, ...]) -> tuple[Event, ...]:
        """Note the step at which each committed dock or undock happened.

        The session calls this for every docking pass it runs. A facade that
        runs docking through its own :class:`DockingManager` against this
        session's backend must pass the resulting events here too, or
        :meth:`connection_change_pending` will not know about them. Returns
        ``events`` unchanged.

        Args:
            events: Committed docking and release events from a facade's pass,
                in their original application order.

        Returns:
            The same event tuple, after updating physical-delay bookkeeping.
        """
        delay = self._connection_change_delay()
        for event in events:
            if isinstance(event, DockCommitted | UndockCommitted):
                self._changed_at_step[event.connection_id] = self.world.advancing_samples
        if self._changed_at_step and delay >= 0:
            # Forget changes that can no longer be pending (keeps this O(active)).
            horizon = self.world.advancing_samples - delay
            for connection_id in [c for c, at in self._changed_at_step.items() if at < horizon]:
                del self._changed_at_step[connection_id]
        return events

    def _resolve_joint_spec(self, joint: JointInstanceId) -> JointSpec:
        """Resolve one instance ID and translate lookup failures for callers."""
        try:
            return self.world.joint_spec(joint)
        except (KeyError, ValueError) as error:
            detail = str(error.args[0]) if error.args else str(error)
            raise JointCommandError(detail) from error

    def _validate_joint_command(
        self,
        command: JointCommand,
        spec: JointSpec,
        capabilities: BackendCapabilities,
    ) -> None:
        """Validate one command without mutating either runtime or backend."""
        if command.mode not in spec.control_modes:
            declared = ", ".join(mode.value for mode in spec.control_modes) or "none"
            raise JointCommandError(
                f"joint '{command.joint}' does not declare '{command.mode.value}' control; "
                f"declared modes: {declared}"
            )
        if not capabilities.supports_joint_commands:
            raise JointCommandError(
                f"backend '{capabilities.name}' does not support joint commands"
            )
        if command.mode not in capabilities.supported_joint_control_modes:
            supported = (
                ", ".join(
                    mode.value
                    for mode in sorted(
                        capabilities.supported_joint_control_modes,
                        key=lambda mode: mode.value,
                    )
                )
                or "none"
            )
            raise JointCommandError(
                f"backend '{capabilities.name}' does not support '{command.mode.value}' "
                f"joint commands; supported modes: {supported}"
            )
        if not _is_finite_command_number(command.value):
            raise JointCommandError(
                f"joint '{command.joint}' command value must be a finite number"
            )
        self._validate_joint_command_bounds(command, spec)

    @staticmethod
    def _validate_joint_command_bounds(command: JointCommand, spec: JointSpec) -> None:
        """Enforce the unit-bearing Robot Pack limit for a command's mode."""
        limits = spec.limits
        angular = spec.type in {JointType.REVOLUTE, JointType.CONTINUOUS}

        if command.mode is ControlMode.POSITION:
            if spec.type is JointType.CONTINUOUS:
                return
            if limits is None:
                raise JointCommandError(
                    f"joint '{command.joint}' has no limits for position control"
                )
            lower = limits.lower_position_rad if angular else limits.lower_position_m
            upper = limits.upper_position_rad if angular else limits.upper_position_m
            if lower is None or upper is None:
                unit = "rad" if angular else "m"
                raise JointCommandError(
                    f"joint '{command.joint}' requires finite lower and upper position "
                    f"limits in {unit}"
                )
            if command.value < lower or command.value > upper:
                unit = "rad" if angular else "m"
                raise JointCommandError(
                    f"joint '{command.joint}' position target {command.value} {unit} is outside "
                    f"[{lower}, {upper}] {unit}"
                )
            return

        if limits is None:
            raise JointCommandError(
                f"joint '{command.joint}' has no limits for {command.mode.value} control"
            )
        if command.mode is ControlMode.VELOCITY:
            maximum = limits.max_velocity_rad_per_s if angular else limits.max_velocity_m_per_s
            unit = "rad/s" if angular else "m/s"
        else:
            maximum = limits.max_effort_nm if angular else limits.max_effort_n
            unit = "N*m" if angular else "N"
        if maximum is None:
            raise JointCommandError(
                f"joint '{command.joint}' requires a maximum {command.mode.value} limit in {unit}"
            )
        if abs(command.value) > maximum:
            raise JointCommandError(
                f"joint '{command.joint}' {command.mode.value} target {command.value} {unit} "
                f"exceeds +/-{maximum} {unit}"
            )

    def _joint_command_adapter(
        self,
        capabilities: BackendCapabilities,
    ) -> SupportsJointCommands:
        """Return the optional command protocol or report an invalid backend."""
        if not capabilities.supports_joint_commands:
            raise JointCommandError(
                f"backend '{capabilities.name}' does not support joint commands"
            )
        if not isinstance(self.adapter, SupportsJointCommands):
            raise BackendError(
                f"backend '{capabilities.name}' advertises joint commands but does not "
                "implement SupportsJointCommands"
            )
        return self.adapter

    # ------------------------------------------------------------------
    # loop
    # ------------------------------------------------------------------

    def step(
        self,
        dt_s: float,
        *,
        process_connectors: bool = True,
    ) -> tuple[Event, ...]:
        """Advance physics, ingest state, and evaluate the runtime lifecycle.

        Order matters. Docking decisions are made against the state the backend
        just reported, never against a stale snapshot, and overload releases are
        processed before new docks so a connection cannot break and re-form in
        the same step. Authored kinematic transit may set
        ``process_connectors=False`` to suppress passive capture while still
        retaining session-owned sampling and overload handling; queued connector
        commands remain pending until a later connector-processing pass.

        Args:
            dt_s: Requested advance in simulated seconds. The backend determines
                the actual interval; MuJoCo rounds to whole solver steps. Read
                ``world.time_s`` for the measured simulation time.
            process_connectors: Whether to process queued releases, detect
                connector candidates, and attempt docking after state ingestion.
                ``False`` defers those operations; overload handling still runs.

        Returns:
            Lifecycle events generated during this step, in application order.
            The backend and canonical world have also been advanced in place.

        Raises:
            BackendError: The backend rejects the interval, cannot step or
                sample its state, or fails a constraint operation. A negative
                interval is rejected by both shipped backends.
        """
        self.adapter.step(dt_s)
        snapshot = self.adapter.snapshot()
        self.world.ingest(snapshot)
        events: list[Event] = list(self._evaluate_overloads(snapshot))
        events.extend(self._evaluate_magnet_releases())
        if process_connectors:
            events.extend(self.process_docking())
        # Sliding runs after the docking pass, so connections released this
        # step are skipped (even if the same pair re-docked in this pass) and
        # new ones start sliding at the next step.
        self.surface_slides.update(self.world, self.adapter, dt_s, events)
        return tuple(events)

    def _evaluate_overloads(self, snapshot: BackendStateSnapshot) -> tuple[Event, ...]:
        """Release every connection whose measured load exceeds a declared limit.

        The whole-force ``break_force_n`` check runs first, as before. Then
        the opt-in per-axis ``break_limits`` are checked against the wrench
        resolved about connector A's docking axis. The first exceeded
        quantity is reported and the connection is released.
        """
        if not self.world.connections:
            return self.record_connection_changes(())
        forces_n = snapshot.constraint_forces_n
        events: list[Event] = []
        for connection in tuple(self.world.connections.values()):
            measured = forces_n.get(connection.constraint_handle)
            if measured is None:
                continue
            exceeded: tuple[str, float, float] | None = None
            limit = self._break_force_n(connection.connector_a, connection.connector_b)
            if limit is not None and measured > limit:
                exceeded = ("force_magnitude", measured, limit)
            else:
                exceeded = self._exceeded_axis_limit(
                    connection.connector_a,
                    connection.connector_b,
                    snapshot,
                    connection.constraint_handle,
                )
            if exceeded is None:
                continue
            quantity, value, limit_value = exceeded
            events.append(
                self.world.apply(
                    ConnectorOverloaded(
                        time_s=self.world.time_s,
                        connection_id=connection.id,
                        measured_force_n=value,
                        limit_n=limit_value,
                        released=True,
                        quantity=quantity,
                    )
                )
            )
            events.extend(self.docking.undock(self.world, self.adapter, connection.id))
        return self.record_connection_changes(tuple(events))

    def _evaluate_magnet_releases(self) -> tuple[Event, ...]:
        """Release every connection whose point side lifted its magnets past its release height.

        This is the interim rule ``docking_policy.magnet_release_height_m``,
        which stands in for the magnet force curve F(h) until Phase 5
        (docs/reference/continuous-docking.md 8.2). It is reported as
        ``ConnectorOverloaded(quantity="magnet_height")``, in metres, because
        with F(h) the same release will come from the ordinary overload path.
        It runs after the load checks, so a connection already released by
        load is not released twice.
        """
        declared = self._releases_on_magnet_height
        if declared is None:
            declared = self._releases_on_magnet_height = any(
                spec.effective_docking_policy.magnet_release_height_m is not None
                for spec in self.world.pack.hardware_catalog.connector_types.values()
            )
        if not declared:
            return ()
        events: list[Event] = []
        for connection in tuple(self.world.connections.values()):
            for connector in connection.connectors:
                lifted = magnet_release_exceeded(self.world, connector)
                if lifted is None:
                    continue
                height, threshold = lifted
                events.append(
                    self.world.apply(
                        ConnectorOverloaded(
                            time_s=self.world.time_s,
                            connection_id=connection.id,
                            measured_force_n=height,
                            limit_n=threshold,
                            released=True,
                            quantity="magnet_height",
                        )
                    )
                )
                events.extend(self.docking.undock(self.world, self.adapter, connection.id))
                break
        return self.record_connection_changes(tuple(events))

    def _exceeded_axis_limit(
        self,
        connector_a: ConnectorInstanceId,
        connector_b: ConnectorInstanceId,
        snapshot: BackendStateSnapshot,
        handle: ConstraintHandle,
    ) -> tuple[str, float, float] | None:
        cache = self._axis_limits
        if cache is None:
            cache = self._axis_limits = {}
            types = self.world.pack.hardware_catalog.connector_types
            declared = {
                type_id: spec.effective_docking_policy.break_limits
                for type_id, spec in types.items()
                if spec.effective_docking_policy.break_limits is not None
            }
            # Point-only packs that declare no break limits stay empty, so the
            # overload check costs one dictionary lookup per connection.
            if declared:
                for first in types:
                    for second in types:
                        limits = _governing_break_limits(declared.get(first), declared.get(second))
                        if limits:
                            cache[(first, second)] = limits
        if not cache:
            return None
        limits = cache.get(
            (
                self.world.connector(connector_a).connector_type_id,
                self.world.connector(connector_b).connector_type_id,
            )
        )
        if not limits:
            # Read the wrench only when needed: a backend may compute moments lazily.
            return None
        wrench = snapshot.constraint_wrenches[handle]
        axis = vec_normalize(self.world.connector(connector_a).world_docking_axis)
        # The wrench is what the connection applies to side A, and A's docking
        # axis points toward side B, so a positive F.a is the connection
        # pulling A back toward B: tension, the load that separates the pair.
        # Compression (A pressed into B) is carried by contact and never
        # counts as normal overload.
        normal = vec_dot(wrench.force_n, axis)
        measured: dict[str, float | None] = {
            "normal_force": max(normal, 0.0),
            "shear_force": vec_norm(vec_sub(wrench.force_n, vec_scale(axis, normal))),
            "bending_moment": None,
            "torsion_moment": None,
        }
        if wrench.torque_nm is not None:
            twist = vec_dot(wrench.torque_nm, axis)
            measured["torsion_moment"] = abs(twist)
            measured["bending_moment"] = vec_norm(vec_sub(wrench.torque_nm, vec_scale(axis, twist)))
        for quantity, limit in limits.items():
            value = measured[quantity]
            if value is not None and value > limit:
                return quantity, value, limit
        return None

    def _break_force_n(
        self,
        connector_a: ConnectorInstanceId,
        connector_b: ConnectorInstanceId,
    ) -> float | None:
        """Return the lower of the two declared break forces, if any.

        The weaker connector governs: a joint is only as strong as its weakest
        half.
        """
        first = self.world.connector_type(connector_a).effective_docking_policy.break_force_n
        second = self.world.connector_type(connector_b).effective_docking_policy.break_force_n
        if first is None:
            return second
        if second is None:
            return first
        return min(first, second)

    # ------------------------------------------------------------------
    # observation
    # ------------------------------------------------------------------

    def metrics(self) -> DockingMetrics:
        """Return the current modular-robot metric snapshot.

        Returns:
            Counts and docking metrics derived from the current canonical world.
        """
        return collect_metrics(self.world)

    def shutdown(self) -> None:
        """Release backend resources when the session is no longer needed.

        This delegates cleanup to the adapter. It does not emit undocking events
        or clear the retained canonical world, which can still be inspected.
        Do not continue stepping or submitting commands after cleanup.

        Raises:
            BackendError: The adapter reports a resource-cleanup failure.
        """
        self.adapter.shutdown()
