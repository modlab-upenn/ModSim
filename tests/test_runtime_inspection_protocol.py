"""Strict, transport-neutral Runtime Inspector protocol tests."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, cast

import pytest
from pydantic import TypeAdapter, ValidationError

from modsim_robotics.model_views import CubicLatticeView
from modsim_robotics.runtime import (
    ReconfigurationPhase,
    ReconfigurationStatus,
    RuntimeDemo,
    RuntimeInspectorConfig,
    RuntimeInspectorRunner,
)
from modsim_robotics.runtime.inspection import RuntimeInspectorFrame, RuntimeModelView
from modsim_robotics.runtime.inspection_protocol import (
    MAX_RUNTIME_MESSAGE_BYTES,
    RUNTIME_PROTOCOL_PREFIX,
    RuntimeError,
    RuntimeFinished,
    RuntimeFinishedReason,
    RuntimeFrame,
    RuntimeHello,
    RuntimeInitialize,
    RuntimePlaybackState,
    RuntimeProtocolError,
    RuntimeProtocolFramer,
    RuntimeSetPaused,
    RuntimeStatus,
    RuntimeStop,
    decode_runtime_message,
    encode_runtime_message,
)

_ROOT = Path(__file__).resolve().parents[1]
_MBLOCKS_PACK_PATH = _ROOT / "examples" / "robot_packs" / "mblocks_3d"


@pytest.fixture(scope="module", params=("topology", "lattice"))
def frame_message(request: pytest.FixtureRequest) -> RuntimeFrame:
    lattice = request.param == "lattice"
    runner = RuntimeInspectorRunner.create(
        RuntimeInspectorConfig(
            pack_path=(
                _MBLOCKS_PACK_PATH
                if lattice
                else _ROOT / "examples" / "robot_packs" / "generic_cube"
            ),
            demo=RuntimeDemo.MBLOCKS_FIVE_MODULE_PIVOT if lattice else RuntimeDemo.DOCK,
            backend="mock",
        )
    )
    try:
        return RuntimeFrame(frame=runner.frame())
    finally:
        runner.shutdown()


def _message_document(message: RuntimeFrame) -> dict[str, Any]:
    return cast(dict[str, Any], json.loads(message.model_dump_json()))


def _document_line(document: dict[str, Any], *, version: int = 4) -> bytes:
    return f"MODSIM_RUNTIME/{version} ".encode() + json.dumps(document).encode() + b"\n"


def _lattice_planning_document(frame: dict[str, Any]) -> dict[str, Any]:
    source = frame["view"]["source"]
    return {
        "time_s": source["world_time_s"],
        "sample_sequence": source["sample_sequence"],
        "topology_revision": source["topology_revision"],
        "plan_revision": 1,
        "goal": {"id": "line", "cells": [[0, 0], [1, 0]]},
        "anchor": "a",
        "origin_world_m": [0.0, 0.0, 0.0],
        "frame_yaw_rad": 0.0,
        "blocks": [{"id": "a", "cell": [0, 0]}, {"id": "b", "cell": [1, 0]}],
    }


def test_protocol_round_trips_every_message_and_nested_path(
    example_pack_dir: Path,
) -> None:
    config = RuntimeInspectorConfig(
        pack_path=example_pack_dir,
        demo=RuntimeDemo.DOCK_UNDOCK,
        backend="mock",
        viewer_enabled=True,
        real_time_factor=4.0,
    )
    runner = RuntimeInspectorRunner.create(config)
    try:
        frame = runner.frame()
    finally:
        runner.shutdown()

    messages = (
        RuntimeHello(),
        RuntimeInitialize(config=config),
        RuntimeSetPaused(paused=True),
        RuntimePlaybackState(paused=True),
        RuntimeStop(),
        RuntimeStatus(message="Loading"),
        RuntimeFrame(frame=frame),
        RuntimeError(message="Backend failed"),
        RuntimeFinished(reason=RuntimeFinishedReason.VIEWER_CLOSED),
    )

    decoded = tuple(decode_runtime_message(encode_runtime_message(message)) for message in messages)

    assert decoded == messages
    initialize = decoded[1]
    assert isinstance(initialize, RuntimeInitialize)
    assert isinstance(initialize.config.pack_path, Path)
    assert initialize.config.viewer_enabled
    assert initialize.config.real_time_factor == pytest.approx(4.0)
    assert initialize.config.demo is RuntimeDemo.DOCK_UNDOCK
    transported = next(message for message in decoded if isinstance(message, RuntimeFrame))
    assert isinstance(transported, RuntimeFrame)
    assert transported.frame == frame


def test_protocol_defaults_a_legacy_initialize_without_real_time_factor(
    example_pack_dir: Path,
) -> None:
    encoded = encode_runtime_message(
        RuntimeInitialize(
            config=RuntimeInspectorConfig(
                pack_path=example_pack_dir,
                backend="mock",
            )
        )
    )
    document = json.loads(encoded.removeprefix(RUNTIME_PROTOCOL_PREFIX.encode()).decode())
    assert document["config"].pop("real_time_factor") == 1.0
    legacy = (
        RUNTIME_PROTOCOL_PREFIX.encode()
        + json.dumps(document, separators=(",", ":")).encode()
        + b"\n"
    )

    decoded = decode_runtime_message(legacy)

    assert isinstance(decoded, RuntimeInitialize)
    assert decoded.config.real_time_factor == 1.0


def test_reconfiguration_status_round_trips_as_a_strict_runtime_frame(
    example_pack_dir: Path,
) -> None:
    runner = RuntimeInspectorRunner.create(
        RuntimeInspectorConfig(pack_path=example_pack_dir, backend="mock")
    )
    try:
        base_frame = runner.frame()
    finally:
        runner.shutdown()
    status = ReconfigurationStatus(
        phase=ReconfigurationPhase.APPROACHING,
        time_s=2.0,
        plan_id=RuntimeDemo.SMORES_DRIVER_TO_SNAKE.value,
        plan_name="SMORES-EP Driver to Snake",
        action_index=1,
        action_count=4,
        detail="Moving module 7 toward module_6/pan",
    )
    message = RuntimeFrame(frame=base_frame.model_copy(update={"scenario": status}))

    encoded = encode_runtime_message(message)
    decoded = decode_runtime_message(encoded)

    assert isinstance(decoded, RuntimeFrame)
    assert isinstance(decoded.frame.scenario, ReconfigurationStatus)
    assert decoded.frame.scenario == status
    assert decoded.frame.scenario.phase is ReconfigurationPhase.APPROACHING

    document = json.loads(encoded.removeprefix(RUNTIME_PROTOCOL_PREFIX.encode()).decode())
    document["frame"]["scenario"]["action_index"] = "1"
    malformed = (
        RUNTIME_PROTOCOL_PREFIX.encode()
        + json.dumps(document, separators=(",", ":")).encode()
        + b"\n"
    )
    with pytest.raises(RuntimeProtocolError, match="invalid runtime protocol"):
        decode_runtime_message(malformed)


def test_protocol_round_trips_a_concrete_cubic_lattice_frame() -> None:
    runner = RuntimeInspectorRunner.create(
        RuntimeInspectorConfig(
            pack_path=_MBLOCKS_PACK_PATH,
            demo=RuntimeDemo.MBLOCKS_FIVE_MODULE_PIVOT,
            backend="mock",
            duration_s=0.01,
            dt_s=0.01,
        )
    )
    try:
        frame = runner.frame()
    finally:
        runner.shutdown()

    decoded = decode_runtime_message(encode_runtime_message(RuntimeFrame(frame=frame)))

    assert isinstance(decoded, RuntimeFrame)
    assert isinstance(decoded.frame.view, CubicLatticeView)
    assert isinstance(frame.view, CubicLatticeView)
    assert decoded.frame == frame
    assert decoded.frame.view.orientation_catalog == frame.view.orientation_catalog


def test_protocol_framer_preserves_fragmented_message_order() -> None:
    encoded = b"".join(
        (
            encode_runtime_message(RuntimeHello()),
            encode_runtime_message(RuntimeSetPaused(paused=True)),
            encode_runtime_message(RuntimePlaybackState(paused=True)),
            encode_runtime_message(RuntimeStatus(message="Ready")),
            encode_runtime_message(RuntimeFinished(reason=RuntimeFinishedReason.COMPLETED)),
        )
    )
    framer = RuntimeProtocolFramer()

    first = framer.feed(encoded[:7])
    second = framer.feed(encoded[7:-4])
    third = framer.feed(encoded[-4:])

    assert first == ()
    assert [type(message) for message in second + third] == [
        RuntimeHello,
        RuntimeSetPaused,
        RuntimePlaybackState,
        RuntimeStatus,
        RuntimeFinished,
    ]
    assert framer.buffered_bytes == 0
    assert framer.finish() == ()


@pytest.mark.parametrize("kind", ("set_paused", "playback_state"))
def test_protocol_pause_state_requires_a_strict_boolean(kind: str) -> None:
    malformed = (
        RUNTIME_PROTOCOL_PREFIX.encode()
        + json.dumps(
            {"protocol_version": 4, "kind": kind, "paused": 1},
            separators=(",", ":"),
        ).encode()
        + b"\n"
    )

    with pytest.raises(RuntimeProtocolError, match="invalid runtime protocol"):
        decode_runtime_message(malformed)


@pytest.mark.parametrize(
    "record, expected",
    [
        (b'MODSIM_RUNTIME/2 {"protocol_version":2,"kind":"hello"}\n', "must begin"),
        (b'{"protocol_version":4,"kind":"hello"}\n', "must begin"),
        (
            b'MODSIM_RUNTIME/4 {"protocol_version":3,"kind":"hello"}\n',
            "invalid runtime protocol",
        ),
        (
            b'MODSIM_RUNTIME/4 {"protocol_version":4,"kind":"hello","extra":1}\n',
            "invalid runtime protocol",
        ),
        (b'MODSIM_RUNTIME/4 {"protocol_version":4,"kind":"hello"}', "end with"),
    ],
)
def test_protocol_rejects_malformed_or_unsupported_records(
    record: bytes,
    expected: str,
) -> None:
    with pytest.raises(RuntimeProtocolError, match=expected):
        decode_runtime_message(record)


def test_legacy_v3_hello_upgrades_to_the_current_protocol() -> None:
    message = decode_runtime_message(b'MODSIM_RUNTIME/3 {"protocol_version":3,"kind":"hello"}\n')
    assert message == RuntimeHello()
    assert message.protocol_version == 4


def test_protocol_framer_bounds_unterminated_input_and_rejects_eof_fragment() -> None:
    framer = RuntimeProtocolFramer()
    with pytest.raises(RuntimeProtocolError, match="exceeds"):
        framer.feed(b"x" * MAX_RUNTIME_MESSAGE_BYTES)
    assert framer.buffered_bytes == 0

    framer.feed(b"MODSIM_RUNTIME/4 ")
    with pytest.raises(RuntimeProtocolError, match="unterminated"):
        framer.finish()
    assert framer.buffered_bytes == 0


@pytest.mark.parametrize("tag", ("explicit", "omitted", "whitespace"))
def test_frame_view_selection_preserves_defaults_and_normalization(
    frame_message: RuntimeFrame,
    tag: str,
) -> None:
    document = _message_document(frame_message)
    view = document["frame"]["view"]
    if tag == "omitted":
        del view["view_type"]
    elif tag == "whitespace":
        view["view_type"] = f" \t{view['view_type']} \t"

    decoded = decode_runtime_message(_document_line(document))

    assert decoded == frame_message
    assert isinstance(decoded, RuntimeFrame)
    assert type(decoded.frame) is RuntimeInspectorFrame
    assert type(decoded.frame.view) is type(frame_message.frame.view)
    with pytest.raises(ValidationError, match="frozen_instance"):
        decoded.frame.backend_name = "changed"
    with pytest.raises(ValidationError, match="frozen_instance"):
        decoded.frame.view.name = "changed"


@pytest.mark.parametrize("omit_tag", (False, True))
def test_frame_view_selection_preserves_strict_python_validation(
    frame_message: RuntimeFrame,
    omit_tag: bool,
) -> None:
    original = frame_message.frame
    view = dict(original.view)
    if omit_tag:
        del view["view_type"]

    decoded = RuntimeInspectorFrame.model_validate({**dict(original), "view": view})

    assert decoded == original
    assert type(decoded.view) is type(original.view)
    view["directed"] = 0
    with pytest.raises(ValidationError, match="valid boolean"):
        RuntimeInspectorFrame.model_validate({**dict(original), "view": view})


def test_frame_view_json_schema_preserves_the_original_union_alternatives() -> None:
    original = TypeAdapter(RuntimeModelView).json_schema()
    frame_schema = RuntimeInspectorFrame.model_json_schema()

    # The dispatch fallback overlaps both concrete branches. Emitting oneOf
    # would reject valid inputs; the external schema must remain the original
    # anyOf, including shapes where the default view_type is omitted.
    assert frame_schema["properties"]["view"] == {
        "title": "View",
        "anyOf": original["anyOf"],
    }
    for name, definition in original["$defs"].items():
        assert frame_schema["$defs"][name] == definition


@pytest.mark.parametrize(
    "path, value, expected",
    (
        (("view", "view_type"), "unknown", "view_type"),
        (("view", "view_type"), True, "view_type"),
        (("view", "directed"), True, "must be undirected"),
        (("view", "allows_parallel_edges"), False, "preserve parallel connections"),
        (("view", "source", "sample_sequence"), True, "valid integer"),
        (("view", "source", "sample_sequence"), 1.0, "valid integer"),
        (("view", "nodes", 0, "world_position_m", 0), True, "valid number"),
        (("view", "nodes", 0, "world_position_m", 0), float("inf"), "finite number"),
        (("view", "nodes", 0, "unexpected"), "extra", "Extra inputs"),
        (("metrics", "module_count_total"), True, "valid integer"),
        (("event_start_sequence",), True, "valid integer"),
        (("next_event_sequence",), 1, "contiguous inspector event interval"),
        (("event_start_sequence",), 1_000_000, "must not precede"),
    ),
)
def test_frame_view_selection_preserves_nested_validation(
    frame_message: RuntimeFrame,
    path: tuple[str | int, ...],
    value: object,
    expected: str,
) -> None:
    document = _message_document(frame_message)
    target = document["frame"]
    for key in path[:-1]:
        target = target[key]
    target[path[-1]] = value

    with pytest.raises(RuntimeProtocolError, match=expected):
        decode_runtime_message(_document_line(document))


def test_lattice_frame_keeps_cross_field_orientation_validator(
    frame_message: RuntimeFrame,
) -> None:
    if not isinstance(frame_message.frame.view, CubicLatticeView):
        return
    document = _message_document(frame_message)
    document["frame"]["view"]["nodes"][0]["orientation_id"] = "mismatched"

    with pytest.raises(RuntimeProtocolError, match="does not match its catalog index"):
        decode_runtime_message(_document_line(document))


@pytest.mark.parametrize("version", (3, 4))
def test_frame_event_deltas_round_trip_without_losing_cursor_rows(
    frame_message: RuntimeFrame,
    version: int,
) -> None:
    document = _message_document(frame_message)
    document["protocol_version"] = version
    frame = document["frame"]
    frame["event_start_sequence"] = 8
    frame["next_event_sequence"] = 10
    frame["events"] = [
        {"sequence": 8, "time_s": 0.0, "kind": "DockCommitted"},
        {"sequence": 9, "time_s": 0.0, "kind": "AssemblyMerged"},
    ]

    decoded = decode_runtime_message(_document_line(document, version=version))

    assert isinstance(decoded, RuntimeFrame)
    assert decoded.protocol_version == 4
    assert decoded.frame.event_start_sequence == 8
    assert decoded.frame.next_event_sequence == 10
    assert tuple(row.sequence for row in decoded.frame.events) == (8, 9)
    assert decode_runtime_message(encode_runtime_message(decoded)) == decoded
    frame["events"].reverse()
    with pytest.raises(RuntimeProtocolError, match="contiguous inspector event interval"):
        decode_runtime_message(_document_line(document, version=version))


@pytest.mark.parametrize("version", (3, 4))
def test_protocol_rejects_a_huge_cursor_gap_without_materializing_missing_rows(
    frame_message: RuntimeFrame,
    version: int,
) -> None:
    document = _message_document(frame_message)
    document["protocol_version"] = version
    document["frame"].update(events=[], event_start_sequence=0, next_event_sequence=10**30)

    with pytest.raises(RuntimeProtocolError, match="contiguous inspector event interval"):
        decode_runtime_message(_document_line(document, version=version))


@pytest.mark.parametrize("version", (3, 4))
def test_protocol_accepts_huge_absolute_cursors_for_a_small_contiguous_delta(
    frame_message: RuntimeFrame,
    version: int,
) -> None:
    document = _message_document(frame_message)
    document["protocol_version"] = version
    start = 10**30
    document["frame"].update(
        events=[
            {"sequence": start, "time_s": 0.0, "kind": "DockCommitted"},
            {"sequence": start + 1, "time_s": 0.0, "kind": "AssemblyMerged"},
        ],
        event_start_sequence=start,
        next_event_sequence=start + 2,
    )

    decoded = decode_runtime_message(_document_line(document, version=version))

    assert isinstance(decoded, RuntimeFrame)
    assert decoded.frame.event_start_sequence == start
    assert decoded.frame.next_event_sequence == start + 2
    assert tuple(row.sequence for row in decoded.frame.events) == (start, start + 1)
    assert decode_runtime_message(encode_runtime_message(decoded)) == decoded


def test_frame_view_selection_keeps_planner_and_nested_model_validators(
    frame_message: RuntimeFrame,
) -> None:
    document = _message_document(frame_message)
    planning = _lattice_planning_document(document["frame"])
    document["frame"]["lattice_planning"] = planning
    assert isinstance(decode_runtime_message(_document_line(document)), RuntimeFrame)

    planning["sample_sequence"] += 1
    with pytest.raises(RuntimeProtocolError, match="share a world sample"):
        decode_runtime_message(_document_line(document))
    planning["sample_sequence"] -= 1
    planning["goal"]["cells"] = [[0, 0], [0, 0]]
    with pytest.raises(RuntimeProtocolError, match="goal cells must be unique"):
        decode_runtime_message(_document_line(document))


def test_legacy_planner_units_upgrade_before_strict_nested_json_validation(
    frame_message: RuntimeFrame,
) -> None:
    document = _message_document(frame_message)
    document["protocol_version"] = 3
    planning = _lattice_planning_document(document["frame"])
    planning.update(planning_ms=25.0, flywheel_rpm=60.0, pivot_angle_deg=90.0)
    document["frame"]["lattice_planning"] = planning

    decoded = decode_runtime_message(_document_line(document, version=3))

    assert isinstance(decoded, RuntimeFrame)
    snapshot = decoded.frame.lattice_planning
    assert snapshot is not None
    assert snapshot.planning_time_s == pytest.approx(0.025)
    assert snapshot.flywheel_angular_velocity_rad_s == pytest.approx(2 * 3.141592653589793)
    assert snapshot.pivot_angle_rad == pytest.approx(3.141592653589793 / 2)
    assert snapshot.goal.cells == ((0, 0), (1, 0))
    assert decode_runtime_message(encode_runtime_message(decoded)) == decoded

    planning["planning_time_s"] = 0.025
    with pytest.raises(RuntimeProtocolError, match="both planning_ms and planning_time_s"):
        decode_runtime_message(_document_line(document, version=3))
    del planning["planning_time_s"]
    planning["planning_ms"] = True
    with pytest.raises(RuntimeProtocolError, match="not a boolean or string"):
        decode_runtime_message(_document_line(document, version=3))


@pytest.mark.parametrize("container", ("bytes", "bytearray", "memoryview", "str"))
def test_protocol_accepts_crlf_and_all_documented_input_containers(container: str) -> None:
    line = encode_runtime_message(RuntimeStatus(message="réady\nnext"))[:-1] + b"\r\n"
    supplied: bytes | bytearray | memoryview | str = line
    if container == "bytearray":
        supplied = bytearray(line)
    elif container == "memoryview":
        supplied = memoryview(line)
    elif container == "str":
        supplied = line.decode()

    assert decode_runtime_message(supplied) == RuntimeStatus(message="réady\nnext")


@pytest.mark.parametrize(
    "line, expected",
    (
        (b"MODSIM_RUNTIME/4 \n", "empty JSON payload"),
        (b"MODSIM_RUNTIME/4 \r\n", "empty JSON payload"),
        (b'MODSIM_RUNTIME/4 {"kind":"hello"}\r\r\n', "exactly one line"),
        (b'MODSIM_RUNTIME/4 {"kind":"hello"}\n\n', "exactly one line"),
        (b'MODSIM_RUNTIME/4 {"kind":"hello","x":"\xff"}\n', "invalid runtime protocol"),
        ("MODSIM_RUNTIME/4 \ud800\n", "not valid UTF-8"),
    ),
)
def test_protocol_rejects_invalid_line_endings_and_utf8(line: bytes | str, expected: str) -> None:
    with pytest.raises(RuntimeProtocolError, match=expected):
        decode_runtime_message(line)


def test_protocol_message_limit_includes_prefix_and_newline(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from modsim_robotics.runtime import inspection_protocol

    message = RuntimeStatus(message="At the boundary")
    line = encode_runtime_message(message)
    monkeypatch.setattr(inspection_protocol, "MAX_RUNTIME_MESSAGE_BYTES", len(line))
    assert encode_runtime_message(message) == line
    assert decode_runtime_message(line) == message
    monkeypatch.setattr(inspection_protocol, "MAX_RUNTIME_MESSAGE_BYTES", len(line) - 1)
    with pytest.raises(RuntimeProtocolError, match="protocol limit"):
        encode_runtime_message(message)
    with pytest.raises(RuntimeProtocolError, match="protocol limit"):
        decode_runtime_message(line)
