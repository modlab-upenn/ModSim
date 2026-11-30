"""Fields continuous docking added to recorded output, and the defaults they must hold.

A baseline from before continuous docking (for example ``654b35c``) records
none of these fields, so a candidate that records them at their defaults
would otherwise fail a bit-for-bit comparison on every docking case. With
``compare_runs.py --allow-added-defaults`` (on by default in
``check_refactor.sh``; ``ADDED_DEFAULTS=0`` turns it off), each listed field
is first checked to hold its default and only then dropped, on both sides.
A field holding any other value is reported as a difference, so the filter
can only hide a field's *presence*, never a change in behaviour. Nothing
else is touched.
"""

from __future__ import annotations

import re
from typing import Any

EVENT_TOKEN_DEFAULTS = {
    "alignment": "measured",
    "attachment": "None",
    "nominal_alignment_withheld": "False",
    "realization": "None",
}
"""``DockCommitted`` fields in ``trace.txt`` event lines, as the trace prints them."""

RECORD_KEY_DEFAULTS: dict[str, Any] = {
    "alignment": "measured",
    "attachment": None,
    "nominal_alignment_withheld": False,
    "realization": None,
}
"""The same fields as JSON keys of a connection or event record (one with ``connection_id``)."""

METRIC_DEFAULTS: dict[str, Any] = {"surface_slots_occupied": 0}
"""Keys of a ``metrics`` object."""

_TOKEN = re.compile(rf" ({'|'.join(EVENT_TOKEN_DEFAULTS)})=(\S+)")


class AddedFieldNotDefault(ValueError):
    """An added field holds a value other than its default: a real difference."""


def filter_trace_line(line: str) -> str:
    """Drop the added ``DockCommitted`` fields from one trace line, after checking them."""
    if "DockCommitted" not in line:
        return line
    for key, value in _TOKEN.findall(line):
        if value != EVENT_TOKEN_DEFAULTS[key]:
            raise AddedFieldNotDefault(f"DockCommitted {key}={value}, not its default")
    return _TOKEN.sub("", line)


def filter_json(value: Any) -> Any:
    """Return ``value`` with the added keys dropped, after checking them."""
    if isinstance(value, list):
        return [filter_json(item) for item in value]
    if not isinstance(value, dict):
        return value
    drop: set[str] = set()
    if "connection_id" in value:
        for key, default in RECORD_KEY_DEFAULTS.items():
            if key in value:
                if value[key] != default:
                    raise AddedFieldNotDefault(f"{key}={value[key]!r}, not its default")
                drop.add(key)
    result = {k: filter_json(v) for k, v in value.items() if k not in drop}
    metrics = result.get("metrics")
    if isinstance(metrics, dict):
        for key, default in METRIC_DEFAULTS.items():
            if key in metrics:
                if metrics[key] != default:
                    raise AddedFieldNotDefault(f"metrics.{key}={metrics[key]!r}, not its default")
                del metrics[key]
    return result
