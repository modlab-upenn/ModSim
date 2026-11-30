"""Text for connection tooltips, shared by the graph and lattice presenters.

Pure functions over model-view DTOs, so the text is testable without Qt.
"""

from __future__ import annotations

from modsim_robotics.model_views.models import LatticeFace, SurfaceAttachmentDTO
from modsim_robotics.robot_packs.schema import SurfaceRealization
from modsim_robotics.units import UnitPreferences, format_quantity

NO_FACE = "—"
"""Shown in place of a face label for a surface endpoint, which has none."""


def face_label(face: LatticeFace | None) -> str:
    """Return a lattice face label, or a dash for a surface endpoint.

    Args:
        face: Generated face identifier, or None for a continuous surface.

    Returns:
        A display label without inventing a face for a surface connector.
    """
    return NO_FACE if face is None else face


def surface_detail_lines(
    realization: SurfaceRealization | None,
    attachment: SurfaceAttachmentDTO | None,
    preferences: UnitPreferences | None = None,
) -> tuple[str, ...]:
    """Return the realisation and live attachment of a point-to-surface edge.

    Point-to-point edges have neither and give no lines.

    Args:
        realization: Actual backend realization, or None when unavailable.
        attachment: Immutable continuous attachment with canonical SI quantities.
        preferences: Display units. None retains the legacy radians/millimetres text.

    Returns:
        Human-readable lines describing the measured surface-frame attachment.
    """
    lines: list[str] = []
    if realization is not None:
        lines.append(f"Realisation: {realization.value}")
    if attachment is not None:
        x, y, z = attachment.normal_local
        lines.append(f"Normal (surface frame): ({x:+.3f}, {y:+.3f}, {z:+.3f})")
        angle_unit = "rad" if preferences is None else preferences.angle_unit
        length_unit = "mm" if preferences is None else preferences.length_unit

        def angle(value: float) -> str:
            return (
                f"{value:.3f} rad"
                if preferences is None
                else format_quantity(value, angle_unit, precision=6)
            )

        def length(value: float) -> str:
            return (
                f"{value * 1000.0:.3f} mm"
                if preferences is None
                else format_quantity(value, length_unit, precision=6)
            )

        spin = f"ψ={angle(attachment.spin_rad)}"
        if attachment.spin_reference_degenerate:
            spin += " (from y; x is degenerate here)"
        lines.append(
            f"θ={angle(attachment.polar_rad)} · φ={angle(attachment.azimuth_rad)} · {spin}"
        )
        lines.append(f"Seat gap: {length(attachment.seat_gap_m)}")
        if attachment.magnet_height_m is not None:
            lines.append(f"Magnet height: {length(attachment.magnet_height_m)}")
    return tuple(lines)
