"""Surface-frame hemisphere projections for immutable spherical attachment views."""

# pyright: reportMissingTypeStubs=false, reportUnknownArgumentType=false
# pyright: reportUnknownMemberType=false, reportUnknownVariableType=false

from __future__ import annotations

import math
from typing import Any

import pyqtgraph as pg
from PySide6.QtCore import QEvent, QObject, QPointF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QPolygonF
from PySide6.QtWidgets import (
    QComboBox,
    QFormLayout,
    QGraphicsPolygonItem,
    QLabel,
    QVBoxLayout,
    QWidget,
)

from modsim_robotics.model_views import SphericalAttachmentView
from modsim_robotics.model_views.models import SphericalAttachmentCell, SphericalSurfaceOccupancy
from modsim_robotics.units import UnitPreferences
from modsim_robotics_studio.appearance import theme_manager
from modsim_robotics_studio.connection_details import surface_detail_lines
from modsim_robotics_studio.runtime_presenter import GraphSelection, SphericalAttachmentPresentation
from modsim_robotics_studio.visual_colors import CategoryColors, visual_colors


def _project(normal: tuple[float, float, float], back: bool) -> tuple[float, float]:
    return ((1.25 - normal[0]) if back else (-1.25 + normal[0]), normal[1])


class SphericalAttachmentWidget(QWidget):
    """Show both hemispheres, occupancy, and selectable continuous attachments.

    Args:
        parent: Optional widget owner.
        category_colors: Shared point-module color allocation, or None for a local one.

    The 42/80 grid comes from the generated view. Continuous normals are drawn
    at their measured directions rather than snapped to face or vertex centres.
    Clicking an attachment emits its canonical connection ID as an edge selection.
    """

    entity_selected = Signal(str, str)

    def __init__(
        self, parent: QWidget | None = None, *, category_colors: CategoryColors | None = None
    ) -> None:
        super().__init__(parent)
        self._appearance = theme_manager()
        self._colors = category_colors or CategoryColors()
        self._units = UnitPreferences()
        self._presentation: SphericalAttachmentPresentation | None = None
        self._fingerprint: object | None = None
        self._attachment_ids: tuple[str, ...] = ()
        self._grid_counts = (0, 0)
        self._vertex_label_count = 0
        self._redraw_timer = QTimer(self)
        self._redraw_timer.setSingleShot(True)
        self._redraw_timer.timeout.connect(self._redraw)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        controls = QFormLayout()
        controls.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        self.node_combo = QComboBox()
        self.surface_combo = QComboBox()
        self.attachment_combo = QComboBox()
        for field, label in (
            (self.node_combo, "Node"),
            (self.surface_combo, "Surface"),
            (self.attachment_combo, "Attachment"),
        ):
            field.setMinimumWidth(0)
            field.setSizeAdjustPolicy(
                QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
            )
            field.setMinimumContentsLength(10)
            field.setAccessibleName(f"Spherical {label.lower()}")
            controls.addRow(label, field)
        layout.addLayout(controls)
        self.occupancy_label = QLabel("No spherical surface sample received")
        self.occupancy_label.setWordWrap(True)
        self.occupancy_label.setObjectName("Hint")
        layout.addWidget(self.occupancy_label)
        self.plot = pg.PlotWidget(background=self._appearance.theme.viewport)
        self._plot: Any = self.plot.getPlotItem()
        self._plot.hideAxis("left")
        self._plot.hideAxis("bottom")
        self._plot.setAspectLocked(True)
        self._plot.setMenuEnabled(False)
        self.plot.setToolTip(
            "Surface connector frame: +Z and -Z hemispheres. Grid cells identify directions; "
            "attachment markers retain continuous normals. Click a marker to inspect "
            "its connection. Small views label only selected attachment vertices."
        )
        self.plot.installEventFilter(self)
        layout.addWidget(self.plot, 1)
        self.detail_label = QLabel("Select an attachment to inspect normal, spin, and gap.")
        self.detail_label.setTextFormat(Qt.TextFormat.PlainText)
        self.detail_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.detail_label.setWordWrap(True)
        layout.addWidget(self.detail_label)
        self.node_combo.currentIndexChanged.connect(self._node_changed)
        self.surface_combo.currentIndexChanged.connect(self._surface_changed)
        self.attachment_combo.currentIndexChanged.connect(self._attachment_changed)
        self._appearance.changed.connect(self._redraw)

    @property
    def displayed_attachment_ids(self) -> tuple[str, ...]:
        """Return connection IDs on the currently displayed surface.

        Returns:
            Canonical connection identifiers in the generated view's order.
        """
        return self._attachment_ids

    @property
    def displayed_grid_counts(self) -> tuple[int, int]:
        """Return the full vertex and triangle counts of the displayed grid.

        Returns:
            Vertex/face catalog sizes, independent of the hemisphere projection.
        """
        return self._grid_counts

    @property
    def displayed_vertex_label_count(self) -> int:
        """Return the number of readable grid-index labels currently displayed.

        Returns:
            All vertex labels in roomy plots, or only selected ones in compact plots.
        """
        return self._vertex_label_count

    def set_units(self, preferences: UnitPreferences) -> None:
        """Update attachment readouts without changing their canonical values.

        Args:
            preferences: Local angle and length display units.
        """
        self._units = preferences
        self._redraw()

    def set_presentation(self, presentation: SphericalAttachmentPresentation) -> None:
        """Apply a sample while retaining valid node and surface choices.

        Args:
            presentation: Full immutable shell-grid view and selection state.
        """
        self._presentation = presentation
        view = presentation.view
        node = self.node_combo.currentData()
        surface_id = self.surface_combo.currentData()
        selection = presentation.selection
        if selection is not None:
            selected_surface = next(
                (
                    surface
                    for surface in view.surfaces
                    if (selection.kind == "surface" and surface.connector_id == selection.entity_id)
                    or (selection.kind == "node" and surface.module_id == selection.entity_id)
                    or any(
                        cell.connection_id == selection.entity_id for cell in surface.attachments
                    )
                ),
                None,
            )
            if selected_surface is not None:
                node, surface_id = selected_surface.module_id, selected_surface.connector_id
        self._choices(self.node_combo, tuple(sorted({s.module_id for s in view.surfaces})), node)
        self._fill_surfaces(surface_id)
        self._render()

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:
        """Repaint label density after the plot receives its actual layout size.

        Args:
            watched: Child object receiving a Qt event.
            event: Resize or other event delivered to that child.

        Returns:
            Whether the normal QWidget event filter consumed the event.
        """
        if watched is self.plot and event.type() == QEvent.Type.Resize:
            self._redraw_timer.start(0)
        return super().eventFilter(watched, event)

    @staticmethod
    def _choices(field: QComboBox, identifiers: tuple[str, ...], selected: object) -> None:
        blocked = field.blockSignals(True)
        field.clear()
        for identifier in identifiers:
            field.addItem(identifier, identifier)
        index = field.findData(selected)
        field.setCurrentIndex(index if index >= 0 else (0 if identifiers else -1))
        field.blockSignals(blocked)

    def _fill_surfaces(self, selected: object = None) -> None:
        if self._presentation is None:
            return
        self._choices(
            self.surface_combo,
            tuple(
                surface.connector_id
                for surface in self._presentation.view.surfaces
                if surface.module_id == self.node_combo.currentData()
            ),
            selected,
        )

    def _surface(self) -> SphericalSurfaceOccupancy | None:
        if self._presentation is None:
            return None
        return next(
            (
                s
                for s in self._presentation.view.surfaces
                if s.connector_id == self.surface_combo.currentData()
            ),
            None,
        )

    def _node_changed(self) -> None:
        self._fill_surfaces()
        self._render()
        if isinstance(identifier := self.node_combo.currentData(), str):
            self.entity_selected.emit("node", identifier)

    def _surface_changed(self) -> None:
        self._render()
        if isinstance(identifier := self.surface_combo.currentData(), str):
            self.entity_selected.emit("surface", identifier)

    def _attachment_changed(self) -> None:
        if isinstance(identifier := self.attachment_combo.currentData(), str):
            self.entity_selected.emit("edge", identifier)

    def _clicked(self, _item: object, points: list[Any], _event: object = None) -> None:
        if points:
            self.entity_selected.emit("edge", str(points[0].data()))

    def _redraw(self) -> None:
        self._fingerprint = None
        self._render()

    def _render(self) -> None:
        presentation = self._presentation
        if presentation is None:
            return
        surface = self._surface()
        view = presentation.view
        selected = presentation.selection
        self._grid_counts = len(view.vertices_local), len(view.faces)
        self._attachment_ids = (
            () if surface is None else tuple(c.connection_id for c in surface.attachments)
        )
        previous = self.attachment_combo.currentData()
        if selected is not None and selected.kind == "edge":
            previous = selected.entity_id
        self._choices(self.attachment_combo, self._attachment_ids, previous)
        cell = (
            None
            if surface is None
            else next(
                (
                    c
                    for c in surface.attachments
                    if c.connection_id == self.attachment_combo.currentData()
                ),
                None,
            )
        )
        self.occupancy_label.setText(
            "No spherical surface connectors in this sample."
            if surface is None
            else f"{surface.connector_id} · "
            f"{len(surface.attachments)}/{surface.capacity} attachments · "
            f"{len(view.vertices_local)} vertices / {len(view.faces)} triangles"
        )
        self.detail_label.setText(self._details(view, surface, cell))
        compact = self.plot.height() < 12 * self.fontMetrics().height()
        fingerprint = (
            view.vertices_local,
            view.faces,
            surface,
            selected,
            presentation.show_labels,
            self._units,
            self._appearance.theme.id,
            compact,
        )
        if fingerprint == self._fingerprint:
            return
        self._fingerprint = fingerprint
        self._plot.clear()
        theme = self._appearance.theme
        self.plot.setBackground(theme.viewport)
        colors = visual_colors(theme.id)
        for back, title in ((False, "+Z hemisphere"), (True, "-Z hemisphere")):
            if compact:
                title = "-Z" if back else "+Z"
            center = 1.25 if back else -1.25
            circle = tuple(
                (center + math.cos(i * math.pi / 40), math.sin(i * math.pi / 40)) for i in range(81)
            )
            self._plot.addItem(
                pg.PlotCurveItem(
                    x=[p[0] for p in circle],
                    y=[p[1] for p in circle],
                    pen=pg.mkPen(theme.control_border),
                )
            )
            label = pg.TextItem(title, color=theme.text, anchor=(0.5, 0))
            label.setPos(center, -1.1)
            self._plot.addItem(label)
        occupied = set() if surface is None else {c.face_index for c in surface.attachments}
        occupied_color = QColor(colors["cyan"])
        occupied_color.setAlpha(55)
        for face in view.faces:
            back = face.centroid_local[2] < 0
            polygon = QGraphicsPolygonItem(
                QPolygonF(
                    [
                        QPointF(*_project(view.vertices_local[index], back))
                        for index in face.vertices
                    ]
                )
            )
            polygon.setPen(pg.mkPen(theme.grid))
            polygon.setBrush(pg.mkBrush(occupied_color if face.index in occupied else "#00000000"))
            polygon.setToolTip(f"Triangle {face.index} · vertices {face.vertices}")
            self._plot.addItem(polygon)
        vertices = []
        self._vertex_label_count = 0
        for index, vertex in enumerate(view.vertices_local):
            position = _project(vertex, vertex[2] < 0)
            vertices.append({"pos": position, "data": index})
            if presentation.show_labels and (
                not compact
                or (
                    cell is not None
                    and selected == GraphSelection("edge", cell.connection_id)
                    and index == cell.vertex_index
                )
            ):
                label = pg.TextItem(str(index), color=theme.muted, anchor=(0.5, 1))
                label.setPos(*position)
                self._plot.addItem(label)
                self._vertex_label_count += 1
        self._plot.addItem(
            pg.ScatterPlotItem(spots=vertices, size=4, pen=None, brush=pg.mkBrush(theme.muted))
        )
        if surface is not None:
            self._colors.prepare(c.point_module for c in surface.attachments)
            spots = []
            for attachment in surface.attachments:
                chosen = selected == GraphSelection("edge", attachment.connection_id)
                color = (
                    colors["magenta"]
                    if chosen
                    else self._colors.color(attachment.point_module, theme.id)
                )
                position = _project(attachment.normal_local, attachment.normal_local[2] < 0)
                spots.append(
                    {
                        "pos": position,
                        "data": attachment.connection_id,
                        "size": 16 if chosen else 12,
                        "symbol": "d",
                        "brush": pg.mkBrush(color),
                        "pen": pg.mkPen(theme.text, width=2),
                    }
                )
                self._plot.addItem(
                    pg.PlotCurveItem(
                        x=[position[0], 1.25 if attachment.normal_local[2] < 0 else -1.25],
                        y=[position[1], 0],
                        pen=pg.mkPen(color, width=1),
                    )
                )
            markers = pg.ScatterPlotItem(spots=spots, hoverable=True)
            markers.setZValue(10)
            markers.sigClicked.connect(self._clicked)
            self._plot.addItem(markers)
        self._plot.setRange(xRange=(-2.4, 2.4), yRange=(-1.4, 1.2), padding=0.04)

    def _details(
        self,
        view: SphericalAttachmentView,
        surface: SphericalSurfaceOccupancy | None,
        cell: SphericalAttachmentCell | None,
    ) -> str:
        if surface is None or cell is None:
            return (
                "No active attachments on this surface. "
                "Normals are expressed in its connector frame."
            )
        references = sum(
            other.point_module == cell.point_module and other_surface.module_id == surface.module_id
            for other_surface in view.surfaces
            for other in other_surface.attachments
        )
        return "\n".join(
            (
                f"{cell.connection_id} · {cell.point_connector} · "
                f"triangle {cell.face_index} / vertex {cell.vertex_index}",
                f"Node-strut attachment references: {references}",
                *surface_detail_lines(cell.realization, cell.attachment, self._units),
            )
        )
