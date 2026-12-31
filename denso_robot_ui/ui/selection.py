"""Selecting and deleting things in the 3D / 2D view (user, 2026-12-31): workspace objects, the
paper sheet, points (Points tab), surfaces and their points (Surface tab).

A click selects what is under it: a point first, then a workspace object, the paper, a surface;
nothing there clears the selection. One thing is selected at a time; its own tab shows it too, and a
row chosen in a tab is highlighted in the view. Del deletes it, Ctrl+Z brings back the last deleted
one, Esc clears the selection. The View panel shows or hides each surface on its own."""
from __future__ import annotations

import logging

from PySide6.QtCore import Qt
from PySide6.QtGui import QKeySequence


class SelectionMixin:
    """Mixed into UltraWindow. `picked`: ("point", row), ("surface", surface), ("surface_point",
    surface, point), ("paper",) or None; a workspace object is the Plotter's `selected`."""

    def _connect_selection(self):
        self._undo_deleted = []
        self._picking = False
        view = self.robot_view.view
        view.click_handler, view.key_handler = self.handle_view_click, self.handle_view_key
        self.points_table.cellClicked.connect(lambda row, _column: self.pick(("point", row)))
        self.surface_tab.picked.connect(
            lambda surface, point: self.pick(("surface_point", surface, point) if point is not None
                                             else ("surface", surface)))
        self.robot_view.panel.instance_clicked.connect(self._toggle_instance)
        self.robot_view.panel.instances_shown.connect(self._show_all_surfaces)
        self._shown_before = []  # The surfaces the group's eye hid.

    @property
    def picked(self):
        return self.robot_view.picked

    def pick(self, item):
        """Select `item` (None: nothing), in the view and in its tab."""
        if self._picking:
            return
        self._picking = True
        try:
            if item is not None and self.plotter.selected is not None:
                self.plotter.select_object(None)
            self.robot_view.set_picked(item)
            kind = item[0] if item else None
            if kind == "point" and self.points_tab.selected_row() != item[1]:
                self.points_table.selectRow(item[1])
            elif kind in ("surface", "surface_point"):
                self.surface_tab.select(*item[1:])
            self.plotter.mark_paper(kind == "paper")
        finally:
            self._picking = False
        self.show_instances()

    def object_selected(self):
        """The Plotter selected a workspace object: nothing else is."""
        if not self._picking and self.picked is not None:
            self.pick(None)

    def _check_picked(self):
        """Drop a selection whose thing is gone."""
        item = self.picked
        if item is None:
            return
        gone = (item[0] == "point" and item[1] >= self.points_table.rowCount()
                or item[0] in ("surface", "surface_point") and item[1] not in self.surface_tab.surfaces
                or item[0] == "surface_point" and item[2] not in item[1].points
                or item[0] == "paper" and self.plotter.paper_outline() is None)
        if gone:
            self.pick(None)

    # ----- The view -----
    def handle_view_click(self, ev):
        plotter, x, y = self.plotter, ev.position().x(), ev.position().y()
        item = self.robot_view.marker_at(x, y)
        if item is None and not plotter._locked() and plotter.objects:
            obj = plotter._object_under(ev)
            if obj is not None:
                self.pick(None)
                plotter.select_object(obj)
                return
        if item is None and plotter.on_paper(ev):
            item = ("paper",)
        if item is None:
            surface = self.robot_view.surface_at(x, y)
            item = ("surface", surface) if surface is not None else None
        if item is None and not plotter._locked():
            plotter.select_object(None)
        self.pick(item)

    def handle_view_key(self, ev):
        """Del, Ctrl+Z and Esc in the view; True when used."""
        if ev.key() == Qt.Key_Delete:
            return self.delete_picked()
        if ev.matches(QKeySequence.Undo):
            return self.undo_delete()
        if ev.key() == Qt.Key_Escape and self.picked is not None:
            self.pick(None)
            return True
        return self.plotter.handle_view_key(ev)

    # ----- Deleting -----
    def deleted(self, bring_back):
        """Something was deleted: `bring_back()` undoes it (False when it no longer can)."""
        if hasattr(self, "_undo_deleted"):
            self._undo_deleted.append(bring_back)
            self.pick(None)

    def delete_picked(self):
        item = self.picked
        if self.plotter._locked() or self.sequence is not None:
            self.message("Not deleted: stop the run first", logging.WARNING)
            return True
        if item is None:
            return self.plotter.selected is not None and self.plotter.remove_object()
        if item[0] == "point":
            self.points_table.selectRow(item[1])
            self.points_tab.delete_selected()
        elif item[0] == "paper":
            self.plotter.remove_paper()
        else:
            self.surface_tab.select(*item[1:])
            if item[0] == "surface":
                self.surface_tab.delete_surface(ask=False)
                if item[1].fixed:
                    return True  # Still there, still selected.
            else:
                self.surface_tab.delete_point()
        self.pick(None)
        return True

    def undo_delete(self):
        """Bring back the last deleted thing."""
        if self.plotter._locked():
            return False
        while self._undo_deleted:
            if self._undo_deleted.pop()():
                return True
        return False

    # ----- View panel: each surface on its own -----
    def show_instances(self):
        picked = self.picked
        self.robot_view.panel.set_instances("surfaces", [
            {"key": index, "label": surface.name, "visible": surface.visible,
             "selected": picked is not None and picked[0] in ("surface", "surface_point") and picked[1] is surface}
            for index, surface in enumerate(self.surface_tab.surfaces)])

    def _toggle_instance(self, _group, key):
        surface = self.surface_tab.surfaces[key]
        surface.visible = not surface.visible
        self.robot_view.set_surfaces(self.surface_tab.view_data())
        self.show_instances()

    def _show_all_surfaces(self, _group, show):
        """The Surfaces eye: hide them all, or bring back those it hid (all, if none are known)."""
        surfaces = self.surface_tab.surfaces
        if show:
            back = [s for s in surfaces if s in self._shown_before] or surfaces
        else:
            self._shown_before, back = [s for s in surfaces if s.visible], []
        for surface in surfaces:
            surface.visible = surface in back
        self.robot_view.set_surfaces(self.surface_tab.view_data())
        self.show_instances()
