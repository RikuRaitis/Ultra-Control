"""Tools: tool folders (robot/tool.py), the Tool tab, the 3D view and the collision check."""
import json
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np
import trimesh
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from denso_robot_ui import config
from denso_robot_ui.robot.collision import TOOL_BOX_MM, SelfCollisionChecker
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.robot.motion import MotionRejected
from denso_robot_ui.robot.tool import (DEFAULT_TOOL, FormulaError, anchor_tcp_mm, Parameter, Part, Tool, ToolError,
                                       apply_formulas, collision_shapes_mm, evaluate, load_tool, path_setting, tool_folders,
                                       placement_matrix, save_tool, tool_meshes)
from denso_robot_ui.tests import make_test_tool
from denso_robot_ui.ui.robot_model import VP6242Model
from denso_robot_ui.ui.tool_tab import ToolTab, short_names
from denso_robot_ui.ui.ultra_window import UltraWindow

PLOTTING = [-4.7, 96.5, 66.6, 10.8, 95.0, -176.9]  # Pen down on the paper, wrist bent 95°.


def write_box(folder, name, extents, center=(0.0, 0.0, 0.0)):
    """An STL box (mm) centred at `center`."""
    mesh = trimesh.creation.box(extents=extents)
    mesh.apply_translation(center)
    mesh.export(Path(folder) / name)


class ToolFolderTests(unittest.TestCase):
    def setUp(self):
        self.folder = Path(tempfile.mkdtemp(prefix="tool_test_"))

    def test_round_trip(self):
        tool = Tool(self.folder, "Pen", [1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [10.0, 20.0, 30.0],
                    [Part("a.stl", [1, 2, 3], [0, 90, 0], [1, 2, 0.5], "#ff0000", False)],
                    {**TOOL_BOX_MM, "z": 12.0})
        save_tool(tool)
        loaded = load_tool(self.folder)
        self.assertEqual(loaded.to_json(), tool.to_json())
        self.assertEqual(loaded.folder, self.folder.resolve())
        self.assertFalse(any(p.suffix == ".tmp" for p in self.folder.iterdir()))  # Atomic replace.

    def test_folder_without_tool_json_gets_one_with_its_3d_files(self):
        write_box(self.folder, "b.STL", (10, 10, 10))
        write_box(self.folder, "a.stl", (10, 10, 10))
        (self.folder / "notes.txt").write_text("x")
        tool = load_tool(self.folder)
        self.assertEqual([part.file for part in tool.parts], ["a.stl", "b.STL"])
        self.assertEqual(tool.name, self.folder.name)
        self.assertTrue((self.folder / "tool.json").exists())

    def test_bad_files_are_refused(self):
        with self.assertRaises(ToolError):
            load_tool(self.folder / "missing")
        path = self.folder / "tool.json"
        for text in ("{", "[]", '{"tcp_mm": [1, 2]}', '{"parts": [{"file": "../x.stl"}]}',
                     '{"parts": [{"file": "x.stl", "scale": [0, 1, 1]}]}', '{"box_mm": {"z": "high"}}'):
            path.write_text(text, encoding="utf-8")
            with self.assertRaises(ToolError, msg=text):
                load_tool(self.folder)

    def test_missing_part_file_is_named(self):
        save_tool(Tool(self.folder, "T", parts=[Part("gone.stl")]))
        with self.assertRaisesRegex(ToolError, "gone.stl"):
            tool_meshes(load_tool(self.folder))

    def test_part_is_scaled_turned_and_moved_then_mounted(self):
        write_box(self.folder, "p.stl", (2, 2, 2), center=(1, 1, 1))  # 0..2 on every axis.
        tool = Tool(self.folder, "T", mounting_position_mm=[0, 0, 100], mounting_rotation_deg=[0, 0, 90],
                    parts=[Part("p.stl", position_mm=[10, 0, 0], scale=[5, 1, 1])])
        vertices = tool_meshes(tool)[0].vertices_mm
        # Scaled: x 0..10; moved: x 10..20; mounted: turned 90° about Z (x → y), raised 100.
        np.testing.assert_allclose(vertices.min(axis=0), [-2, 10, 100], atol=1e-9)
        np.testing.assert_allclose(vertices.max(axis=0), [0, 20, 102], atol=1e-9)
        np.testing.assert_allclose(placement_matrix([0, 0, 0], [90, 90, 0])[:3, :3],
                                   [[0, 1, 0], [0, 0, -1], [-1, 0, 0]], atol=1e-12)  # X then Y then Z.

    def test_collision_shapes(self):
        write_box(self.folder, "a.stl", (10, 10, 10), center=(0, 0, 5))
        write_box(self.folder, "b.stl", (10, 10, 10), center=(0, 0, 50))
        tool = Tool(self.folder, "T", parts=[Part("a.stl"), Part("b.stl", collision=False)])
        shapes = collision_shapes_mm(tool, tool_meshes(tool))
        self.assertEqual(len(shapes), 1)  # Collision off: not checked.
        self.assertEqual(len(shapes[0]), 8)  # The convex hull's points.
        self.assertEqual(len(collision_shapes_mm(Tool(self.folder, "Box"), [])[0]), 8)  # No parts: the box.
        self.assertEqual(collision_shapes_mm(Tool(self.folder, "Flat", box_mm={**TOOL_BOX_MM, "z": 0}), []), [])

    def test_path_setting_is_relative_inside_the_repository(self):
        self.assertEqual(path_setting(DEFAULT_TOOL), "Plotter tools/HorizontalHolder")
        self.assertEqual(path_setting(self.folder), str(self.folder.resolve()))

    def test_the_shipped_tools_load(self):
        for name, parts in (("HorizontalHolder", 7), ("VerticalHolder", 9)):
            pen = load_tool(DEFAULT_TOOL.parent / name)
            self.assertEqual(len(tool_meshes(pen)), parts)
            self.assertIsNotNone(pen.down_axis)
        test = load_tool(DEFAULT_TOOL.parent / "TestTool")
        self.assertEqual((test.parts, len(collision_shapes_mm(test, []))), ([], 1))


class FormulaTests(unittest.TestCase):
    def test_arithmetic_names_and_functions(self):
        self.assertAlmostEqual(evaluate("2 * a + max(1, b) ** 2 - 7 % 4", {"a": 1.5, "b": 3}), 9.0)
        self.assertAlmostEqual(evaluate(" sin(radians(90 / 2)) * sqrt(2) ", {}), 1.0)
        self.assertAlmostEqual(evaluate("-pi", {}), -3.141592653589793)

    def test_anything_else_is_refused(self):
        for text in ("", "x", "__import__('os')", "a.real", "open('f')", "[1]", "1 if 1 else 2", "True",
                     "lambda: 1", "max(x=1)", "a == 1", "'1'", "1 / 0", "10.0 ** 999", "sqrt(-1)",
                     "(-8) ** 0.5", "1" * 600):
            with self.assertRaises(FormulaError, msg=text):
                evaluate(text, {"a": 1.0})

    def test_apply_formulas_keeps_the_value_of_a_failing_formula(self):
        part = Part("p.stl", position_mm=[1, 2, 3], formulas={
            "position_x": {"expr": "a * 2", "on": True}, "position_y": {"expr": "a * 3", "on": False},
            "position_z": {"expr": "b", "on": True}, "scale_y": {"expr": "a * 1000", "on": True}})
        tool = Tool(None, "T", parts=[part], parameters=[Parameter("a", 5.0)])
        errors = apply_formulas(tool)
        self.assertEqual(part.position_mm, [10.0, 2.0, 3.0])
        self.assertEqual(sorted(errors), [(0, "position_z"), (0, "scale_y")])
        self.assertEqual(part.scale, [1.0, 1.0, 1.0])

    def test_round_trip_and_bad_entries(self):
        folder = Path(tempfile.mkdtemp(prefix="tool_test_"))
        tool = Tool(folder, "T", parts=[Part("p.stl", formulas={"scale_x": {"expr": "a / 10", "on": True}})],
                    parameters=[Parameter("a", 20.0, "mm", 6.0, 30.0)], calibration_part="p.stl",
                    calibration_shift_mm=[1.0, 0.0, 0.0])
        apply_formulas(tool)
        save_tool(tool)
        loaded = load_tool(folder)
        self.assertEqual(loaded.to_json(), tool.to_json())
        self.assertEqual(loaded.parts[0].scale, [2.0, 1.0, 1.0])
        path = folder / "tool.json"
        for entries in ({"parameters": [{"name": "1a"}]}, {"parameters": [{"name": "sin"}]},
                        {"parameters": [{"name": "a"}, {"name": "a"}]},
                        {"parameters": [{"name": "a", "min": 5, "max": 1}]},
                        {"parts": [{"file": "p.stl", "formulas": {"size": {"expr": "1"}}}]},
                        {"calibration": {"part": "other.stl"}}):
            path.write_text(json.dumps({**tool.to_json(), **entries}), encoding="utf-8")
            with self.assertRaises(ToolError, msg=entries):
                load_tool(folder)
        path.write_text(json.dumps({"name": "Old"}), encoding="utf-8")  # A tool.json from before.
        old = load_tool(folder)
        self.assertEqual((old.parameters, old.calibration_part), ([], None))
        self.assertNotIn("parameters", old.to_json())
        self.assertNotIn("calibration", old.to_json())

    def test_tcp_on_a_part_follows_the_part(self):
        part = Part("p.stl", position_mm=[10, 0, 0], formulas={"scale_x": {"expr": "a / 10", "on": True}})
        tool = Tool(None, "T", [1.0, 2.0, 3.0], mounting_position_mm=[0, 0, 5], parts=[part],
                    parameters=[Parameter("a", 20.0)], calibration_part="p.stl", calibration_shift_mm=[0, 0, 1],
                    tcp_anchor={"part": "p.stl", "point_mm": [50.0, 0.0, 0.0], "on": False})
        self.assertIsNone(anchor_tcp_mm(tool))  # Off: the typed TCP.
        tool.tcp_anchor["on"] = True
        apply_formulas(tool)
        np.testing.assert_allclose(anchor_tcp_mm(tool), [110.0, 0.0, 6.0])  # 50 × 2 + 10; 5 + 1.
        folder = Path(tempfile.mkdtemp(prefix="tool_test_"))
        tool.folder = folder
        save_tool(tool)
        loaded = load_tool(folder)
        np.testing.assert_allclose(loaded.tcp_mm, [110.0, 0.0, 6.0])
        data = json.loads((folder / "tool.json").read_text(encoding="utf-8"))
        data["tcp_anchor"]["part"] = "other.stl"
        (folder / "tool.json").write_text(json.dumps(data), encoding="utf-8")
        with self.assertRaises(ToolError):
            load_tool(folder)

    def test_pen_model_follows_its_length_and_diameter(self):
        """The pen-length and V-slot formulas on HorizontalHolder's pen (copied: the user edits the
        tool's own tool.json, so the test keeps its own formulas)."""
        import shutil
        folder = Path(tempfile.mkdtemp(prefix="tool_test_"))
        shutil.copy(DEFAULT_TOOL / "HorizontalHolder_QuickToolPost_Pen_1_Pen.stl", folder / "Pen.stl")
        formulas = {
            "position_x": "-15.298 - pen_diameter / 2 / sin(radians(45)) + 22.369 * pen_diameter / 10",
            "position_y": "98.5 * (1 - pen_length / 150)",
            "scale_x": "pen_diameter / 10", "scale_y": "pen_length / 150", "scale_z": "pen_diameter / 10"}

        def pen(length, diameter):
            tool = Tool(folder, "Pen", parts=[Part("Pen.stl", formulas={
                key: {"expr": expr, "on": True} for key, expr in formulas.items()})],
                parameters=[Parameter("pen_length", length), Parameter("pen_diameter", diameter)])
            self.assertEqual(apply_formulas(tool), {})
            return tool_meshes(tool)[0].vertices_mm  # No mounting: the file frame.

        def size(vertices):
            return vertices.max(axis=0) - vertices.min(axis=0)

        base, other = pen(150, 10), pen(140, 20)
        np.testing.assert_allclose(size(base), [10.0, 150.0, 10.0], atol=0.1)  # Faceted round pen.
        np.testing.assert_allclose(size(other), [20.0, 140.0, 20.0], atol=0.1)
        self.assertAlmostEqual(other[:, 1].max(), base[:, 1].max(), places=6)  # The tip stays.
        # In the 90° V-slot (opening towards file −X) a 10 mm thicker pen sits 10 / 2 / sin 45° further out.
        centre = lambda v: (v[:, 0].max() + v[:, 0].min()) / 2
        self.assertAlmostEqual(centre(base) - centre(other), 10 / 2 / np.sin(np.radians(45)), places=2)
        # Resting in PenHolder's V (apex at file X −15.298): Ø10 as in the Fusion export.
        self.assertAlmostEqual(centre(base), -15.298 - 5 / np.sin(np.radians(45)), delta=0.05)
        self.assertAlmostEqual(base[:, 1].max(), 98.5, places=6)


class ToolCollisionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.guard = SelfCollisionChecker(VP6242Model(Path(__file__).resolve().parents[1] / "model" / "vp6242.urdf"))
        cls.folder = Path(tempfile.mkdtemp(prefix="tool_test_"))
        write_box(cls.folder, "holder.stl", (60, 40, 40), center=(0, 0, 20))
        write_box(cls.folder, "rod.stl", (20, 20, 300), center=(0, 0, 0))

    def tearDown(self):
        self.guard.set_tool_shapes([])

    def test_ground(self):
        """Z 0 of the base: touching is allowed, deeper is not; an arm already too low may move up."""
        guard, model = self.guard, self.guard.model
        down = np.diag([-1.0, 1.0, -1.0])  # Flange Z straight down.

        def pose(tip_mm, seed=(0, 30, 90, 0, 60, 0)):
            q, error, turn = model.solve_flange_pose(np.array(seed, float), np.array([0.35, 0, 0.15 + tip_mm / 1000]), down)
            self.assertLess(error, 1e-4)
            return q

        guard.set_tool_shapes([np.array([[x, y, z] for x in (-5, 5) for y in (-5, 5) for z in (0, 150)], float)])
        ground = (("ground", "tool0"),)
        self.assertEqual(guard.collisions(pose(0)), ())
        self.assertEqual(guard.collisions(pose(-0.8)), ())
        self.assertEqual(guard.collisions(pose(-2)), ground)
        guard.validate_path(pose(-20), pose(10), path="linear")  # Up and out.
        guard.validate_path(pose(-20), pose(10))
        for target in (-25, -10):
            with self.assertRaisesRegex(MotionRejected, "ground / tool"):
                guard.validate_path(pose(10), pose(target), path="linear")
        guard.ground_check = False
        try:
            self.assertEqual(guard.collisions(pose(-20)), ())
        finally:
            guard.ground_check = True

    def check(self, *parts):
        tool = Tool(self.folder, "T", parts=list(parts))
        self.guard.set_tool_shapes(collision_shapes_mm(tool, tool_meshes(tool)))
        return self.guard.collisions(PLOTTING)

    def test_part_clear_of_the_arm(self):
        self.assertEqual(self.check(Part("holder.stl")), ())

    def test_part_reaching_back_into_the_wrist_is_found(self):
        pairs = self.check(Part("holder.stl"), Part("rod.stl", position_mm=[0, 0, -100]))
        self.assertTrue(any("tool0" in pair for pair in pairs), pairs)
        self.assertEqual(self.check(Part("holder.stl"), Part("rod.stl", position_mm=[0, 0, -100], collision=False)), ())


class ToolTabTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)

    def setUp(self):
        self.folder = Path(tempfile.mkdtemp(prefix="tool_test_"))
        write_box(self.folder, "holder.stl", (60, 40, 40), center=(0, 0, 20))
        write_box(self.folder, "pen.stl", (100, 10, 10), center=(50, 0, 30))
        save_tool(Tool(self.folder, "Model tool", [100.0, 0.0, 30.0],
                       parts=[Part("holder.stl", color="#3f7cc0"), Part("pen.stl")]))
        self.box_tool = make_test_tool("Box tool", tcp_mm=[0.0, 0.0, 80.0])
        with patch.object(config, "TOOL_PATH", str(self.folder), create=True), \
                patch.object(config, "COLLISION_TOOL_WRIST_CHECK", False, create=True):
            self.window = UltraWindow(MockRobotClient(), mock=True)
        self.tab = self.window.tool_tab

    def tearDown(self):
        self.window.close()
        deadline = time.monotonic() + 5
        while self.window.thread.isRunning() and time.monotonic() < deadline:
            QTest.qWait(10)
        self.app.processEvents()

    def test_model_tool_is_shown_and_checked(self):
        window, view = self.window, self.window.robot_view
        self.assertEqual(self.tab.tool.name, "Model tool")
        self.assertEqual(window.tool_offset_mm(), [100.0, 0.0, 30.0])
        self.assertEqual([len(items) for items in view.tool_part_items], [2, 2])  # Live and target.
        self.assertIsNone(view.tool_box_corners)
        self.assertIsNone(window.tool_box_mm())
        self.assertTrue(self.tab.box["z"].isHidden() and not self.tab.parts.isHidden())
        self.assertEqual(len(window.collision_checker().tool_shapes_mm), 2)
        flange = view.link_poses(view.target)["tool0"]
        np.testing.assert_allclose(view.tool_part_items[1][0][1].transform().matrix(), flange, atol=1e-6)
        view.set_target_collisions({"tool0"})
        self.assertEqual(tuple(np.round(view.tool_part_items[1][0][1].opts["color"][:3], 2)), (1.0, 0.18, 0.12))
        view.set_target_collisions(set())
        self.assertEqual(tuple(np.round(view.tool_part_items[1][0][1].opts["color"][:3], 3)),
                         tuple(np.round([0x3f / 255, 0x7c / 255, 0xc0 / 255], 3)))

    def test_part_edits_move_the_part_and_reach_the_checker(self):
        window = self.window
        guard = window.collision_checker()
        self.tab.select_part(1)  # pen.stl
        before = window.tool_points_mm()[:, 0].max()
        self.tab.part_scale[0].setValue(2.0)  # A longer pen: 0..200 mm along X.
        self.assertAlmostEqual(window.tool_points_mm()[:, 0].max(), 200.0)
        self.assertAlmostEqual(before, 100.0)
        self.assertAlmostEqual(max(s[:, 0].max() for s in guard.tool_shapes_mm), 200.0)
        self.tab.mounting_position[2].setValue(10.0)
        self.assertAlmostEqual(window.tool_points_mm()[:, 2].min(), 10.0)
        self.tab.part_collision.setChecked(False)
        self.assertEqual(len(guard.tool_shapes_mm), 1)
        self.assertEqual(self.tab.tool.parts[1].scale, [2.0, 1.0, 1.0])
        self.assertNotEqual(window.tool_key(), "")

    def test_edits_are_saved_to_the_tool(self):
        with patch.object(ToolTab, "AUTOSAVE", True):
            self.window.tool_offset[0].setValue(110.0)
            self.tab.select_part(1)
            self.tab.part_rotation[2].setValue(15.0)
            saved = lambda: json.loads((self.folder / "tool.json").read_text(encoding="utf-8"))
            deadline = time.monotonic() + 3
            while saved()["tcp_mm"][0] != 110.0 and time.monotonic() < deadline:
                QTest.qWait(20)
        self.assertEqual(saved()["tcp_mm"], [110.0, 0.0, 30.0])
        self.assertEqual(saved()["parts"][1]["rotation_deg"], [0.0, 0.0, 15.0])

    def test_load_a_box_tool_and_a_bad_folder(self):
        window, view = self.window, self.window.robot_view
        self.assertTrue(self.tab.load(self.box_tool))
        self.assertEqual(self.tab.tool.name, "Box tool")
        self.assertEqual(window.tool_offset_mm(), [0.0, 0.0, 80.0])
        np.testing.assert_allclose(view.tool_offset, [0.0, 0.0, 0.08])
        self.assertEqual([len(items) for items in view.tool_part_items], [0, 0])
        self.assertIsNotNone(view.tool_box_corners)
        self.assertEqual(window.tool_box_mm(), TOOL_BOX_MM)
        self.assertFalse(self.tab.box["z"].isHidden())
        self.assertTrue(all(widget.isHidden() for widget in self.tab.part_widgets + self.tab.part_labels))
        self.assertEqual(window.tool_tab.path_setting(), str(self.box_tool.resolve()))
        self.assertFalse(self.tab.load(self.folder / "missing"))
        self.assertIn("Tool not loaded", self.tab.status.text())
        self.assertEqual(self.tab.tool.name, "Box tool")  # Unchanged.

    def test_no_tool(self):
        window, view = self.window, self.window.robot_view
        guard = window.collision_checker()
        self.tab.select_none()
        self.assertEqual(self.tab.tool.name, "No tool")
        self.assertEqual(window.tool_offset_mm(), [0.0, 0.0, 0.0])  # The TCP is the flange.
        np.testing.assert_allclose(view.tool_offset, [0.0, 0.0, 0.0])
        self.assertEqual([len(items) for items in view.tool_part_items], [0, 0])
        self.assertIsNone(view.tool_box_corners)
        self.assertIsNone(window.tool_box_mm())
        self.assertIsNone(window.tool_points_mm())
        self.assertEqual(guard.tool_shapes_mm, [])
        self.assertTrue(self.tab.body.isHidden())
        self.assertEqual(self.tab.tool_select.currentText(), "No tool")
        self.assertEqual(self.tab.path_setting(), "")
        with patch.object(config, "save_settings") as save:
            window.save_settings()
        self.assertEqual(save.call_args.kwargs["TOOL_PATH"], "")
        self.assertTrue(self.tab.load(self.folder))  # And back.
        self.assertFalse(self.tab.body.isHidden())
        self.assertEqual(len(guard.tool_shapes_mm), 2)

    def test_part_tabs_show_adjusted_parts_first(self):
        tab, parts = self.tab, self.tab.parts
        labels = lambda: [parts.tabText(i) for i in range(parts.count())]
        self.assertEqual((labels(), parts.adjusted), (["holder", "pen"], set()))
        tab.select_part(1)
        tab.part_position[0].setValue(5.0)
        self.assertEqual(parts.adjusted, {1})  # Coloured at once.
        self.assertEqual((labels(), tab.current_part()), (["holder", "pen"], 1))  # Not moved while edited.
        tab.save_now()
        self.assertTrue(tab.load(self.folder))
        self.assertEqual((labels(), tab.current_part(), parts.adjusted), (["pen", "holder"], 1, {0}))
        self.assertEqual(tab.part_position[0].value(), 5.0)
        parts.setCurrentIndex(1)
        self.assertEqual((tab.current_part(), tab.part_position[0].value()), (0, 0.0))
        tab.select_part(1)
        tab.part_position[0].setValue(0.0)
        self.assertEqual(parts.adjusted, set())
        self.assertEqual(short_names(["A_B_Pen.stl", "A_C_Pen.stl", "A_Lock.stl"]), ["A_B_Pen", "A_C_Pen", "Lock"])

    def test_tool_list(self):
        """The tool folders and No tool in a list; the loaded tool is selected."""
        tab, loaded = self.tab, self.folder.resolve()
        root = Path(tempfile.mkdtemp(prefix="tools_"))
        good = make_test_tool("Good", folder=root / "Good").resolve()
        bad = root.resolve() / "Bad"
        bad.mkdir(); (bad / "tool.json").write_text("not json", encoding="utf-8")
        (root / "Empty").mkdir()  # No tool.json or 3D file: not a tool.
        with patch("denso_robot_ui.ui.tool_tab.tool_folders", lambda: tool_folders(root.resolve())):
            tab.refresh_tools()
            self.assertEqual(tab.tool_choices, [bad, good, loaded, None])
            self.assertEqual(tab.tool_choices[tab.tool_select.currentIndex()], loaded)
            tab.tool_select.setCurrentIndex(tab.tool_choices.index(good))
            self.assertEqual(tab.tool.folder, good)
            self.assertEqual(tab.tool_choices[tab.tool_select.currentIndex()], good)
            tab.tool_select.setCurrentIndex(tab.tool_choices.index(bad))  # Cannot be read: the loaded tool stays selected.
            self.assertEqual(tab.tool.folder, good)
            self.assertEqual(tab.tool_choices[tab.tool_select.currentIndex()], good)
            self.assertIn("Tool not loaded", tab.status.text())
            tab.tool_select.setCurrentIndex(tab.tool_choices.index(None))
            self.assertIsNone(tab.tool.folder)

    def test_orientation_sets_and_locks_the_pen_axis(self):
        tab, pen_axis = self.tab, self.window.plotter.pen_axis
        self.assertTrue(pen_axis.isEnabled())  # Free: chosen on the Plotter tab.
        for text, axis in (("Tool Y down", 1), ("Tool X down", 0)):
            tab.orientation.setCurrentIndex(tab.orientation.findData(text))
            self.assertEqual((pen_axis.currentData(), pen_axis.isEnabled()), (axis, False))
        tab.save_now()
        self.assertEqual(load_tool(self.folder).orientation, "Tool X down")
        self.assertTrue(tab.load(self.box_tool))  # Free: the pen axis stays and can be changed.
        self.assertEqual((pen_axis.currentData(), pen_axis.isEnabled()), (0, True))
        pen_axis.setCurrentIndex(pen_axis.findData(2))
        self.assertTrue(tab.load(self.folder))
        self.assertEqual((pen_axis.currentData(), pen_axis.isEnabled()), (0, False))
        with patch.object(config, "TOOL_PATH", str(self.folder), create=True):  # Also at start.
            window = UltraWindow(MockRobotClient(), mock=True)
        try:
            self.assertFalse(window.plotter.pen_axis.isEnabled())
            self.assertEqual(window.plotter.pen_axis.currentData(), 0)
        finally:
            window.close()
            deadline = time.monotonic() + 5
            while window.thread.isRunning() and time.monotonic() < deadline:
                QTest.qWait(10)
        data = json.loads((self.folder / "tool.json").read_text(encoding="utf-8"))
        data["orientation"] = "Up"
        (self.folder / "tool.json").write_text(json.dumps(data), encoding="utf-8")
        with self.assertRaises(ToolError):
            load_tool(self.folder)

    def test_ground_check_setting(self):
        window = self.window
        with patch.object(config, "COLLISION_GROUND_CHECK", True, create=True):
            window.ground_check.setChecked(True)
        guard = window.collision_checker()
        self.assertTrue(guard.ground_check)
        window._copy_joint_targets([0, 105, 60, 0, 15, 0])  # The arm down at the ground.
        window._refresh_collision_preview()
        self.assertIn("ground", window.collision_status.text())
        key = window.tool_key()
        window.ground_check.setChecked(False)
        self.assertFalse(guard.ground_check)
        self.assertNotEqual(window.tool_key(), key)
        window._refresh_collision_preview()
        self.assertNotIn("ground", window.collision_status.text())
        with patch.object(config, "save_settings") as save:
            window.save_settings()
        self.assertIs(save.call_args.kwargs["COLLISION_GROUND_CHECK"], False)

    def test_wrist_check_setting(self):
        window = self.window
        guard = window.collision_checker()
        self.assertFalse(window.tool_wrist_check.isChecked())  # The test settings' default.
        self.assertFalse(guard.tool_wrist_check)
        key = window.tool_key()
        window.tool_wrist_check.setChecked(True)
        self.assertTrue(guard.tool_wrist_check)
        self.assertNotEqual(window.tool_key(), key)  # A cached toolpath is not reused.
        with patch.object(config, "save_settings") as save:
            window.save_settings()
        self.assertTrue(save.call_args.kwargs["COLLISION_TOOL_WRIST_CHECK"])
        window.tool_wrist_check.setChecked(False)

    def test_no_tool_saved_is_used_at_start(self):
        with patch.object(config, "TOOL_PATH", "", create=True):
            window = UltraWindow(MockRobotClient(), mock=True)
        try:
            self.assertEqual(window.tool_tab.tool.name, "No tool")
            self.assertIsNone(window.tool_points_mm())
        finally:
            window.close()
            deadline = time.monotonic() + 5
            while window.thread.isRunning() and time.monotonic() < deadline:
                QTest.qWait(10)

    def test_unreadable_part_falls_back_to_the_box(self):
        (self.folder / "pen.stl").unlink()
        self.assertTrue(self.tab.load(self.folder))
        self.assertIn("pen.stl", self.tab.status.text())
        self.assertIsNotNone(self.window.robot_view.tool_box_corners)
        self.assertEqual(self.window.tool_box_mm(), TOOL_BOX_MM)
        self.assertFalse(self.tab.box["z"].isHidden())

    def test_formula_and_parameter_edits_move_the_part(self):
        tab, window = self.tab, self.window
        tab.add_parameter()
        table = tab.parameter_table
        for column, text in ((0, "pen_length"), (1, "200"), (3, "50"), (4, "250")):
            table.item(0, column).setText(text)
        self.assertEqual(tab.tool.parameters[0].name, "pen_length")
        tab.select_part(1)  # pen.stl: 0..100 mm along X.
        tab.formula_edits["scale_x"].setText("pen_length / 100")
        tab.formula_edits["scale_x"].textEdited.emit("pen_length / 100")
        tab.formula_checks["scale_x"].setChecked(True)
        self.assertFalse(tab.part_scale[0].isEnabled())
        self.assertAlmostEqual(tab.part_scale[0].value(), 2.0)
        self.assertAlmostEqual(window.tool_points_mm()[:, 0].max(), 200.0)
        table.item(0, 1).setText("400")  # Above max: kept at 250.
        self.assertEqual(table.item(0, 1).text(), "250")
        self.assertAlmostEqual(window.tool_points_mm()[:, 0].max(), 250.0)
        table.item(0, 0).setText("1bad")  # Not a name: refused, the row shows the old values.
        self.assertEqual(table.item(0, 0).text(), "pen_length")
        tab.formula_edits["scale_x"].setText("pen_length / 0")
        tab.formula_edits["scale_x"].textEdited.emit("pen_length / 0")
        self.assertIn("scale x", tab.formula_status.text())
        self.assertAlmostEqual(tab.part_scale[0].value(), 2.5)  # Last good value kept.
        tab.formula_checks["scale_x"].setChecked(False)
        self.assertTrue(tab.part_scale[0].isEnabled())
        self.assertEqual(tab.tool.parts[1].formulas["scale_x"], {"expr": "pen_length / 0", "on": False})
        tab.remove_parameter()
        self.assertEqual(tab.tool.parameters, [])

    def test_tcp_on_a_part(self):
        tab, window = self.tab, self.window
        tab.anchor_part.setCurrentIndex(tab.anchor_part.findData("pen.stl"))  # Box 0..100 along file X.
        for spin, value in zip(tab.anchor_point, (100.0, 0.0, 30.0)):
            spin.setValue(value)
        self.assertEqual(window.tool_offset_mm(), [100.0, 0.0, 30.0])  # As typed: the anchor is off.
        window.tool_offset[0].setValue(90.0)
        tab.anchor_on.setChecked(True)
        self.assertFalse(tab.tcp[0].isEnabled())
        self.assertEqual(window.tool_offset_mm(), [100.0, 0.0, 30.0])
        self.assertAlmostEqual(window.robot_view.tool_offset[0], 0.1)  # The 3D view's TCP (m).
        tab.select_part(1)
        tab.part_position[2].setValue(-5.0)
        self.assertEqual(window.tool_offset_mm(), [100.0, 0.0, 25.0])
        self.assertIn("Moved by Calibrate", tab.calibrate_blocked())
        tab.calibration_part.setCurrentIndex(tab.calibration_part.findData("pen.stl"))
        self.assertEqual(tab.calibrate_blocked(), "")
        window.tool_offset[0].setValue(103.0)  # As Calibrate does: the TCP, then the part.
        tab.calibration_moved(0, 3.0)
        self.assertEqual(window.tool_offset_mm(), [103.0, 0.0, 25.0])
        tab.anchor_on.setChecked(False)
        self.assertTrue(tab.tcp[0].isEnabled())

    def test_legend_shows_and_sets_the_part_colours(self):
        panel = self.window.robot_view.panel
        swatches = [row.swatch for key, row in panel.rows.items() if key.startswith("tool_box")]
        self.assertEqual(len(swatches), 2)  # Live and target robot.
        self.assertTrue(all(s.part_colors == ["#3f7cc0", "#9aa4ad"] for s in swatches))
        editor = panel.open_menu("tool_box").editor
        self.assertEqual(len(editor.part_buttons), 2)
        panel.set_tool_part_color(1, "#ff0000")
        self.assertEqual(self.tab.tool.parts[1].color, "#ff0000")
        self.assertTrue(all(s.part_colors == ["#3f7cc0", "#ff0000"] for s in swatches))
        self.assertTrue(self.tab.load(self.box_tool))  # No parts: the item's own colour.
        self.assertTrue(all(s.part_colors == [] for s in swatches))

    def test_calibrate_moves_the_marked_part(self):
        tab, window = self.tab, self.window
        self.assertIsNone(tab.calibration_moved(0, 5.0))  # No part marked.
        tab.calibration_part.setCurrentIndex(tab.calibration_part.findData("pen.stl"))
        self.assertEqual(tab.tool.calibration_part, "pen.stl")
        self.assertEqual(tab.calibration_moved(0, 5.0), "pen.stl")
        self.assertEqual(tab.tool.calibration_shift_mm, [5.0, 0.0, 0.0])
        self.assertAlmostEqual(window.tool_points_mm()[:, 0].max(), 105.0)
        self.assertAlmostEqual(window.tool_points_mm()[:, 0].min(), -30.0)  # The holder stays.
        tab.calibration_shift[0].setValue(0.0)
        self.assertAlmostEqual(window.tool_points_mm()[:, 0].max(), 100.0)


if __name__ == "__main__":
    unittest.main()
