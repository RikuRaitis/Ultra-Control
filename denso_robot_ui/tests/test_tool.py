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
from denso_robot_ui.robot.tool import (DEFAULT_TOOL, Part, Tool, ToolError, collision_shapes_mm, load_tool,
                                       path_setting, placement_matrix, save_tool, tool_meshes)
from denso_robot_ui.tests import make_test_tool
from denso_robot_ui.ui.robot_model import VP6242Model
from denso_robot_ui.ui.tool_tab import ToolTab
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
        self.assertEqual(path_setting(DEFAULT_TOOL), "tools/PenPlotter")
        self.assertEqual(path_setting(self.folder), str(self.folder.resolve()))

    def test_the_shipped_tools_load(self):
        pen = load_tool(DEFAULT_TOOL)
        self.assertEqual(len(tool_meshes(pen)), 3)
        self.assertEqual(len(collision_shapes_mm(pen, tool_meshes(pen))), 3)
        test = load_tool(DEFAULT_TOOL.parent / "TestTool")
        self.assertEqual((test.parts, len(collision_shapes_mm(test, []))), ([], 1))


class ToolCollisionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.guard = SelfCollisionChecker(VP6242Model(Path(__file__).resolve().parents[1] / "model" / "vp6242.urdf"))
        cls.folder = Path(tempfile.mkdtemp(prefix="tool_test_"))
        write_box(cls.folder, "holder.stl", (60, 40, 40), center=(0, 0, 20))
        write_box(cls.folder, "rod.stl", (20, 20, 300), center=(0, 0, 0))

    def tearDown(self):
        self.guard.set_tool_shapes([])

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
        self.assertEqual(self.tab.name_label.text(), "Model tool")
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
        self.tab.parts.setCurrentRow(1)  # pen.stl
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
            self.tab.parts.setCurrentRow(1)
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
        self.assertEqual(self.tab.name_label.text(), "Box tool")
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
        self.assertEqual(self.tab.name_label.text(), "Box tool")  # Unchanged.

    def test_no_tool(self):
        window, view = self.window, self.window.robot_view
        guard = window.collision_checker()
        self.tab.select_none()
        self.assertEqual(self.tab.name_label.text(), "No tool")
        self.assertEqual(window.tool_offset_mm(), [0.0, 0.0, 0.0])  # The TCP is the flange.
        np.testing.assert_allclose(view.tool_offset, [0.0, 0.0, 0.0])
        self.assertEqual([len(items) for items in view.tool_part_items], [0, 0])
        self.assertIsNone(view.tool_box_corners)
        self.assertIsNone(window.tool_box_mm())
        self.assertIsNone(window.tool_points_mm())
        self.assertEqual(guard.tool_shapes_mm, [])
        self.assertTrue(self.tab.body.isHidden())
        self.assertFalse(self.tab.none_button.isEnabled())
        self.assertEqual(self.tab.path_setting(), "")
        with patch.object(config, "save_settings") as save:
            window.save_settings()
        self.assertEqual(save.call_args.kwargs["TOOL_PATH"], "")
        self.assertTrue(self.tab.load(self.folder))  # And back.
        self.assertFalse(self.tab.body.isHidden())
        self.assertEqual(len(guard.tool_shapes_mm), 2)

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
            self.assertEqual(window.tool_tab.name_label.text(), "No tool")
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


if __name__ == "__main__":
    unittest.main()
