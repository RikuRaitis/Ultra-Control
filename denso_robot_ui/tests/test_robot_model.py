import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from denso_robot_ui.ui import robot_model
from denso_robot_ui.ui.robot_model import VP6242Model, tool_pose

URDF = Path(__file__).resolve().parents[1] / "model" / "vp6242.urdf"
NAMES = [f"joint{i}" for i in range(1, 7)]


class KinematicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = VP6242Model(URDF, cache_dir=None)

    def test_lean_fk_matches_link_walk_on_random_joints(self):
        """The lean FK equals the full link-by-link walk (forward_kinematics) to 1e-9."""
        rng = np.random.default_rng(7)
        offset = np.array([0.05, -0.02, 0.01])
        for joints in rng.uniform(-360.0, 360.0, size=(1000, 6)):
            values = dict(zip(NAMES, joints))
            reference = self.model.forward_kinematics(values)["tool0"]
            np.testing.assert_allclose(self.model.tcp_pose(values), reference, atol=1e-9, rtol=0)
            np.testing.assert_allclose(self.model.tcp_pose(values, offset), tool_pose(reference, offset),
                                       atol=1e-9, rtol=0)

    def test_batch_equals_single_poses(self):
        rng = np.random.default_rng(3)
        joints = rng.uniform(-180.0, 180.0, size=(25, 6))
        batch = self.model.kinematics.forward(np.radians(joints))
        for row, pose in zip(joints, batch):
            np.testing.assert_allclose(pose, self.model.tcp_pose(dict(zip(NAMES, row))), atol=1e-12, rtol=0)

    def test_flange_ik_reaches_a_known_pose(self):
        known = np.array([20.0, -30.0, 80.0, 10.0, 70.0, 15.0])
        pose = self.model.tcp_pose(dict(zip(NAMES, known)))
        solved, position_error, rotation_error = self.model.solve_flange_pose(
            known + [5.0, 4.0, -6.0, 8.0, -5.0, 7.0], pose[:3, 3], pose[:3, :3], 100)
        self.assertLess(position_error, 1e-4)
        self.assertLess(rotation_error, 0.1)
        np.testing.assert_allclose(self.model.tcp_pose(dict(zip(NAMES, solved)))[:3, 3], pose[:3, 3], atol=1e-4)

    def test_tcp_ik_reaches_a_known_point_with_tool_down(self):
        offset = np.array([0.05, 0.0, 0.01])
        known = dict(zip(NAMES, [10.0, -20.0, 100.0, 0.0, 80.0, 30.0]))
        target = self.model.tcp_pose(known, offset)[:3, 3]
        start = dict(zip(NAMES, [0.0, -10.0, 90.0, 0.0, 70.0, 0.0]))
        solution = self.model.solve_tcp_ik(target, start, tool_offset=offset)
        self.assertTrue(solution.converged)
        reached = self.model.tcp_pose(solution.joint_deg, offset)[:3, 3]
        self.assertLess(np.linalg.norm(reached - target), 0.001)
        oriented = self.model.solve_tcp_ik(target, start, down_axis=0, tool_offset=offset)
        self.assertLess(oriented.position_error, 0.001)


class MeshCacheTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        robot_model._MESHES.clear()
        cls.reference = VP6242Model(URDF, cache_dir=None)

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.cache = Path(self.directory.name) / "robot_mesh"
        robot_model._MESHES.clear()

    def tearDown(self):
        robot_model._MESHES.clear()
        self.directory.cleanup()

    def assert_same_mesh(self, model):
        self.assertEqual(len(model.simplified_visuals), len(self.reference.simplified_visuals))
        self.assertEqual(len(model.visuals), len(self.reference.visuals))
        for visual, expected in zip(model.simplified_visuals + model.visuals,
                                    self.reference.simplified_visuals + self.reference.visuals):
            self.assertEqual(visual.link, expected.link)
            np.testing.assert_array_equal(visual.vertices, expected.vertices)
            np.testing.assert_array_equal(visual.faces, expected.faces)
            self.assertEqual(visual.vertices.dtype, expected.vertices.dtype)
            self.assertEqual(visual.faces.dtype, expected.faces.dtype)
            np.testing.assert_array_equal(visual.origin, expected.origin)

    def files(self):
        return list(self.cache.glob("*.npz"))

    def test_disk_cache_is_written_and_gives_the_identical_mesh(self):
        self.assert_same_mesh(VP6242Model(URDF, cache_dir=self.cache))
        self.assertEqual(len(self.files()), 1)
        robot_model._MESHES.clear()  # A new process: only the file is left.
        with patch.object(robot_model, "_load_trimesh", side_effect=AssertionError("mesh files parsed again")):
            self.assert_same_mesh(VP6242Model(URDF, cache_dir=self.cache))
        self.assertEqual(len(self.files()), 1)

    def test_memory_cache_gives_independent_copies(self):
        first = VP6242Model(URDF, cache_dir=None)
        second = VP6242Model(URDF, cache_dir=None)
        self.assert_same_mesh(second)
        first.simplified_visuals[0].vertices[:] = 0.0
        self.assert_same_mesh(VP6242Model(URDF, cache_dir=None))

    def test_corrupt_or_wrong_cache_is_rebuilt_silently(self):
        VP6242Model(URDF, cache_dir=self.cache)
        (path,) = self.files()
        for damage in (b"not an npz file", path.read_bytes()[:200], b""):
            robot_model._MESHES.clear()
            path.write_bytes(damage)
            self.assert_same_mesh(VP6242Model(URDF, cache_dir=self.cache))
            self.assertGreater(path.stat().st_size, 1000)  # Rewritten with a valid cache.

    def test_unwritable_cache_folder_is_ignored(self):
        blocker = Path(self.directory.name) / "file"
        blocker.write_text("a file where the folder should be")
        self.assert_same_mesh(VP6242Model(URDF, cache_dir=blocker / "robot_mesh"))

    def test_cluster_with_int_keys_matches_row_unique(self):
        rng = np.random.default_rng(5)
        vertices = rng.uniform(-1, 1, size=(4000, 3))
        faces = rng.integers(0, 4000, size=(6000, 3)).astype(np.int32)
        for cells in (2, 17, 96):
            clustered, clustered_faces = robot_model._cluster_mesh_arrays(vertices, faces, cells)
            mins = vertices.min(axis=0)
            size = float((vertices.max(axis=0) - mins).max()) / cells
            _, inverse = np.unique(np.floor((vertices - mins) / size).astype(np.int64), axis=0, return_inverse=True)
            counts = np.bincount(inverse).astype(float)
            expected = np.zeros((len(counts), 3))
            np.add.at(expected, inverse, vertices)
            expected /= counts[:, None]
            expected_vertices, expected_faces = robot_model._clean_mesh_arrays(expected, inverse[faces].astype(np.int32))
            np.testing.assert_array_equal(clustered, expected_vertices)
            np.testing.assert_array_equal(clustered_faces, expected_faces)


if __name__ == "__main__":
    unittest.main()
