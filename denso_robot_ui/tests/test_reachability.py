import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from pathlib import Path
import unittest
from unittest.mock import Mock, patch

import numpy as np

from denso_robot_ui import config
from denso_robot_ui.ui.robot_model import VP6242Model
from denso_robot_ui.ui.reachability import WorkspaceKinematics, calculate_surface, surface_from_mask


class ReachabilityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = VP6242Model(Path(__file__).resolve().parents[1] / "model" / "vp6242.urdf")
        cls.kinematics = WorkspaceKinematics(cls.model, config.JOINT_LIMITS)
        cls.start = dict(zip(cls.kinematics.names, [0, -30, 90, 0, 100, 0]))

    def test_batch_fk_and_jacobian_match_independent_model(self):
        q = np.radians([[15, -30, 90, 20, 100, 30], [-80, 45, 40, -90, -100, 180]])
        tcp, origins, axes = self.kinematics.forward(q)
        for index in range(len(q)):
            reference = self.model.tcp_pose(dict(zip(self.kinematics.names, np.degrees(q[index]))))
            np.testing.assert_allclose(tcp[index], reference, atol=1e-12)
        jacobian = np.cross(axes, tcp[:, None, :3, 3] - origins).transpose(0, 2, 1)
        for joint in range(6):
            stepped = q.copy()
            stepped[:, joint] += 1e-6
            perturbed, _, _ = self.kinematics.forward(stepped)
            np.testing.assert_allclose((perturbed[:, :3, 3] - tcp[:, :3, 3]) / 1e-6,
                                       jacobian[:, :, joint], atol=1e-6)

    def test_tool_offset_fk_and_jacobian_match_model(self):
        offset = np.array([0.0, 0.1, 0.05])
        kinematics = WorkspaceKinematics(self.model, config.JOINT_LIMITS, offset)
        q = np.radians([[15, -30, 90, 20, 100, 30], [-80, 45, 40, -90, -100, 180]])
        tcp, origins, axes = kinematics.forward(q)
        for index in range(len(q)):
            reference = self.model.tcp_pose(dict(zip(kinematics.names, np.degrees(q[index]))), offset)
            np.testing.assert_allclose(tcp[index], reference, atol=1e-12)
        jacobian = np.cross(axes, tcp[:, None, :3, 3] - origins).transpose(0, 2, 1)
        stepped = q.copy()
        stepped[:, 5] += 1e-6
        perturbed, _, _ = kinematics.forward(stepped)
        np.testing.assert_allclose((perturbed[:, :3, 3] - tcp[:, :3, 3]) / 1e-6,
                                   jacobian[:, :, 5], atol=1e-6)
        known = dict(zip(kinematics.names, [0, -20, 100, 0, 100, 0]))
        target = self.model.tcp_pose(known, offset)[:3, 3]
        good, solved = kinematics.solve(target[None, :], np.radians([5, -25, 105, 5, 95, 5]), 2)
        self.assertTrue(good[0])
        result = self.model.tcp_pose(dict(zip(kinematics.names, np.degrees(solved[0]))), offset)
        self.assertLess(np.linalg.norm(result[:3, 3] - target), 0.001)

    def test_model_ik_targets_tool_point(self):
        offset = np.array([0.0, 0.1, 0.05])
        known = dict(zip(self.kinematics.names, [10, -20, 100, 0, 80, 30]))
        target = self.model.tcp_pose(known, offset)[:3, 3]
        start = dict(zip(self.kinematics.names, [5, -15, 95, 5, 75, 25]))
        solution = self.model.solve_tcp_ik(target, start, tool_offset=offset)
        self.assertTrue(solution.converged)
        reached = self.model.tcp_pose(solution.joint_deg, offset)[:3, 3]
        self.assertLess(np.linalg.norm(reached - target), 0.001)

    def test_solutions_obey_each_axis_and_limits(self):
        for axis, angles in ((None, [0, -30, 90, 0, 100, 0]),
                             (2, [0, -20, 100, 0, 100, 0]),
                             (0, [0, -30, 90, 0, 30, 0]),
                             (1, [0, -90, 30, 0, -30, 90])):
            with self.subTest(axis=axis):
                known = dict(zip(self.kinematics.names, angles))
                target = self.model.tcp_pose(known)[:3, 3]
                seed = np.radians(angles) + np.radians([5, -5, 5, 5, -5, 5])
                good, q = self.kinematics.solve(target[None, :], seed, axis)
                self.assertTrue(good[0])
                result = self.model.tcp_pose(dict(zip(self.kinematics.names, np.degrees(q[0]))))
                self.assertLess(np.linalg.norm(result[:3, 3] - target), 0.001)
                if axis is not None:
                    self.assertLess(np.degrees(np.arccos(np.clip(-result[2, axis], -1, 1))), 1.)
                self.assertTrue((q >= self.kinematics.lower).all())
                self.assertTrue((q <= self.kinematics.upper).all())

    def test_grid_fixed_height_and_unreachable_height(self):
        z = self.model.tcp_pose(self.start)[2, 3] * 1000
        surface = calculate_surface(self.model, config.JOINT_LIMITS, z, self.start, None,
                                    bounds=((-200, 200), (-200, 200)), spacing_mm=100)
        self.assertTrue(surface.reachable.any())
        self.assertGreater(len(surface.faces), 0)
        np.testing.assert_allclose(surface.vertices[:, 2], z / 1000)
        empty = calculate_surface(self.model, config.JOINT_LIMITS, 900, self.start, None)
        self.assertFalse(empty.reachable.any())
        self.assertEqual(len(empty.faces), 0)

    def test_narrowed_limits_and_cancellation(self):
        locked = {f"J{i}": [angle, angle] for i, angle in enumerate(self.start.values(), 1)}
        surface = calculate_surface(self.model, locked, 200, self.start, None,
                                    bounds=((-100, 100), (-100, 100)), spacing_mm=100)
        self.assertFalse(surface.reachable.any())
        self.assertIsNone(calculate_surface(self.model, config.JOINT_LIMITS, 200,
                                           self.start, None, cancelled=lambda: True))

    def test_mesh_preserves_unreachable_holes(self):
        mask = np.ones(25, dtype=bool)
        mask[12] = False
        surface = surface_from_mask(np.arange(5), np.arange(5), 200, mask, 1)
        self.assertNotIn(12, surface.faces)
        self.assertGreater(len(surface.faces), 0)
        for face in surface.faces:
            self.assertLessEqual(np.ptp(surface.vertices[face, 0]), 0.001001)
            self.assertLessEqual(np.ptp(surface.vertices[face, 1]), 0.001001)

    def test_collision_filter_retries_alternatives_and_preserves_holes(self):
        attempts, checked, progress = [], [], []

        def solve(targets, *args):
            attempts.append(len(targets))
            angles = np.zeros((len(targets), 6))
            angles[:, :2] = targets[:, :2] * 1000
            angles[:, 5] = 15 if len(attempts) == 1 else 30
            return np.ones(len(targets), dtype=bool), np.radians(angles)

        def collisions(angles):
            checked.append(angles.copy())
            center = np.allclose(angles[:2], [10, 10])
            return (("link2", "link5"),) if center or np.isclose(angles[5], 15) else ()

        with patch.object(WorkspaceKinematics, "solve", side_effect=solve):
            surface = calculate_surface(
                self.model, config.JOINT_LIMITS, 200, self.start, None,
                bounds=((0, 20), (0, 20)), spacing_mm=10,
                check_self_collision=True, collision_checker=Mock(collisions=collisions),
                progress=progress.append)
        self.assertEqual(attempts, [9, 9, 1, 1, 1])
        self.assertEqual(surface.reachable.sum(), 8)
        self.assertFalse(surface.reachable[4])
        self.assertNotIn(4, surface.faces)
        self.assertTrue(surface.self_collision_checked)
        self.assertTrue(all(np.isclose(q[5], 15) or np.isclose(q[5], 30) for q in checked))
        self.assertEqual(progress, sorted(progress))
        self.assertEqual(progress[-1], 100)

    def test_collision_filter_disabled_missing_failed_and_cancelled(self):
        arguments = (self.model, config.JOINT_LIMITS, 200, self.start, None)
        grid = dict(bounds=((0, 10), (0, 10)), spacing_mm=10)
        checker = Mock()
        checker.collisions.side_effect = ValueError("geometry failure")

        def solve(targets, *args):
            return np.ones(len(targets), dtype=bool), np.zeros((len(targets), 6))

        with patch.object(WorkspaceKinematics, "solve", side_effect=solve):
            surface = calculate_surface(*arguments, **grid, collision_checker=checker)
            self.assertTrue(surface.reachable.all())
            self.assertFalse(surface.self_collision_checked)
            checker.collisions.assert_not_called()
            with self.assertRaisesRegex(ValueError, "unavailable"):
                calculate_surface(*arguments, **grid, check_self_collision=True)
            with self.assertRaisesRegex(ValueError, "geometry failure"):
                calculate_surface(*arguments, **grid, check_self_collision=True,
                                  collision_checker=checker)
            stopped = []
            checker.collisions.side_effect = lambda q: stopped.append(True) or ()
            self.assertIsNone(calculate_surface(
                *arguments, **grid, check_self_collision=True, collision_checker=checker,
                cancelled=lambda: bool(stopped)))
            self.assertEqual(len(stopped), 1)

    def test_real_colliding_pose_is_excluded(self):
        from denso_robot_ui.robot.collision import SelfCollisionChecker
        checker = SelfCollisionChecker(self.model)
        angles = [0, 119, 120, 0, 0, 0]
        self.assertTrue(checker.collisions(angles))
        start = dict(zip(self.kinematics.names, angles))
        limits = {f"J{i}": [angle, angle] for i, angle in enumerate(angles, 1)}
        x, y, z = self.model.tcp_pose(start)[:3, 3] * 1000
        arguments = (self.model, limits, z, start, None)
        grid = dict(bounds=((x, x), (y, y)))
        unfiltered = calculate_surface(*arguments, **grid)
        filtered = calculate_surface(*arguments, **grid, check_self_collision=True,
                                     collision_checker=checker)
        self.assertTrue(unfiltered.reachable[0])
        self.assertFalse(filtered.reachable[0])
        self.assertEqual(len(filtered.faces), 0)


if __name__ == "__main__":
    unittest.main()
