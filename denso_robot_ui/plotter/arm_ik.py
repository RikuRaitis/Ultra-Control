"""The VP-6242's joints for a flange pose in closed form (it has a spherical wrist), for many poses
at once. Used by the planner (reach.py) and, first, by the solver (solve.py). The poses are only
proposals: both check them against the arm model's own forward kinematics."""
from __future__ import annotations

import math

import numpy as np


class ClosedForm:
    """The arm's link lengths, and its joints for flange poses: facing the point, elbow up."""

    def __init__(self, model):
        j = {joint.name: joint.origin[:3, 3] for joint in model.arm_joints}
        self.shoulder_z = float(j["joint1"][2] + j["joint2"][2])
        self.upper = float(j["joint3"][2])
        forearm = j["joint4"] + j["joint5"]
        self.forearm, self.forearm_angle = math.hypot(forearm[0], forearm[2]), math.atan2(forearm[0], forearm[2])
        self.wrist = float(j["joint6"][2])

    def joints(self, flange, rotations, signs=(1.0, -1.0)):
        """Joints (..., len(signs), 6; radians, J4 and J6 within ±180°) for flange positions (..., 3; m)
        and rotations (..., 3, 3), one for each sign of J5; and the cosine of the elbow's bend (...),
        beyond ±1 where the arm does not reach."""
        wrist = flange - self.wrist * rotations[..., :, 2]
        q1 = np.arctan2(wrist[..., 1], wrist[..., 0])
        radius, height = np.hypot(wrist[..., 0], wrist[..., 1]), wrist[..., 2] - self.shoulder_z
        cosine = (radius ** 2 + height ** 2 - self.upper ** 2 - self.forearm ** 2) / (2 * self.upper * self.forearm)
        bend = np.arccos(np.clip(cosine, -1.0, 1.0))
        q3 = bend - self.forearm_angle
        q2 = np.arctan2(radius, height) - np.arctan2(self.forearm * np.sin(bend),
                                                     self.upper + self.forearm * np.cos(bend))
        c1, s1, c, s = np.cos(q1), np.sin(q1), np.cos(q2 + q3), np.sin(q2 + q3)
        arm = np.stack([np.stack([c1 * c, -s1, c1 * s], -1), np.stack([s1 * c, c1, s1 * s], -1),
                        np.stack([-s, np.zeros_like(s), c], -1)], -2)
        hand = np.swapaxes(arm, -1, -2) @ rotations
        joints = np.empty((*q1.shape, len(signs), 6))
        for k, sign in enumerate(signs):
            q5 = sign * np.arctan2(np.hypot(hand[..., 0, 2], hand[..., 1, 2]), hand[..., 2, 2])
            q4 = np.arctan2(sign * hand[..., 1, 2], sign * hand[..., 0, 2])
            q6 = np.arctan2(sign * hand[..., 2, 1], -sign * hand[..., 2, 0])
            joints[..., k, :] = np.stack([q1, q2, q3, q4, q5, q6], -1)
        return joints, cosine
