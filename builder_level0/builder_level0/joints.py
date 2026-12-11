"""builder's joint order and the lab stack's joint names.

builder orders joints arm_1 ... arm_7, then the hand's 16, four per finger (index, middle, ring, thumb), base to tip
(builder.common.names.JOINTS). The stack names them lbr_A1 ... lbr_A7 and joint_0_0 ... joint_15_0, in the same order
(builder.models.robot._LAB).
"""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np

FINGERS = ("index", "middle", "ring", "thumb")
ARM = tuple(f"arm_{i}" for i in range(1, 8))
HAND = tuple(f"{finger}_{j}" for finger in FINGERS for j in range(4))
JOINTS = ARM + HAND

ARM_ROS = tuple(f"lbr_A{i}" for i in range(1, 8))
HAND_ROS = tuple(f"joint_{k}_0" for k in range(16))
JOINTS_ROS = ARM_ROS + HAND_ROS
N_ARM, N_HAND, N = len(ARM), len(HAND), len(JOINTS)
INDEX = {name: i for i, name in enumerate(JOINTS_ROS)}


class JointMerger:
    """Keeps the latest position, velocity and effort of every joint from partial joint_states messages (the arm's
    and the hand's arrive separately on /lbr/joint_states), in builder's order."""

    def __init__(self) -> None:
        self.position = np.full(N, np.nan)
        self.velocity = np.zeros(N)
        self.effort = np.zeros(N)

    def update(self, names: Sequence[str], position: Sequence[float], velocity: Sequence[float] = (),
               effort: Sequence[float] = ()) -> tuple[bool, bool]:
        """Takes one message. Returns whether it held arm joints and whether it held hand joints. Names the stack
        doesn't share with builder (a gripper, say) are ignored."""
        arm = hand = False
        for k, name in enumerate(names):
            i = INDEX.get(name)
            if i is None:
                continue
            self.position[i] = position[k]
            if k < len(velocity):
                self.velocity[i] = velocity[k]
            if k < len(effort):
                self.effort[i] = effort[k]
            arm |= i < N_ARM
            hand |= i >= N_ARM
        return arm, hand

    @property
    def arm_known(self) -> bool:
        return bool(np.all(np.isfinite(self.position[:N_ARM])))

    @property
    def hand_known(self) -> bool:
        return bool(np.all(np.isfinite(self.position[N_ARM:])))
