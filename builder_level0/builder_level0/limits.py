"""Joint limits from the robot's URDF: the description the stack itself runs on (/lbr/robot_description), so the
node's clamps match the limits the arm's CommandGuard enforces."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Limits:
    lower: np.ndarray
    upper: np.ndarray
    velocity: np.ndarray  # rad/s


def limits_from_urdf(urdf: str, names: Sequence[str]) -> Limits:
    """The position and velocity limits of `names`, in that order. Raises ValueError naming any joint that is
    missing or has no limits: the node won't move a joint it can't bound."""
    root = ET.fromstring(urdf)
    found = {}
    for joint in root.iter("joint"):
        limit = joint.find("limit")
        if limit is not None and joint.get("type") in ("revolute", "prismatic"):
            found[joint.get("name")] = limit
    missing = [n for n in names if n not in found]
    if missing:
        raise ValueError(f"the robot description has no limits for {', '.join(missing)}")
    lower, upper, velocity = [], [], []
    for name in names:
        limit = found[name]
        lo, hi, v = (float(limit.get(k, "nan")) for k in ("lower", "upper", "velocity"))
        if not (np.isfinite(lo) and np.isfinite(hi) and hi > lo and np.isfinite(v) and v > 0):
            raise ValueError(f"{name}'s limits in the robot description aren't usable: lower {lo}, upper {hi}, "
                             f"velocity {v}")
        lower.append(lo)
        upper.append(hi)
        velocity.append(v)
    return Limits(np.array(lower), np.array(upper), np.array(velocity))
