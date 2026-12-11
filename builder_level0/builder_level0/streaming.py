"""Turns the level node's targets into what is safe to send this tick.

Each tick (the controllers' 10 ms) moves the sent command toward the latest target by at most `max_step` per joint,
inside the joint limits less a margin. The arm's CommandGuard aborts the whole ros2_control process on a command
outside its limits or a measured speed above the URDF's, so the arm's max_step is half of v_max * period.
"""

from __future__ import annotations

import numpy as np

from builder_level0.limits import Limits


class Streamer:
    def __init__(self, limits: Limits, period: float, speed_fraction: float, margin: float):
        if not 0 < speed_fraction <= 1:
            raise ValueError(f"speed_fraction must be in (0, 1], not {speed_fraction}")
        self.lower = limits.lower + margin
        self.upper = limits.upper - margin
        if np.any(self.upper <= self.lower):
            raise ValueError(f"a margin of {margin} rad leaves no room inside the joint limits")
        self.max_step = speed_fraction * limits.velocity * period
        self.sent: np.ndarray | None = None  # the last command sent; None until seeded from a measurement
        self.target: np.ndarray | None = None

    @property
    def seeded(self) -> bool:
        return self.sent is not None

    def seed(self, measured: np.ndarray) -> None:
        """Starts (or restarts, after a fault) from where the joints are, holding there until a new target."""
        self.sent = np.clip(np.asarray(measured, dtype=float), self.lower, self.upper)
        self.target = None

    def set_target(self, target: np.ndarray) -> bool:
        """Takes a new target. Returns False, keeping the old one, if it isn't finite or is the wrong size."""
        target = np.asarray(target, dtype=float)
        if target.shape != self.max_step.shape or not np.all(np.isfinite(target)):
            return False
        self.target = target
        return True

    def tick(self) -> np.ndarray | None:
        """The command to send now: None before seeding or before the first target (the controllers hold)."""
        if self.sent is None or self.target is None:
            return None
        goal = np.clip(self.target, self.lower, self.upper)
        self.sent = self.sent + np.clip(goal - self.sent, -self.max_step, self.max_step)
        return self.sent.copy()

    def limited(self) -> bool:
        """Whether the last tick fell short of the target (slew-limited or clamped)."""
        return self.sent is not None and self.target is not None and not np.allclose(self.sent, self.target)
