"""The V5 fingertip sensors' raw counts to newtons.

Each fingertip is an air-filled dome read by a pressure sensor; the driver publishes one count per finger (index,
middle, ring, thumb) on /allegroHand/tactile_sensors. Newtons are gain * (counts - tare), never below 0. The dome
reads its total load from any side, so this is a magnitude with no direction.

The driver turns a reading above its range into 0. A finger that drops from above `drop_from` to exactly 0 in one
sample is read as saturated, not released, and stays saturated (reported at the range's top) until a nonzero count
comes back.
"""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np


class Tactile:
    def __init__(self, gain: Sequence[float], tare: Sequence[float], full_scale: float = 5000.0,
                 drop_from: float = 4000.0):
        self.gain = np.asarray(gain, dtype=float)
        self.tare = np.asarray(tare, dtype=float)
        if self.gain.shape != (4,) or self.tare.shape != (4,):
            raise ValueError("tactile gain and tare need one value per finger (index, middle, ring, thumb)")
        self.full_scale = full_scale
        self.drop_from = drop_from
        self.previous = np.zeros(4)
        self.saturated = np.zeros(4, dtype=bool)
        self.newtons = np.zeros(4)
        self._taring: list[np.ndarray] | None = None

    def update(self, counts: Sequence[float]) -> np.ndarray:
        """Takes one reading. Returns newtons per finger; `saturated` says which are past the range."""
        counts = np.asarray(counts, dtype=float)[:4]
        if counts.shape != (4,):
            raise ValueError(f"expected 4 tactile counts, got {counts.shape[0]}")
        dropped = (self.previous > self.drop_from) & (counts == 0)
        self.saturated = (self.saturated & (counts == 0)) | dropped
        effective = np.where(self.saturated, self.full_scale, counts)
        if self._taring is not None and not self.saturated.any():
            self._taring.append(counts.copy())
        self.previous = effective
        self.newtons = self.gain * np.maximum(effective - self.tare, 0.0)
        return self.newtons.copy()

    def start_tare(self) -> None:
        """Starts collecting readings for a new tare (the hand open and touching nothing)."""
        self._taring = []

    def finish_tare(self) -> np.ndarray:
        """Sets the tare to the mean of the readings since start_tare. Raises ValueError if there were none."""
        readings, self._taring = self._taring, None
        if not readings:
            raise ValueError("no tactile readings arrived while taring")
        self.tare = np.mean(readings, axis=0)
        return self.tare.copy()
