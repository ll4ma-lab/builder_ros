"""Faults the node latches until /builder/clear_faults: the robot it can't see or that stopped.

    link_lost    no fresh arm reading for arm_timeout: on hardware FRI's own timestamp (/lbr/state) has stopped
                 advancing, on mock hardware /lbr/joint_states has; or no hand joint_states or tactile reading for
                 hand_timeout
    safety_stop  (hardware) FRI's session left COMMANDING_ACTIVE: a KUKA safety stop, or the Sunrise app ended

The arm's own process can die on a CommandGuard abort; that shows here as link_lost. Recovery from an arm fault is
relaunching the arm's bringup, then clearing. Faults are checked only once a source has been seen, so startup
isn't one.
"""

from __future__ import annotations

from dataclasses import dataclass

COMMANDING_ACTIVE = 4  # KUKA::FRI::ESessionState


@dataclass(frozen=True)
class Fault:
    kind: str
    detail: str


class FaultMonitor:
    def __init__(self, arm_timeout: float, hand_timeout: float, hand: bool = True, hardware: bool = False):
        self.arm_timeout = arm_timeout
        self.hand_timeout = hand_timeout
        self.hand = hand  # a hand to watch (hand:=none has none)
        self.hardware = hardware
        self.faults: list[Fault] = []
        self.last: dict[str, float] = {}  # source -> when it last gave a fresh reading
        self._fri_stamp: tuple[int, int] | None = None

    def seen(self, source: str, now: float) -> None:
        """A fresh reading from `source`: arm, hand or tactile."""
        self.last[source] = now

    def fri_state(self, stamp: tuple[int, int], session_state: int, now: float) -> None:
        """An /lbr/state message (hardware). The arm counts as fresh only when FRI's timestamp moves."""
        if stamp != self._fri_stamp:
            self._fri_stamp = stamp
            self.seen("arm", now)
        if session_state != COMMANDING_ACTIVE:
            self._latch("safety_stop", f"FRI session state {session_state}, not COMMANDING_ACTIVE ({COMMANDING_ACTIVE})")

    def check(self, now: float) -> list[Fault]:
        """The latched faults, after latching any source gone stale."""
        timeouts = {"arm": self.arm_timeout}
        if self.hand:
            timeouts.update(hand=self.hand_timeout, tactile=self.hand_timeout)
        for source, timeout in timeouts.items():
            if source in self.last and now - self.last[source] > timeout:
                self._latch("link_lost", f"no {source} reading for {(now - self.last[source]) * 1e3:.0f} ms")
        return list(self.faults)

    def age(self, source: str, now: float) -> float:
        return now - self.last[source] if source in self.last else float("inf")

    def clear(self) -> None:
        self.faults = []

    def _latch(self, kind: str, detail: str) -> None:
        if not any(f.kind == kind for f in self.faults):  # the first cause of each kind
            self.faults.append(Fault(kind, detail))
