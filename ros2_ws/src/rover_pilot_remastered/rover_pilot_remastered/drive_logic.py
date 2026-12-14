"""What the drive node sends each cycle, without ROS so it can be unit-tested.

The rover drives only while the base station's e-stop heartbeat is fresh and says "released" and /cmd_vel is fresh.
Anything else sends the e-stop flag (latched in the firmware until a neutral command) or zero targets.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Decision:
    estop: bool
    linear_x: float
    angular_z: float
    reason: str  # '' while driving normally


class DriveGate:
    def __init__(self, cmd_timeout_s: float = 0.3, estop_timeout_s: float = 0.5, require_estop_heartbeat: bool = True) -> None:
        self.cmd_timeout_s = cmd_timeout_s
        self.estop_timeout_s = estop_timeout_s
        self.require_estop_heartbeat = require_estop_heartbeat
        self._cmd: tuple[float, float] = (0.0, 0.0)
        self._cmd_time: float | None = None
        self._estop: bool = True
        self._estop_time: float | None = None

    def on_cmd_vel(self, linear_x: float, angular_z: float, now: float) -> None:
        self._cmd, self._cmd_time = (linear_x, angular_z), now

    def on_estop(self, stopped: bool, now: float) -> None:
        self._estop, self._estop_time = stopped, now

    def decide(self, now: float) -> Decision:
        if self.require_estop_heartbeat:
            if self._estop_time is None:
                return Decision(True, 0.0, 0.0, 'waiting for the base station e-stop heartbeat')
            if now - self._estop_time > self.estop_timeout_s:
                return Decision(True, 0.0, 0.0, 'base station e-stop heartbeat lost')
        if self._estop_time is not None and self._estop:
            return Decision(True, 0.0, 0.0, 'e-stop')
        if self._cmd_time is None or now - self._cmd_time > self.cmd_timeout_s:
            return Decision(False, 0.0, 0.0, 'no fresh /cmd_vel')
        return Decision(False, self._cmd[0], self._cmd[1], '')


SIDES = ('left', 'right')
DRIVING_STATE = 4  # protocol.STATE_NAMES


class SideGuard:
    """Keeps the two drive ESP32s (one per side) moving together.

    Each ESP32 stops its own side when commands stop reaching it (300 ms). It cannot see the other side, so the base
    station stops both when either one is in trouble: a side not heard for `lost_after_s` (it rebooted, lost power or
    its link), or a side heard but not DRIVING (it booted or timed out) while the command would move the rover.

    Either one latches the e-stop flag to both sides until the operator's own command is neutral again (sticks
    centred), as the firmware's neutral interlock does for one ESP32. Sending zeros instead would let a side that came
    back pass its interlock while the stick is still pushed, and the next command would lurch the rover.
    """

    def __init__(self, lost_after_s: float = 0.5) -> None:
        self.lost_after_s = lost_after_s
        self._heard: dict[str, tuple[int, float]] = {}  # side -> (state, time of its last DRIVE_STATUS)
        self._latched: str | None = 'ESP32s not heard yet'  # why both sides are held stopped; None = free
        self._neutral_since: float | None = None  # when neutral commands (no e-stop) started going out
        self._drove: set[str] = set()  # sides that reported DRIVING since then

    def on_status(self, side: str, state: int, now: float) -> None:
        self._heard[side] = (state, now)
        if state == DRIVING_STATE and self._neutral_since is not None:
            self._drove.add(side)

    def lost(self, side: str, now: float) -> bool:
        heard = self._heard.get(side)
        return heard is None or now - heard[1] > self.lost_after_s

    def _latch(self, reason: str) -> Decision:
        self._latched, self._neutral_since = reason, None
        self._drove.clear()
        return Decision(True, 0.0, 0.0, reason)

    def guard(self, decision: Decision, now: float) -> Decision:
        lost = [side for side in SIDES if self.lost(side, now)]
        if lost:
            return self._latch(f'{" and ".join(lost)} ESP32 not answering')
        if decision.estop:  # the operator's e-stop (or its lost heartbeat) stops both anyway
            self._latched, self._neutral_since = None, None
            self._drove.clear()
            return decision
        moving = decision.linear_x != 0.0 or decision.angular_z != 0.0
        if self._neutral_since is None:
            if moving:  # released with a stick pushed, or still pushed after a side stopped
                return Decision(True, 0.0, 0.0, f'{self._latched}: centre the sticks' if self._latched else
                                'centre the sticks')
            self._latched, self._neutral_since = None, now
        # A side that drove and stopped, or that has not reached DRIVING well after the neutral commands started
        # (status is 10 Hz, plus the radio's delay), is behind: the other side must not drive alone.
        settled = now - self._neutral_since > self.lost_after_s
        behind = [side for side in SIDES if self._heard[side][0] != DRIVING_STATE and (side in self._drove or settled)]
        if behind:
            return self._latch(f'{" and ".join(behind)} ESP32 stopped')
        return decision
