"""When the robot says it is avoiding the person, and when it says it is back on the task.

voice_commander's narration (3/12/2026): the robot tells the operator what it is about to do
when a person comes near, "I see you, moving around you.", optionally "Waiting for you to
move." if the task stays stopped, and "All clear, back to my task." once it is back on its path.
Robot intent communication, not a safety function: the warning is information, the distance
is kept by the MPC / CBF whether anything is said or not.

Pure Python (no ROS): voice_commander feeds it every tick with what it already receives

    human_m   /human/robot_distance [m]: the person's distance from the robot (None: not seen)
    s_dot     /task/clock[1]: the task clock rate, < 1 when the TCP falls behind the reference
    ee_err    /task/clock[2] [m]: the TCP's distance from the task reference
    binding   /mpc/diagnostics human_binding: MPC human rows at their bound. The rows hold the
              PREDICTED arm along the horizon, so with the MPC they bind before the path bends:
              that is what lets the robot speak before the avoidance, not after it

An episode starts when the person is within near_m and the robot is avoiding (binding rows, the
TCP off the reference by more than err_on_m or the clock below sdot_on) for on_s; it ends when
the robot has been back on the task (no binding rows, error below err_off_m, clock above
sdot_off) for off_s. The start phrase is said at most once every cooldown_s: a person working
next to the robot gets one announcement, not one per reach. An episode whose start was not said
ends silently too.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

START, WAIT, END = 'avoid_start', 'avoid_wait', 'avoid_end'
_EPS = 1e-6   # [s] timers on ticks of 0.1 s: 2.0 + 3 x 0.1 - 2.0 < 0.3 in floating point


@dataclass
class NarratorConfig:
    near_m: float = 0.7          # [m] person closer than this: an avoidance may be announced
    err_on_m: float = 0.04       # [m] TCP this far off the reference: avoiding
    err_off_m: float = 0.02      # [m] back within this: on the task again
    sdot_on: float = 0.7         # task clock below this: avoiding (the task waits for the TCP)
    sdot_off: float = 0.9        # above this: on the task again
    on_s: float = 0.3            # [s] avoiding this long before it is said (no word for a twitch)
    off_s: float = 1.5           # [s] back on the task this long before "back to my task"
    wait_sdot: float = 0.1       # task clock below this: the robot is waiting...
    wait_s: float = 3.0          # [s] ...for this long: "waiting for you" (0 = never said)
    cooldown_s: float = 15.0     # [s] between two start phrases


class AvoidanceNarrator:
    """State machine idle → avoiding → idle; update() returns the phrase key to say, or None."""

    def __init__(self, config: Optional[NarratorConfig] = None):
        self.config = config or NarratorConfig()
        self.last_start_said = -math.inf
        self.reset()

    def reset(self) -> None:
        """No task running (or paused): forget the episode, keep the cooldown."""
        self.avoiding = False
        self.said = False
        self.wait_said = False
        self.on_since: Optional[float] = None
        self.off_since: Optional[float] = None
        self.wait_since: Optional[float] = None

    def update(self, now: float, human_m: Optional[float] = None, s_dot: Optional[float] = None,
               ee_err: Optional[float] = None, binding: Optional[int] = None) -> Optional[str]:
        c = self.config
        near = human_m is not None and math.isfinite(human_m) and human_m < c.near_m
        bound = binding is not None and binding > 0
        err_known = ee_err is not None and math.isfinite(ee_err)
        sdot_known = s_dot is not None and math.isfinite(s_dot)
        deviating = bound or (err_known and ee_err > c.err_on_m) or (sdot_known and s_dot < c.sdot_on)

        if not self.avoiding:
            if not (near and deviating):
                self.on_since = None
                return None
            self.on_since = now if self.on_since is None else self.on_since
            if now - self.on_since < c.on_s - _EPS:
                return None
            self.avoiding, self.off_since, self.wait_since = True, None, None
            self.wait_said = False
            self.said = now - self.last_start_said >= c.cooldown_s - _EPS
            if self.said:
                self.last_start_said = now
                return START
            return None

        # avoiding: waiting phrase if the task stays stopped, end once back on the task
        if c.wait_s > 0.0 and sdot_known and s_dot < c.wait_sdot:
            self.wait_since = now if self.wait_since is None else self.wait_since
            if self.said and not self.wait_said and now - self.wait_since >= c.wait_s - _EPS:
                self.wait_said = True
                return WAIT
        else:
            self.wait_since = None

        on_task = (not (near and bound)) and (not err_known or ee_err < c.err_off_m) \
            and (not sdot_known or s_dot > c.sdot_off)
        if not on_task:
            self.off_since = None
            return None
        self.off_since = now if self.off_since is None else self.off_since
        if now - self.off_since < c.off_s - _EPS:
            return None
        said = self.said
        self.avoiding, self.said, self.on_since = False, False, None
        return END if said else None
