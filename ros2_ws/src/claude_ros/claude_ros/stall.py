"""Getting unstuck: raise the motor power when the wheels are driven but the robot doesn't move.

The motors have no encoders and run open loop, so on thick carpet the minimum power that
creeps nicely on a hard floor can leave the wheels stalled. The motion controller asks
``perception.moved_since`` once per stall window while the wheels are being driven, and
feeds the verdict to ``StallBoost``, which decides how much extra PWM duty the motor driver
should add on top of its floor preset:

* stalled (no motion seen): add ``step_pct``, up to ``max_pct``;
* still stalled at ``max_pct``: report "stuck". More power won't help (the robot is
  probably wedged on something its sensors can't see), so the controller stops and lets
  Claude choose another way;
* moving: after ``ease_after_s`` of driving freely, drop the boost by ``ease_pct``, so it
  fades away on an easier floor instead of lurching;
* can't tell (None): change nothing.

Pure Python, no ROS imports, so it unit-tests anywhere.
"""
from __future__ import annotations

import dataclasses


@dataclasses.dataclass
class StallBoost:
    step_pct: float = 10.0
    max_pct: float = 45.0
    ease_after_s: float = 10.0
    ease_pct: float = 5.0
    boost_pct: float = 0.0
    free_s: float = 0.0             # driving time without a stall since the last change

    def update(self, moved: bool | None, window_s: float) -> str | None:
        """Take one window's verdict; return 'boost', 'stuck', 'ease' or None (no change)."""
        if moved is None:
            return None
        if moved:
            self.free_s += window_s
            if self.boost_pct > 0.0 and self.free_s >= self.ease_after_s:
                self.boost_pct = max(0.0, self.boost_pct - self.ease_pct)
                self.free_s = 0.0
                return 'ease'
            return None
        self.free_s = 0.0
        if self.boost_pct >= self.max_pct:
            return 'stuck'
        self.boost_pct = min(self.max_pct, self.boost_pct + self.step_pct)
        return 'boost'

    def reset(self):
        self.boost_pct = self.free_s = 0.0
