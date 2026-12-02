"""
Variable frequency drive and motor, as the fan sees it.

- Start/stop: the drive runs only while its start command is on and its run
  permissive (safeties, e.g. the high static switch) is made.
- Speed reference: the command is the speed, 1:1 (25 % command = 25 % speed).
  A command at or below the minimum speed runs at minimum speed (the drive's
  minimum frequency is a clamp, not an offset; it does not rescale the span
  the way a 2-10 V reference would).
- Ramps: accel / decel time for 0 -> 100 % speed (the drive's ramp
  parameters). A stop is a ramp stop; losing the run permissive is a coast
  stop (much slower, the fan's own inertia and air drag).
- Rotor inertia: a short first-order lag after the ramp.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class Drive:
    accel_s: float = 30.0          # 0 -> 100 % speed
    decel_s: float = 30.0          # 100 -> 0 %
    coast_s: float = 90.0          # 100 -> 0 % with the drive output off (coast stop)
    min_speed_pct: float = 20.0    # minimum speed, % of max (12 Hz of 60 Hz)
    inertia_s: float = 1.0         # rotor lag behind the ramp output

    ramp: float = 0.0              # ramp generator output, per unit
    speed: float = 0.0             # actual rotor speed, per unit
    running: bool = False          # drive output on

    def reset(self) -> None:
        self.ramp = 0.0
        self.speed = 0.0
        self.running = False

    def reference(self, cmd_pct: float) -> float:
        """Speed reference (per unit) for a 0-100 % command while running."""
        lo = self.min_speed_pct / 100.0
        cmd = max(0.0, min(100.0, cmd_pct)) / 100.0
        return max(lo, cmd)

    def step(self, h: float, start: bool, cmd_pct: float, permissive: bool = True) -> float:
        """Advance h seconds; return actual speed (per unit)."""
        self.running = bool(start and permissive)
        if self.running:
            target = self.reference(cmd_pct)
            up = h / max(self.accel_s, 0.1)
            down = h / max(self.decel_s, 0.1)
        elif permissive:
            target, up, down = 0.0, 0.0, h / max(self.decel_s, 0.1)
        else:
            # coast: no ramp, the rotor just slows down
            target, up, down = 0.0, 0.0, h / max(self.coast_s, 0.1)
            self.ramp = max(0.0, self.ramp - down)
            self.speed = min(self.speed, self.ramp)
            return self.speed
        if target > self.ramp:
            self.ramp = min(target, self.ramp + up)
        else:
            self.ramp = max(target, self.ramp - down)
        a = min(1.0, h / max(self.inertia_s, 1e-3))
        self.speed += (self.ramp - self.speed) * a
        if self.speed < 1e-6:
            self.speed = 0.0
        return self.speed
