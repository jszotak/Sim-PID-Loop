"""
Electric actuator (valves and dampers).

Drives at full speed toward the command (stroke_s for 0-100 %), stops inside a
small deadband, optional hysteresis (backlash between the motor and the plug or
blades). When power is cut (high limit, freezestat, fan stopped), a spring
returns it closed in spring_s. A stuck actuator (or slipped linkage) holds the
driven element where it is.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class ElectricActuator:
    stroke_s: float = 75.0
    deadband_pct: float = 0.25       # stops when this close to the command *(A)*
    hysteresis_pct: float = 0.0      # backlash between motor and plug
    spring_s: float = 20.0           # spring return, full stroke *(A)*

    motor: float = 0.0               # motor / linkage position, %
    stem: float = 0.0                # plug position, %

    def reset(self, pos: float = 0.0) -> None:
        self.motor = self.stem = pos

    def step(self, h: float, cmd_pct: float, powered: bool = True, stuck: bool = False) -> float:
        if stuck:
            return self.stem
        if not powered:
            self.motor = max(0.0, self.motor - 100.0 * h / self.spring_s)
        else:
            cmd = max(0.0, min(100.0, cmd_pct))
            err = cmd - self.motor
            if abs(err) > self.deadband_pct:
                move = 100.0 * h / self.stroke_s
                self.motor += max(-move, min(move, err))
        # backlash: the plug follows only once the slack is taken up
        half = self.hysteresis_pct / 2.0
        if self.motor > self.stem + half:
            self.stem = self.motor - half
        elif self.motor < self.stem - half:
            self.stem = self.motor + half
        self.stem = max(0.0, min(100.0, self.stem))
        return self.stem
