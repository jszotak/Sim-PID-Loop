"""
Supply fan and the unit's internal losses.

Fan curve (fan laws): total pressure  P_fan = P0 * N^2 - a * Q^2
  N  speed, per unit
  P0 shutoff pressure at full speed, in. w.c.
  a  set so the fan delivers design_cfm at design_tsp at full speed

Internal losses (filters, coils, casing) K_int * Q^2 are taken off before the
fan discharge, so the discharge static seen by the duct and by the high
static switch is
  P_dis = P0 * N^2 - (a + K_int) * Q^2
which gives the fan's delivery for a given discharge static directly.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class Fan:
    design_cfm: float = 20000.0
    design_tsp: float = 4.5        # total static at design flow, full speed
    shutoff_in: float = 6.0        # shutoff pressure at full speed
    internal_loss_in: float = 2.0  # filters + coils + casing at design flow

    def __post_init__(self) -> None:
        D = self.design_cfm
        self.a = (self.shutoff_in - self.design_tsp) / (D * D)
        self.k_int = self.internal_loss_in / (D * D)

    def flow(self, speed: float, p_dis: float) -> float:
        """Delivered cfm at a given speed and discharge static (no reverse flow)."""
        head = self.shutoff_in * speed * speed - p_dis
        if head <= 0.0:
            return 0.0
        return math.sqrt(head / (self.a + self.k_int))

    def max_discharge(self, speed: float) -> float:
        """Discharge static at zero flow (fan dead-headed)."""
        return self.shutoff_in * speed * speed

    def total_pressure(self, speed: float, q: float) -> float:
        return self.shutoff_in * speed * speed - self.a * q * q
