"""
Duct static pressure transmitter (0-5 in. w.c. by default).

- Tubing lag: a short first-order lag in the sensing tube.
- Damping: the transmitter's selectable output damping (time constant).
- Turbulence: the static tap sees random fluctuation that grows with duct
  velocity, low-pass filtered so it looks like real duct noise rather than
  white noise.
- The output is clamped to the transmitter range, so an over-range reads
  full scale.
- Fault: tube off reads 0.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field


@dataclass
class PressureTransmitter:
    range_in: float = 5.0
    damping_s: float = 1.0
    tube_lag_s: float = 0.3
    noise_in: float = 0.015          # 1-sigma turbulence at design velocity
    noise_corr_s: float = 0.5        # turbulence correlation time
    seed: int | None = None

    tube: float = 0.0
    out: float = 0.0
    tube_off: bool = False
    _n: float = 0.0
    rng: random.Random = field(default=None, repr=False)

    def __post_init__(self) -> None:
        self.rng = random.Random(self.seed)

    def reset(self) -> None:
        self.tube = 0.0
        self.out = 0.0
        self._n = 0.0

    def step(self, h: float, p_true: float, velocity_pu: float = 1.0) -> float:
        # turbulence: Ornstein-Uhlenbeck process, sigma scaled with velocity^2
        if self.noise_in > 0:
            a = math.exp(-h / max(self.noise_corr_s, 1e-3))
            self._n = a * self._n + math.sqrt(1 - a * a) * self.rng.gauss(0.0, 1.0)
        seen = 0.0 if self.tube_off else p_true + self._n * self.noise_in * velocity_pu * velocity_pu
        self.tube += (seen - self.tube) * min(1.0, h / max(self.tube_lag_s, 1e-3))
        self.out += (self.tube - self.out) * min(1.0, h / max(self.damping_s, 1e-3))
        return self.reading

    @property
    def reading(self) -> float:
        return max(0.0, min(self.range_in, self.out))
