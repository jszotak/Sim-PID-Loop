"""Temperature sensor: first-order lag (thermowell, averaging element) plus correlated noise."""

from __future__ import annotations

import math
from typing import Optional


class TempSensor:
    """Thermowell lag plus a little noise; a failed sensor reads a fixed value."""

    def __init__(self, lag_s: float, noise_f: float, rng, temp: float):
        self.lag_s, self.noise_f, self.rng = lag_s, noise_f, rng
        self.well = temp
        self._n = 0.0
        self.failed_value: Optional[float] = None

    def step(self, h: float, t_true: float) -> None:
        self.well += (t_true - self.well) * min(1.0, h / max(self.lag_s, 1e-3))
        if self.noise_f > 0:
            a = math.exp(-h / 2.0)
            self._n = a * self._n + math.sqrt(1 - a * a) * self.rng.gauss(0.0, 1.0)

    @property
    def reading(self) -> float:
        if self.failed_value is not None:
            return self.failed_value
        return self.well + self._n * self.noise_f
