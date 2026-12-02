"""
Saturated steam properties and a steam control valve with an electric actuator.

Steam table: saturation temperature and latent heat from about 1 psia to
50 psia (35 psig), interpolated in log(pressure). Enough for low-pressure
heating steam and a converter shell that runs in vacuum.

Valve flow (saturated steam, lb/h), the usual control-valve sizing form:
    subcritical:  W = 2.1 * Cv * sqrt((P1 - P2) * (P1 + P2))       P in psia
    critical:     P2 below 0.58 * P1, the flow stops rising (choked) *(A)*

The valve's lift-to-flow relation (SteamValve.flow_fraction):
- the stem moves over the whole stroke, but the plug passes no steam until the
  stem reaches dead_pct (the oversized valve: the first 18 % of stroke does
  nothing);
- above that, flow rises linearly with lift *(A)*, to Cv at full stroke.

Actuator (ElectricActuator): drives at full speed toward the command (stroke_s
for 0-100 %), stops inside a small deadband, optional hysteresis (backlash
between stem and plug). When power is cut (high limit), a spring returns it
closed in spring_s.
"""

from __future__ import annotations

import bisect
import math
from dataclasses import dataclass

PSIA_ATM = 14.696

# psia, T_sat (F), h_fg (Btu/lb)
_TABLE = [
    (1.0, 101.7, 1036.0), (2.0, 126.0, 1022.1), (3.0, 141.4, 1013.1), (4.0, 152.9, 1006.4),
    (5.0, 162.2, 1001.0), (6.0, 170.0, 996.2), (8.0, 182.8, 988.4), (10.0, 193.2, 982.1),
    (12.0, 201.9, 976.7), (PSIA_ATM, 212.0, 970.3), (16.0, 216.3, 967.6), (18.0, 222.4, 963.6),
    (20.0, 228.0, 960.1), (25.0, 240.1, 952.1), (30.0, 250.3, 945.2), (35.0, 259.3, 939.2),
    (40.0, 267.2, 933.7), (45.0, 274.4, 928.6), (50.0, 281.0, 924.0),
]
_LNP = [math.log(r[0]) for r in _TABLE]
_TS = [r[1] for r in _TABLE]
_HFG = [r[2] for r in _TABLE]


def _interp(xs, ys, x):
    if x <= xs[0]:
        i = 1
    elif x >= xs[-1]:
        i = len(xs) - 1
    else:
        i = bisect.bisect_right(xs, x)
    x0, x1, y0, y1 = xs[i - 1], xs[i], ys[i - 1], ys[i]
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


def tsat(psia: float) -> float:
    """Saturation temperature, F."""
    return _interp(_LNP, _TS, math.log(max(psia, 0.2)))


def hfg(psia: float) -> float:
    """Latent heat, Btu/lb."""
    return _interp(_LNP, _HFG, math.log(max(psia, 0.2)))


def psat(t_f: float) -> float:
    """Saturation pressure for a temperature, psia."""
    return math.exp(_interp(_TS, _LNP, t_f))


def psig(psia: float) -> float:
    return psia - PSIA_ATM


CRITICAL_RATIO = 0.58


def steam_flow(cv: float, p1: float, p2: float) -> float:
    """Saturated steam through a valve of flow coefficient cv, lb/h (pressures psia)."""
    if cv <= 0.0 or p2 >= p1:
        return 0.0
    p2 = max(p2, CRITICAL_RATIO * p1)
    return 2.1 * cv * math.sqrt((p1 - p2) * (p1 + p2))


@dataclass
class SteamValve:
    cv: float = 50.0                 # at full stroke
    dead_pct: float = 18.0           # stem travel before the plug passes any steam

    def flow_fraction(self, stem_pct: float) -> float:
        """Fraction of the full-stroke Cv at this stem position."""
        if stem_pct <= self.dead_pct:
            return 0.0
        return min(1.0, (stem_pct - self.dead_pct) / max(1e-6, 100.0 - self.dead_pct))

    def cv_at(self, stem_pct: float) -> float:
        return self.cv * self.flow_fraction(stem_pct)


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
