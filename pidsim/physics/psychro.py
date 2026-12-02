"""
Moist air at sea level, IP units (F, lb water per lb dry air, Btu per lb dry air).

Enough for a cooling coil: saturation humidity ratio, dew point and enthalpy.
Saturation pressure from the Magnus form (good to a few tenths of a F over
30-110 F).
"""

from __future__ import annotations

import math

P_KPA = 101.325


def _c(t_f: float) -> float:
    return (t_f - 32.0) / 1.8


def p_sat_kpa(t_f: float) -> float:
    tc = _c(max(-60.0, min(200.0, t_f)))
    return 0.61094 * math.exp(17.625 * tc / (tc + 243.04))


def w_sat(t_f: float) -> float:
    """Saturation humidity ratio, lb/lb."""
    e = p_sat_kpa(t_f)
    return 0.622 * e / (P_KPA - e)


def w_from_dew_point(td_f: float) -> float:
    return w_sat(td_f)


def dew_point(w: float) -> float:
    """Dew point (F) for a humidity ratio."""
    e = max(1e-6, w * P_KPA / (0.622 + w))
    a = math.log(e / 0.61094)
    tc = 243.04 * a / (17.625 - a)
    return tc * 1.8 + 32.0


def enthalpy(t_f: float, w: float) -> float:
    """Btu per lb dry air."""
    return 0.24 * t_f + w * (1061.0 + 0.444 * t_f)


def h_sat(t_f: float) -> float:
    return enthalpy(t_f, w_sat(t_f))


def w_from_h(h: float, t_f: float) -> float:
    return (h - 0.24 * t_f) / (1061.0 + 0.444 * t_f)
