"""
Tuning scores for a response to a start-up or a setpoint / load step.

Given samples (t, pv) after the step and the setpoint:
- rise_s:        time from the start to first reaching 90 % of the change
- overshoot_pct: largest excursion past the setpoint, % of the change
- settle_s:      time after which PV stays within the band (default ±5 % of
                 the change, at least ±0.05 in.)
- iae:           integral of |SP - PV| dt
- period_s:      average period of the oscillation, when PV crosses the
                 setpoint at least four times (useful for ultimate-gain tuning)
"""

from __future__ import annotations

from typing import Dict, List, Optional, Sequence, Tuple


def response_scores(samples: Sequence[Tuple[float, float]], sp: float, start_pv: Optional[float] = None,
                    band_pct: float = 5.0, band_min: float = 0.05) -> Dict[str, Optional[float]]:
    if len(samples) < 2:
        return {"rise_s": None, "overshoot_pct": None, "settle_s": None, "iae": None, "period_s": None}
    t0, pv0 = samples[0]
    pv0 = pv0 if start_pv is None else start_pv
    change = sp - pv0
    span = abs(change) or 1e-9
    up = change >= 0
    band = max(band_min, abs(change) * band_pct / 100.0)

    rise = None
    peak = 0.0
    iae = 0.0
    crossings: List[float] = []
    settle = None
    prev_t, prev_pv = samples[0]
    for t, pv in samples:
        if rise is None and ((pv - pv0) * (1 if up else -1)) >= 0.9 * span:
            rise = t - t0
        past = (pv - sp) if up else (sp - pv)
        peak = max(peak, past)
        iae += abs(sp - pv) * (t - prev_t)
        if (prev_pv - sp) * (pv - sp) < 0:
            crossings.append(t)
        if abs(pv - sp) > band:
            settle = None
        elif settle is None:
            settle = t - t0
        prev_t, prev_pv = t, pv
    period = None
    if len(crossings) >= 4:
        gaps = [b - a for a, b in zip(crossings, crossings[1:])]
        period = 2.0 * sum(gaps) / len(gaps)
    return {"rise_s": rise, "overshoot_pct": 100.0 * peak / span if rise is not None else None,
            "settle_s": settle, "iae": iae, "period_s": period}
