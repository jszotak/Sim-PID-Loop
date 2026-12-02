"""
Scenario base class.

A scenario is one process the trainee's PID loop controls. It is an
EquipmentModel (inputs, signals, faults, parameters; see models/base.py), so
the BACnet layer copied from building_simulator can serve it unchanged, plus:

- STEP_S: the fixed physics step. The physics never depends on how often the
  controller executes its PID or how often BACnet writes arrive.
- a timeline of scripted events ("at 300 s, set_demand 60"), from the
  scenario YAML;
- loop(): which signal is the loop's process variable, which input is its
  output, and the setpoint, for the trend page and the tuning scores.
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional

from ..models.base import EquipmentModel


class Scenario(EquipmentModel):
    STEP_S = 0.05
    MAX_SUBSTEP = 0.05
    PV: str = ""            # process variable signal
    OUTPUT: str = ""        # loop output input
    SETPOINT_INPUT: str = ""  # input the controller may write its setpoint to (optional)

    # ----- what the trend and the page show (each scenario fills these in) -----
    PV_UNITS: str = ""              # for marks and scores, e.g. "in." or "F"
    SCORE_BAND_MIN: float = 0.05    # smallest settling band, PV units
    TRUE_SIGNAL: str = ""           # PV without sensor lag / noise, trend field "true"
    TREND_FIELDS: List[tuple] = []  # (trend field, signal) after t, pv, true, sp, out
    TRIP_FIELD: str = ""            # trend field that is False while a safety is tripped (shaded)
    PEAKS: List[tuple] = []         # (trend field, scores key[, "min"]): highest (or lowest) since the mark
    DIRECT_ACTING: bool = False     # output rises when PV is above setpoint (economizer on MAT)

    @classmethod
    def trend_fields(cls) -> List[str]:
        return ["t", "pv", "true", "sp", "out"] + [f for f, _ in cls.TREND_FIELDS] + ["cmd"]

    def page_spec(self) -> Dict[str, Any]:
        """Trend panels, hover rows, score rows and page sections (pidsim/static/index.html)."""
        return {}

    def tiles(self) -> List[Dict[str, Any]]:
        """Summary tiles: {label, text} or {label, status: {ok, good, bad, warn}}."""
        return []

    def side_table(self) -> Optional[Dict[str, Any]]:
        """A generic table for the page: {title, subtitle, rows: [[label, value], ...]}."""
        return None

    def __init__(self, params: Optional[Dict[str, Any]] = None, seed: Optional[int] = None,
                 timeline: Optional[List[Dict[str, Any]]] = None):
        self.timeline = sorted((dict(e) for e in (timeline or [])), key=lambda e: float(e["at"]))
        self._next_event = 0
        self.events: List[str] = []
        super().__init__(params, seed)

    def step(self, dt: float) -> None:
        """Advance dt seconds in fixed STEP_S steps (a remainder is carried, never stretched)."""
        self._carry = getattr(self, "_carry", 0.0) + dt
        while self._carry >= self.STEP_S - 1e-9:
            self._run_timeline()
            self._step(self.STEP_S)
            self.sim_time += self.STEP_S
            self._carry -= self.STEP_S
        self._publish()

    def _run_timeline(self) -> None:
        while self._next_event < len(self.timeline) and self.timeline[self._next_event]["at"] <= self.sim_time:
            e = self.timeline[self._next_event]
            self._next_event += 1
            for k, v in e.items():
                if k == "at":
                    continue
                self.log(f"timeline: {k} {v}")
                self.apply_event(k, v)

    def apply_event(self, name: str, value: Any) -> None:
        """A timeline entry or a disturbance button. Inputs, faults and actions all work."""
        if name in self.inputs:
            self.set_input(name, value)
        elif name in self.faults:
            if isinstance(value, bool) or value is None:
                self.set_fault(name, bool(value) if value is not None else True)
            else:
                self.set_fault(name, True, float(value))
        else:
            self.action(name, value)

    def log(self, text: str) -> None:
        self.events.append(f"{self.sim_time:8.1f} s  {text}")

    def loop(self) -> Dict[str, Any]:
        sp = self.inputs.get(self.SETPOINT_INPUT) if self.SETPOINT_INPUT else None
        return {"pv": self.signals.get(self.PV), "output": self.inputs.get(self.OUTPUT),
                "setpoint": sp if sp is not None and sp >= 0 else None}
