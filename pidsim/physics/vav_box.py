"""
Pressure-independent VAV box (cooling only, for the duct static scenarios).

Air path from its trunk tap:  branch duct  ->  box damper  ->  box, coil,
downstream duct, diffusers  ->  room (0 in.).

- Branch loss:  branch_loss_in at box_max_cfm (K_b * Q^2). This is what makes
  boxes far from the fan, or on long / small branches, satisfy later.
- Box fully open passes box_max_cfm at open_static_in of inlet static (box +
  coil + downstream losses at max flow).
- Damper: round single blade, 1 % leakage. Conductance fraction
  leak + (1 - leak) * pos^exponent.
- Box flow loop: the box controller compares measured airflow with its
  airflow setpoint and drives a floating actuator. Inside the deadband it
  holds. Outside, it drives at a speed proportional to the error (full speed
  at 25 % error). Full stroke takes stroke_s.

The whole path at a tap pressure P_tap:
    Q = sqrt(P_tap / (K_b + 1 / C_d^2))      C_d = C_open * fraction(pos)
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class VavBox:
    tag: str
    box_max_cfm: float = 1600.0
    box_min_cfm: float = 400.0
    trunk_position: float = 0.5      # 0 = at the fan, 1 = end of the trunk
    branch_loss_in: float = 0.2      # branch duct loss at box_max_cfm
    open_static_in: float = 0.6      # inlet static that delivers box_max_cfm fully open
    stroke_s: float = 150.0          # damper actuator full stroke
    deadband_pct: float = 5.0        # airflow deadband, % of setpoint
    full_speed_error_pct: float = 25.0
    leak: float = 0.01
    exponent: float = 1.8
    demand_factor: float = 1.0       # this box's share of the scenario demand
    description: str = ""

    # state
    pos: float = 1.0                 # damper position 0..1
    flow_sp: float = 0.0             # airflow setpoint, cfm
    q: float = 0.0                   # airflow, cfm
    p_tap: float = 0.0               # trunk static at the tap
    p_inlet: float = 0.0             # static at the box inlet
    stuck_at: float | None = None    # fault: damper stuck at this position
    branch_closed: bool = False      # fault: fire damper closed in the branch
    loop_gain: float = 1.0           # >1 makes the box loop hunt
    sp_override: float | None = None  # instructor's airflow setpoint for this box (None = follow demand)
    _drive: float = field(default=0.0, repr=False)

    def __post_init__(self) -> None:
        self.c_open = self.box_max_cfm / math.sqrt(self.open_static_in)
        self.k_branch = self.branch_loss_in / (self.box_max_cfm ** 2)

    def reset(self, pos: float = 1.0) -> None:
        self.pos = pos
        self.q = 0.0
        self.p_tap = 0.0
        self.p_inlet = 0.0
        self._drive = 0.0

    # ----- hydraulics -------------------------------------------------------

    def fraction(self, pos: float | None = None) -> float:
        pos = self.pos if pos is None else pos
        pos = max(0.0, min(1.0, pos))
        return self.leak + (1.0 - self.leak) * pos ** self.exponent

    def resistance(self) -> float:
        """Total K (in. per cfm^2) from the tap to the room at the current damper position."""
        if self.branch_closed:
            return float("inf")
        cd = self.c_open * self.fraction()
        return self.k_branch + 1.0 / (cd * cd)

    def flow_at(self, p_tap: float) -> float:
        if p_tap <= 0.0:
            return 0.0
        r = self.resistance()
        return 0.0 if math.isinf(r) else math.sqrt(p_tap / r)

    def settle(self, p_tap: float) -> None:
        """Record the hydraulic state for this tap pressure."""
        self.p_tap = max(0.0, p_tap)
        self.q = self.flow_at(self.p_tap)
        self.p_inlet = max(0.0, self.p_tap - self.k_branch * self.q * self.q)

    # ----- box controller ---------------------------------------------------

    def set_demand(self, demand_pct: float) -> None:
        """Airflow setpoint from the scenario demand, unless the instructor set this box by hand."""
        if self.sp_override is not None:
            self.flow_sp = max(0.0, min(self.box_max_cfm, self.sp_override))
            return
        sp = self.box_max_cfm * self.demand_factor * demand_pct / 100.0
        self.flow_sp = max(self.box_min_cfm, min(self.box_max_cfm, sp))

    def control(self, h: float, enabled: bool = True) -> None:
        """Move the damper one step toward the airflow setpoint."""
        if self.stuck_at is not None:
            self.pos = max(0.0, min(1.0, self.stuck_at))
            return
        if not enabled:
            return
        sp = max(self.flow_sp, 1.0)
        err_pct = (sp - self.q) / sp * 100.0
        if abs(err_pct) <= self.deadband_pct:
            self._drive = 0.0
        else:
            self._drive = max(-1.0, min(1.0, self.loop_gain * err_pct / self.full_speed_error_pct))
        self.pos = max(0.0, min(1.0, self.pos + self._drive * h / self.stroke_s))

    @property
    def satisfied(self) -> bool:
        """Getting its airflow setpoint (within the deadband)."""
        return self.q >= self.flow_sp * (1.0 - self.deadband_pct / 100.0)

    @property
    def starved(self) -> bool:
        """Wide open and still short of its setpoint: the duct static is too low for it."""
        return self.pos > 0.98 and not self.satisfied
