"""
Scenario 4: chiller minimum flow bypass valve (docs/MIN_FLOW_BYPASS_DESIGN.md).

The trainee's controller runs the bypass loop:
  PV      chw_flow     chiller evaporator flow, gpm (flow meter)
  output  byp_cmd      bypass valve command, 0-100 % open
  start   plant_en     plant enable: pump starts, chiller starts once flow is proven

The simulator runs the pump's own DP loop (out of the trainee's reach): a PI
on the remote DP transmitter drives the VFD. Water is incompressible, so each
50 ms step solves the hydraulics instantly:

  pump (P0*s^2 - a*Q^2) -> chiller evaporator + plant piping (K_ch) -> supply header
  supply header -> bypass valve (Cv * pos) -> return header
  supply header -> distribution (K_d) -> remote DP sensor -> coils (conductance Cc) -> return

  header DP P:   Q_pump(P) = Q_bypass(P) + Q_building(P)

Opening the bypass lowers the system resistance: the header and remote DP drop,
the pump loop speeds the pump up, and the chiller flow rises a second time.
Closing it does the reverse. The building's coil valves follow their own
temperature loops: the coil conductance drifts (about 2 min) toward whatever
gives load % x design flow at the DP they see.

Chiller: starts start_delay_s after flow is proven; below trip_gpm for
trip_delay_s it trips on low flow, waits anti_recycle_s, then restarts on its
own once flow is proven again.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional

from ..mockpid import MockPid
from ..models.base import FaultDef, ParamInfo, SignalDef
from ..physics.actuator import ElectricActuator
from ..physics.temperature import TempSensor
from .base import Scenario

PRESETS = {"slow": (2.0, 40.0), "medium": (4.0, 20.0), "fast": (6.0, 6.0)}   # pump loop Kp %/psi, Ti s


def _solve(f, lo: float, hi: float, iters: int = 50) -> float:
    """Root of a decreasing f on [lo, hi]."""
    for _ in range(iters):
        m = 0.5 * (lo + hi)
        if f(m) > 0:
            lo = m
        else:
            hi = m
    return 0.5 * (lo + hi)


class MinFlowBypass(Scenario):
    TYPE = "min_flow_bypass"
    DESCRIPTION = "Variable primary chilled water plant, chiller minimum flow on the bypass valve"
    PV = "chw_flow"
    OUTPUT = "byp_cmd"
    SETPOINT_INPUT = "loop_sp"
    PV_UNITS = "gpm"
    SCORE_BAND_MIN = 10.0
    TRUE_SIGNAL = "chw_flow_actual"
    TREND_FIELDS = [("byp", "byp_pos"), ("speed", "chwp_spd"), ("dp", "chw_dp"), ("dpsp", "dp_sp"),
                    ("trip", "trip_gpm"), ("bypq", "byp_gpm"), ("bldg", "bldg_gpm"), ("header", "header_dp"),
                    ("gain", "process_gain"), ("flow_ok", "chlr_lowflow"), ("running", "chlr_status")]
    TRIP_FIELD = "flow_ok"
    PEAKS = [("true", "low_flow", "min")]

    DEFAULTS: Dict[str, Any] = {
        # plant
        "design_gpm": 1200.0,
        "pump_shutoff_psi": 42.0,
        "pump_design_psi": 32.0,      # at design flow, full speed
        "chiller_loss_psi": 12.0,     # evaporator + plant piping at design flow
        "dist_loss_psi": 8.0,         # distribution out to the remote DP sensor at design flow
        "vfd_ramp_s": 30.0,           # 0-100 %
        "min_speed_pct": 25.0,
        # pump DP loop (the simulator's, not the trainee's)
        "dp_sp_psi": 12.0,
        "dp_location": "remote",      # remote (across the far coil) or header (at the plant, across the bypass)
        "pump_loop": "medium",
        "pump_kp": 0.0,               # 0 = from the preset
        "pump_ti_s": 0.0,
        "pump_interval_s": 1.0,
        "vfd_hand_pct": 70.0,         # speed when the VFD is in hand (fault)
        # bypass valve
        "bypass_cv": 1000.0,          # gpm per sqrt(psi), wide open; linear. Line size: about 7x what minimum flow needs
        "stroke_s": 30.0,
        # building
        "load_pct": 60.0,
        "coil_tau_s": 120.0,          # coil valves' own temperature loops
        # chiller
        "start_delay_s": 30.0,
        "trip_gpm": 270.0,
        "trip_delay_s": 10.0,
        "anti_recycle_s": 60.0,
        "min_flow_sp": 315.0,         # the trainee's setpoint, for the demo and the page (LOOP_SP overrides)
        # sensors
        "flow_damping_s": 2.0,
        "flow_noise_gpm": 2.0,
        "dp_damping_s": 1.0,
    }
    PARAM_INFO = {
        "load_pct": ParamInfo("", "Building load", "Conditions", "%", minimum=0, maximum=100),
        "min_flow_sp": ParamInfo("", "Minimum flow setpoint (reference; LOOP_SP overrides)", "Chiller", "gpm",
                                 minimum=0, maximum=1200),
        "trip_gpm": ParamInfo("", "Chiller low flow trip", "Chiller", "gpm", minimum=50, maximum=1000),
        "trip_delay_s": ParamInfo("", "Low flow trip delay", "Chiller", "s", minimum=0, maximum=120),
        "anti_recycle_s": ParamInfo("", "Restart delay after a trip", "Chiller", "s", minimum=0, maximum=1800),
        "dp_sp_psi": ParamInfo("", "Pump DP setpoint (remote)", "Pump loop", "psi", minimum=3, maximum=30),
        "pump_loop": ParamInfo("", "Pump loop speed", "Pump loop", "", choices=["slow", "medium", "fast"]),
        "dp_location": ParamInfo("", "DP sensor location", "Pump loop", "", choices=["remote", "header"]),
        "pump_kp": ParamInfo("", "Pump loop Kp (0 = preset)", "Pump loop", "%/psi", minimum=0, maximum=100),
        "pump_ti_s": ParamInfo("", "Pump loop Ti (0 = preset)", "Pump loop", "s", minimum=0, maximum=600),
        "vfd_ramp_s": ParamInfo("", "VFD ramp, 0-100 %", "Pump loop", "s", minimum=1, maximum=300),
        "stroke_s": ParamInfo("", "Bypass valve stroke", "Bypass valve", "s", minimum=5, maximum=300),
        "bypass_cv": ParamInfo("", "Bypass valve Cv, wide open (at reset)", "Bypass valve", "", minimum=20, maximum=5000),
        "coil_tau_s": ParamInfo("", "Coil valve loops (time constant)", "Building", "s", minimum=5, maximum=1800),
        "flow_damping_s": ParamInfo("", "Flow meter damping", "Sensors", "s", minimum=0.1, maximum=30),
        "flow_noise_gpm": ParamInfo("", "Flow meter noise", "Sensors", "gpm", minimum=0, maximum=50),
    }
    CONDITIONS = ["load_pct"]

    INPUTS = [
        SignalDef("byp_cmd", "analog", "percent", "Bypass valve command (loop output)", 0.0),
        SignalDef("plant_en", "binary", "", "Plant enable (pump, then chiller)", False),
        SignalDef("loop_sp", "analog", "usGallonsPerMinute", "Loop setpoint written by the controller (-1 = none)", -1.0),
    ]
    SIGNALS = [
        SignalDef("chw_flow", "analog", "usGallonsPerMinute", "Chiller evaporator flow (flow meter)", 0.0),
        SignalDef("chw_flow_actual", "analog", "usGallonsPerMinute", "True chiller evaporator flow", 0.0),
        SignalDef("chw_dp", "analog", "poundsForcePerSquareInch", "Remote DP (transmitter)", 0.0),
        SignalDef("dp_sp", "analog", "poundsForcePerSquareInch", "Pump DP setpoint", 0.0),
        SignalDef("chwp_spd", "analog", "percent", "Pump speed (VFD feedback)", 0.0),
        SignalDef("chwp_status", "binary", "", "Pump status", False),
        SignalDef("chlr_status", "binary", "", "Chiller running", False),
        SignalDef("chlr_lowflow", "binary", "", "Chiller low flow alarm (closed = normal)", True),
        SignalDef("byp_pos", "analog", "percent", "Bypass valve position", 0.0),
        SignalDef("byp_gpm", "analog", "usGallonsPerMinute", "Bypass flow", 0.0),
        SignalDef("bldg_gpm", "analog", "usGallonsPerMinute", "Building (coil) flow", 0.0),
        SignalDef("coil_demand_gpm", "analog", "usGallonsPerMinute", "What the coil valves are after (load x design)", 0.0),
        SignalDef("header_dp", "analog", "poundsForcePerSquareInch", "Header DP at the plant (across the bypass)", 0.0),
        SignalDef("pump_cmd", "analog", "percent", "Pump loop output (speed command)", 0.0),
        SignalDef("trip_gpm", "analog", "usGallonsPerMinute", "Chiller low flow trip point", 0.0),
        SignalDef("recycle_left", "analog", "seconds", "Chiller restart delay left", 0.0),
        SignalDef("trips", "analog", "noUnits", "Low flow trips since reset", 0.0),
        SignalDef("process_gain", "analog", "noUnits", "Chiller flow per 1 % of bypass right now, pump speed held (gpm/%)", 0.0),
        SignalDef("steady_gain", "analog", "noUnits", "Chiller flow per 1 % of bypass once the pump loop restores DP (gpm/%)", 0.0),
    ]
    FAULTS = [
        FaultDef("valve_stuck", "Bypass valve stuck where it is", "Bypass valve"),
        FaultDef("meter_failed", "Flow meter failed (reads 0)", "Sensors"),
        FaultDef("meter_drift", "Flow meter reads high (value = %)", "Sensors", kind="number", default=10.0),
        FaultDef("dp_failed", "DP transmitter failed (reads 0: pump runs up)", "Sensors"),
        FaultDef("vfd_hand", "VFD in hand at a fixed speed (pump loop out)", "Pump"),
        FaultDef("coil_stuck_open", "A coil valve stuck open (building flow can't drop below 15 %)", "Building"),
    ]
    ACTIONS = ["set_load", "load_ramp", "ahu_shutdown", "set_dp_sp", "clear_recycle"]

    # ----- build / reset ------------------------------------------------------

    def reset(self) -> None:
        p = self.p
        if p["pump_loop"] not in PRESETS:
            raise ValueError(f"pump_loop must be one of {sorted(PRESETS)}")
        if p["dp_location"] not in ("remote", "header"):
            raise ValueError("dp_location must be remote or header")
        self._carry = 0.0
        q = p["design_gpm"]
        self.a = (p["pump_shutoff_psi"] - p["pump_design_psi"]) / q ** 2
        self.k_ch = p["chiller_loss_psi"] / q ** 2
        self.k_d = p["dist_loss_psi"] / q ** 2
        self.act = ElectricActuator(stroke_s=p["stroke_s"])
        self.pid = MockPid(interval_s=p["pump_interval_s"], out_min=p["min_speed_pct"], out_max=100.0, reverse=True)
        self._pump_tuning()
        self.speed = 0.0                       # VFD, per unit
        self.pump_on = False
        self.cc = self._cc_target(p["dp_sp_psi"])
        self.load_target: Optional[float] = None
        self.load_rate = 0.0
        self.fast_left = 0.0                   # AHU shutdown: coil valves slam
        self.h = {"qe": 0.0, "qb": 0.0, "qbl": 0.0, "P": 0.0, "rem": 0.0}
        self.chiller = "off"                   # off | starting | running | tripped
        self.timer = 0.0
        self.low_for = 0.0
        self.trips = 0
        self.gain = self.sgain = 0.0
        self._gain_timer = 0.0
        self.flow_meter = TempSensor(p["flow_damping_s"], p["flow_noise_gpm"], self.rng, 0.0)
        self.dp_xmtr = TempSensor(p["dp_damping_s"], 0.02, self.rng, 0.0)

    def _pump_tuning(self) -> None:
        p = self.p
        kp, ti = PRESETS[p["pump_loop"]]
        self.pid.kp = p["pump_kp"] or kp
        self.pid.ti_s = p["pump_ti_s"] or ti
        self.pid.interval_s = p["pump_interval_s"]

    def set_param(self, name: str, value: Any) -> None:
        super().set_param(name, value)
        p = self.p
        self.act.stroke_s = p["stroke_s"]
        self.flow_meter.lag_s, self.flow_meter.noise_f = p["flow_damping_s"], p["flow_noise_gpm"]
        self._pump_tuning()
        if name == "load_pct":
            self.load_target = None

    def _cc_target(self, dp_remote: float) -> float:
        """Coil conductance that gives load x design flow at this remote DP."""
        p = self.p
        load = max(p["load_pct"], 15.0 if self.fault("coil_stuck_open") else 0.0) / 100.0
        return load * p["design_gpm"] / math.sqrt(max(dp_remote, 0.5))

    # ----- hydraulics -------------------------------------------------------------

    def hydraulics(self, speed: float, byp_pct: float, cc: float) -> Dict[str, float]:
        if speed <= 1e-3:
            return {"qe": 0.0, "qb": 0.0, "qbl": 0.0, "P": 0.0, "rem": 0.0}
        p = self.p
        p0 = p["pump_shutoff_psi"] * speed * speed
        cb = p["bypass_cv"] * max(0.0, min(100.0, byp_pct)) / 100.0
        k_bl = self.k_d + (1.0 / (cc * cc) if cc > 1e-6 else float("inf"))

        def q_pump(P):
            return math.sqrt(max(0.0, p0 - P) / (self.a + self.k_ch))

        def q_out(P):
            return cb * math.sqrt(P) + (0.0 if math.isinf(k_bl) else math.sqrt(P / k_bl))

        P = _solve(lambda P: q_pump(P) - q_out(P), 0.0, p0, 45)
        qb = cb * math.sqrt(P)
        qbl = 0.0 if math.isinf(k_bl) else math.sqrt(P / k_bl)
        return {"qe": q_pump(P), "qb": qb, "qbl": qbl, "P": P, "rem": P - self.k_d * qbl * qbl}

    def _dp_of(self, hyd: Dict[str, float]) -> float:
        """What the pump's DP transmitter sees."""
        return hyd["P"] if self.p["dp_location"] == "header" else hyd["rem"]

    def speed_for_dp(self, byp_pct: float, cc: float, dp: float) -> float:
        """Pump speed that holds the DP transmitter at dp (what the pump loop settles to)."""
        return _solve(lambda s: dp - self._dp_of(self.hydraulics(s, byp_pct, cc)), 0.05, 1.2, 40)

    def _gains(self) -> None:
        if self.speed < 0.1:
            self.gain = self.sgain = 0.0
            return
        x = self.act.stem
        lo, hi = max(0.0, x - 0.5), min(100.0, x + 0.5)
        self.gain = (self.hydraulics(self.speed, hi, self.cc)["qe"] - self.hydraulics(self.speed, lo, self.cc)["qe"]) / (hi - lo)
        dp = self.p["dp_sp_psi"]
        a = self.hydraulics(self.speed_for_dp(lo, self.cc, dp), lo, self.cc)["qe"]
        b = self.hydraulics(self.speed_for_dp(hi, self.cc, dp), hi, self.cc)["qe"]
        self.sgain = (b - a) / (hi - lo)

    # ----- actions ---------------------------------------------------------------

    def action(self, name: str, value: Any = None) -> None:
        if name == "set_load":
            self.set_param("load_pct", float(value))
            self.log(f"building load {float(value):.0f} %")
        elif name == "load_ramp":
            # {"to": 10, "s": 30} from the page, or "10/30" in a timeline
            if isinstance(value, dict):
                to, secs = float(value["to"]), float(value.get("s", 30))
            else:
                a, _, b = str(value).partition("/")
                to, secs = float(a), float(b or 30)
            self.load_target = max(0.0, min(100.0, to))
            self.load_rate = abs(self.load_target - self.p["load_pct"]) / max(secs, 0.1)
            self.log(f"building load ramps to {to:.0f} % over {secs:.0f} s")
        elif name == "ahu_shutdown":
            new = max(0.0, self.p["load_pct"] - 20.0)
            self.p["load_pct"] = new
            self.load_target = None
            self.fast_left = 5.0
            self.log(f"AHU shut down: coil valves slam, load {new:.0f} %")
        elif name == "set_dp_sp":
            self.set_param("dp_sp_psi", float(value))
            self.log(f"pump DP setpoint {float(value):.1f} psi")
        elif name == "clear_recycle":
            if self.chiller == "tripped":
                self.timer = 0.0
                self.log("chiller restart delay cleared")
        else:
            raise KeyError(f"{self.TYPE}: no action named {name!r}")

    # ----- physics ----------------------------------------------------------------

    def _step(self, h: float) -> None:
        p = self.p
        # building load ramp
        if self.load_target is not None:
            d = self.load_target - p["load_pct"]
            stepv = self.load_rate * h
            p["load_pct"] = self.load_target if abs(d) <= stepv else p["load_pct"] + math.copysign(stepv, d)
            if p["load_pct"] == self.load_target:
                self.load_target = None
        # pump: its own DP loop on the (possibly failed) DP transmitter
        self.pump_on = bool(self.inputs["plant_en"])
        dp_seen = 0.0 if self.fault("dp_failed") else self.dp_xmtr.reading
        if self.pump_on:
            cmd = p["vfd_hand_pct"] if self.fault("vfd_hand") else self.pid.step(h, dp_seen, p["dp_sp_psi"])
        else:
            self.pid.reset()
            cmd = 0.0
        self.pump_cmd = cmd
        rate = h / p["vfd_ramp_s"]
        self.speed += max(-rate, min(rate, cmd / 100.0 - self.speed))
        # bypass valve
        stem = self.act.step(h, float(self.inputs["byp_cmd"]), stuck=self.fault("valve_stuck"))
        # coil valves: their own loops move the conductance toward load x design at the DP they see
        hyd = self.hydraulics(self.speed, stem, self.cc)
        if self.pump_on and self.speed > 0.05:
            tau = 2.0 if self.fast_left > 0 else p["coil_tau_s"]
            self.cc += (self._cc_target(hyd["rem"]) - self.cc) * min(1.0, h / tau)
            hyd = self.hydraulics(self.speed, stem, self.cc)
        self.fast_left = max(0.0, self.fast_left - h)
        self.h = hyd
        # sensors
        drift = 1.0 + (self.fault_value("meter_drift") / 100.0 if self.fault("meter_drift") else 0.0)
        self.flow_meter.failed_value = 0.0 if self.fault("meter_failed") else None
        self.flow_meter.step(h, hyd["qe"] * drift)
        self.dp_xmtr.step(h, self._dp_of(hyd))
        # chiller
        q = hyd["qe"]
        if self.chiller == "off":
            if self.pump_on and q >= p["trip_gpm"]:
                self.chiller, self.timer = "starting", p["start_delay_s"]
        elif self.chiller == "starting":
            if not self.pump_on or q < p["trip_gpm"]:
                self.chiller = "off"
            else:
                self.timer -= h
                if self.timer <= 0:
                    self.chiller, self.low_for = "running", 0.0
                    self.log("chiller started")
        elif self.chiller == "running":
            if not self.pump_on:
                self.chiller = "off"
                self.log("chiller stopped (plant disabled)")
            elif q < p["trip_gpm"]:
                self.low_for += h
                if self.low_for >= p["trip_delay_s"]:
                    self.chiller, self.timer = "tripped", p["anti_recycle_s"]
                    self.trips += 1
                    self.log(f"CHILLER TRIPPED ON LOW FLOW: {q:.0f} gpm for {p['trip_delay_s']:.0f} s "
                             f"(trip {p['trip_gpm']:.0f} gpm); restart in {p['anti_recycle_s']:.0f} s")
            else:
                self.low_for = 0.0
        elif self.chiller == "tripped":
            self.timer = max(0.0, self.timer - h)
            if self.timer <= 0 and self.pump_on and q >= p["trip_gpm"]:
                self.chiller, self.low_for = "running", 0.0
                self.log("chiller restarted after the low flow trip")
        self._gain_timer -= h
        if self._gain_timer <= 0.0:
            self._gain_timer = 2.0
            self._gains()

    def _publish(self) -> None:
        s, hy, p = self.signals, self.h, self.p
        s["chw_flow"] = round(max(0.0, self.flow_meter.reading), 1)
        s["chw_flow_actual"] = round(hy["qe"], 1)
        s["chw_dp"] = round(max(0.0, self.dp_xmtr.reading), 2)
        s["dp_sp"] = p["dp_sp_psi"]
        s["chwp_spd"] = round(self.speed * 100.0, 1)
        s["chwp_status"] = bool(self.pump_on and self.speed > 0.05)
        s["chlr_status"] = self.chiller == "running"
        s["chlr_lowflow"] = self.chiller != "tripped"
        s["byp_pos"] = round(self.act.stem, 2)
        s["byp_gpm"] = round(hy["qb"], 1)
        s["bldg_gpm"] = round(hy["qbl"], 1)
        s["coil_demand_gpm"] = round(p["load_pct"] / 100.0 * p["design_gpm"], 0)
        s["header_dp"] = round(hy["P"], 2)
        s["pump_cmd"] = round(getattr(self, "pump_cmd", 0.0), 1)
        s["trip_gpm"] = p["trip_gpm"]
        s["recycle_left"] = round(self.timer, 0) if self.chiller == "tripped" else 0.0
        s["trips"] = self.trips
        s["process_gain"] = round(self.gain, 2)
        s["steady_gain"] = round(self.sgain, 2)

    def loop(self) -> Dict[str, Any]:
        out = super().loop()
        if out["setpoint"] is None:
            out["setpoint"] = self.p["min_flow_sp"]          # the reference until the controller writes LOOP_SP
        return out

    # ----- page ---------------------------------------------------------------------

    def page_spec(self) -> Dict[str, Any]:
        return {
            "pv": {"label": "Chiller flow", "units": "gpm", "digits": 0},
            "true_label": "True flow",
            "trip_text": "CHILLER TRIPPED ON LOW FLOW",
            "panels": [
                {"id": "cFlowE", "title": "Chiller flow", "units": "gpm", "height": 220, "fixedMin": 0, "minSpan": 400,
                 "digits": 0, "overlay": "pv", "trip": True, "series": [
                     {"key": "pv", "label": "Flow meter", "color": "--series-1", "width": 2},
                     {"key": "sp", "label": "Setpoint", "color": "--text-secondary", "width": 1.5, "dash": [6, 4]},
                     {"key": "trip", "label": "Chiller trip", "color": "--critical", "width": 1.5, "dash": [2, 3]},
                     {"key": "true", "label": "True flow", "color": "--series-7", "width": 1, "optional": True}]},
                {"id": "cByp", "title": "Bypass valve and pump", "units": "%", "height": 160, "fixedMin": 0,
                 "fixedMax": 100, "digits": 1, "ticks": True, "overlay": "out", "series": [
                     {"key": "out", "label": "Bypass command (PID output)", "color": "--series-2", "width": 2, "step": True},
                     {"key": "byp", "label": "Bypass position", "color": "--series-3", "width": 2},
                     {"key": "speed", "label": "Pump speed", "color": "--series-1", "width": 1.5}]},
                {"id": "cDp", "title": "Remote DP", "units": "psi", "height": 130, "fixedMin": 0, "minSpan": 16,
                 "digits": 1, "series": [
                     {"key": "dp", "label": "DP (pump loop's PV)", "color": "--series-1", "width": 2},
                     {"key": "dpsp", "label": "Pump DP setpoint", "color": "--text-secondary", "width": 1.5, "dash": [6, 4]}]},
            ],
            "tip": [["--series-1", "Flow", "pv", 0, " gpm"], ["--text-secondary", "Setpoint", "sp", 0, " gpm"],
                    ["", "True flow", "true", 0, " gpm"], ["--series-2", "Command", "out", 1, " %"],
                    ["--series-3", "Bypass", "byp", 1, " %"], ["--series-1", "Pump speed", "speed", 1, " %"],
                    ["", "Remote DP", "dp", 2, " psi"], ["", "Header DP", "header", 2, " psi"],
                    ["", "Bypass flow", "bypq", 0, " gpm"], ["", "Building flow", "bldg", 0, " gpm"],
                    ["", "Gain", "gain", 1, " gpm/%"]],
            "scores": {"digits": 0, "iae_units": "gpm·s", "peaks": [["Highest flow", "peak_pv", 0, " gpm"],
                                                                   ["Lowest true flow", "low_flow", 0, " gpm"]]},
            "controls": "min_flow_bypass",
        }

    def tiles(self) -> List[Dict[str, Any]]:
        s, sp = self.signals, self.loop()["setpoint"]
        state = {"off": "Off", "starting": "Starting", "running": "Running", "tripped": "Tripped"}[self.chiller]
        return [
            {"label": "Chiller flow", "text": f"{s['chw_flow']:.0f} gpm"},
            {"label": "Setpoint / trip", "text": f"{sp:.0f} / {s['trip_gpm']:.0f} gpm"},
            {"label": "Bypass command", "text": f"{float(self.inputs['byp_cmd']):.1f} %"},
            {"label": "Pump speed", "text": f"{s['chwp_spd']:.0f} %"},
            {"label": "Remote DP", "text": f"{s['chw_dp']:.1f} psi"},
            {"label": "Low flow trips", "text": f"{s['trips']:.0f}"},
            {"label": "Pump", "status": {"ok": bool(s["chwp_status"]), "good": "Running",
                                         "bad": "Not proven" if self.inputs["plant_en"] else "Off",
                                         "warn": not self.inputs["plant_en"]}},
            {"label": "Chiller", "status": {"ok": self.chiller == "running", "good": state,
                                            "bad": state + (f" ({s['recycle_left']:.0f} s)" if self.chiller == "tripped" else ""),
                                            "warn": self.chiller in ("off", "starting")}},
        ]

    def side_table(self) -> Dict[str, Any]:
        s, p = self.signals, self.p
        return {"title": "Plant", "subtitle": "flows, pressures and the pump loop", "rows": [
            ["Chiller (evaporator)", f"{s['chw_flow_actual']:.0f} gpm (design {p['design_gpm']:.0f})"],
            ["Bypass", f"{s['byp_gpm']:.0f} gpm at {s['byp_pos']:.0f} % open"],
            ["Building", f"{s['bldg_gpm']:.0f} gpm (coil valves after {s['coil_demand_gpm']:.0f} gpm, load {p['load_pct']:.0f} %)"],
            ["Header DP (across the bypass)", f"{s['header_dp']:.1f} psi"],
            ["Remote DP", f"{s['chw_dp']:.1f} psi (setpoint {p['dp_sp_psi']:.1f})"],
            ["Pump loop", f"{p['pump_loop']}: Kp {self.pid.kp:g} %/psi, Ti {self.pid.ti_s:g} s; output {s['pump_cmd']:.0f} %"],
            ["Gain now / with the pump", f"{s['process_gain']:.1f} / {s['steady_gain']:.1f} gpm per 1 % of bypass"],
            ["Chiller trip", f"below {p['trip_gpm']:.0f} gpm for {p['trip_delay_s']:.0f} s; restart after {p['anti_recycle_s']:.0f} s"],
        ]}
