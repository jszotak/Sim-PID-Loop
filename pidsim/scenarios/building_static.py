"""
Scenario 5: building static pressure on the relief fan (docs/BUILDING_STATIC_DESIGN.md).

The trainee's controller runs the relief loop, DIRECT acting (building above
setpoint needs more relief):
  PV      bldg_static    building static, in. w.c. (indoor - outdoor reference on the roof)
  output  rlf_spd_cmd    relief fan speed command, 0-100 %
  start   rlf_ss         relief fan start/stop (backdraft damper shuts the path when it's off)

The AHU (supply airflow, economizer) runs inside the simulator on the
instructor's settings and the timeline; its economizer position and supply
airflow go to the controller so the trainee can enable the relief fan on them.

The building is one air volume. Each 50 ms step solves (implicitly, it is a
fast node):
    cap * dP/dt = OA in - exhaust - relief(P, speed) - leakage(P - wind at the envelope)
    leakage = C * sign * |dP|^0.65,   cap = volume / (1.4 * 407 in.)
The relief fan lifts air from the return plenum (building - 0.1 in.) to
outdoors through its louver; below the speed where it can make that pressure,
its backdraft damper stays shut and it moves nothing.

The transmitter reads building minus the roof reference port. Wind moves the
reference port (most of the noise the trainee sees) and, a third as much, the
real pressure at the envelope.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional

from ..models.base import FaultDef, ParamInfo, SignalDef
from .base import Scenario

P_ATM_IN = 407.0
GAMMA = 1.4


def _solve(f, lo: float, hi: float, iters: int = 40) -> float:
    """Root of a decreasing f on [lo, hi]."""
    for _ in range(iters):
        m = 0.5 * (lo + hi)
        if f(m) > 0:
            lo = m
        else:
            hi = m
    return 0.5 * (lo + hi)


class BuildingStatic(Scenario):
    TYPE = "building_static"
    DESCRIPTION = "Building static pressure on the relief fan VFD"
    PV = "bldg_static"
    OUTPUT = "rlf_spd_cmd"
    SETPOINT_INPUT = "loop_sp"
    DIRECT_ACTING = True
    PV_UNITS = "in."
    SCORE_BAND_MIN = 0.01
    TRUE_SIGNAL = "bldg_static_actual"
    TREND_FIELDS = [("speed", "rlf_speed"), ("econ", "econ_pos"), ("oa", "oa_cfm"), ("relief", "relief_cfm"),
                    ("exh", "exhaust_cfm"), ("leak", "leak_cfm"), ("wind", "wind"), ("gain", "process_gain"),
                    ("running", "rlf_status")]
    PEAKS = [("true", "peak_true"), ("true", "low_true", "min")]

    DEFAULTS: Dict[str, Any] = {
        # AHU (run by the simulator)
        "sa_cfm": 10000.0,
        "econ_pct": 20.0,
        "min_oa_pct": 20.0,
        "econ_stroke_s": 90.0,
        "exhaust_cfm": 1000.0,
        "exhaust_on": True,
        # building
        "volume_ft3": 300000.0,
        "leak_c": 21850.0,           # cfm at 1 in.: leaky, about 3,100 cfm at 0.05 in.
        "leak_n": 0.65,
        "door_extra": 2.0,           # lobby doors open: leakage x (1 + door_extra)
        "door_s": 15.0,
        # relief fan
        "rlf_design_cfm": 8000.0,
        "rlf_shutoff_in": 0.8,
        "rlf_design_in": 0.5,        # fan static at design flow, full speed
        "louver_in": 0.4,            # relief louver and damper at design flow
        "ret_plenum_in": 0.1,        # return plenum below the building
        "ramp_s": 30.0,              # 0-100 %
        "min_speed_pct": 20.0,
        # transmitter and wind
        "bldg_sp": 0.05,             # the reference setpoint (LOOP_SP overrides)
        "range_in": 0.25,            # +/- range
        "damping_s": 1.0,
        "wind_in": 0.02,             # 1 sigma at the roof reference port
        "wind_corr_s": 3.0,
        "wind_real": 0.33,           # share of it that is real pressure at the envelope
        "burst_s": 120.0,
    }
    PARAM_INFO = {
        "econ_pct": ParamInfo("", "Economizer position", "AHU", "%", minimum=0, maximum=100),
        "sa_cfm": ParamInfo("", "Supply airflow", "AHU", "cfm", minimum=0, maximum=15000),
        "exhaust_cfm": ParamInfo("", "Exhaust fans", "AHU", "cfm", minimum=0, maximum=5000),
        "leak_c": ParamInfo("", "Envelope leakage (cfm at 1 in.; 21850 leaky, 7300 tight)", "Building", "",
                            minimum=1000, maximum=100000),
        "wind_in": ParamInfo("", "Wind at the reference port (1 sigma)", "Wind", "in.", minimum=0, maximum=0.1),
        "damping_s": ParamInfo("", "Transmitter damping", "Transmitter", "s", minimum=0, maximum=30),
        "ramp_s": ParamInfo("", "Relief fan VFD ramp, 0-100 %", "Relief fan", "s", minimum=1, maximum=300),
        "min_speed_pct": ParamInfo("", "Relief fan minimum speed", "Relief fan", "%", minimum=0, maximum=60),
        "bldg_sp": ParamInfo("", "Setpoint (reference; LOOP_SP overrides)", "Transmitter", "in.",
                             minimum=-0.2, maximum=0.2),
    }
    CONDITIONS = ["econ_pct", "sa_cfm"]

    INPUTS = [
        SignalDef("rlf_spd_cmd", "analog", "percent", "Relief fan speed command (loop output)", 0.0),
        SignalDef("rlf_ss", "binary", "", "Relief fan start/stop", False),
        SignalDef("loop_sp", "analog", "inchesOfWater", "Loop setpoint written by the controller (-1 = none)", -1.0),
    ]
    SIGNALS = [
        SignalDef("bldg_static", "analog", "inchesOfWater", "Building static (transmitter)", 0.0),
        SignalDef("bldg_static_actual", "analog", "inchesOfWater", "True building static (no wind at the reference)", 0.0),
        SignalDef("econ_pos", "analog", "percent", "Economizer position (OA open %)", 0.0),
        SignalDef("sa_cfm", "analog", "cubicFeetPerMinute", "Supply airflow", 0.0),
        SignalDef("rlf_status", "binary", "", "Relief fan status", False),
        SignalDef("rlf_speed", "analog", "percent", "Relief fan speed", 0.0),
        SignalDef("oa_cfm", "analog", "cubicFeetPerMinute", "Outside air into the building", 0.0),
        SignalDef("relief_cfm", "analog", "cubicFeetPerMinute", "Relief airflow", 0.0),
        SignalDef("exhaust_cfm", "analog", "cubicFeetPerMinute", "Exhaust fans", 0.0),
        SignalDef("leak_cfm", "analog", "cubicFeetPerMinute", "Envelope leakage (+ out, - in)", 0.0),
        SignalDef("wind", "analog", "inchesOfWater", "Wind at the roof reference port", 0.0),
        SignalDef("process_gain", "analog", "noUnits", "Building static per 1 % of relief speed right now (in./%)", 0.0),
    ]
    FAULTS = [
        FaultDef("ref_tube_off", "Outdoor reference tube off (reads near 0)", "Transmitter"),
        FaultDef("xmtr_failed", "Transmitter failed (value = reading, in.)", "Transmitter", kind="number", default=0.25),
        FaultDef("damper_stuck", "Relief backdraft damper stuck shut", "Relief fan"),
        FaultDef("vfd_fault", "Relief fan VFD faulted (stops)", "Relief fan"),
        FaultDef("exhaust_failed", "Exhaust fans failed off", "AHU"),
    ]
    ACTIONS = ["econ_to", "set_sa", "exhaust", "doors", "gust_burst"]

    # ----- build / reset ------------------------------------------------------

    def reset(self) -> None:
        p = self.p
        self._carry = 0.0
        self.econ = max(p["econ_pct"], p["min_oa_pct"])
        self.econ_target = self.econ
        self.speed = 0.0
        self.running = False
        self.P = 0.0
        self.w = 0.0                # wind OU state (unit)
        self.burst_left = 0.0
        self.door_left = 0.0
        self.xmtr = 0.0
        self.q: Dict[str, float] = {"oa": 0.0, "relief": 0.0, "exh": 0.0, "leak": 0.0}
        self.gain = 0.0
        self._gain_timer = 0.0
        self.P = self.steady_p(0.0, running=False)
        self.xmtr = self.P

    def set_param(self, name: str, value: Any) -> None:
        super().set_param(name, value)
        if name == "econ_pct":
            self.econ_target = max(self.p["econ_pct"], self.p["min_oa_pct"])

    # ----- air balance --------------------------------------------------------------

    def _cap(self) -> float:
        """ft3 per in. of pressure."""
        return self.p["volume_ft3"] / (GAMMA * P_ATM_IN)

    def oa_cfm(self) -> float:
        return self.p["sa_cfm"] * max(self.econ, self.p["min_oa_pct"]) / 100.0

    def exhaust(self) -> float:
        p = self.p
        return p["exhaust_cfm"] if p["exhaust_on"] and not self.fault("exhaust_failed") else 0.0

    def relief(self, P: float, speed: float, running: bool = True) -> float:
        p = self.p
        if not running or speed <= 0.0 or self.fault("damper_stuck"):
            return 0.0
        q = p["rlf_design_cfm"]
        a = (p["rlf_shutoff_in"] - p["rlf_design_in"]) / q ** 2
        k = p["louver_in"] / q ** 2
        lift = p["rlf_shutoff_in"] * speed * speed - p["ret_plenum_in"] + P    # what it has after the plenum
        return math.sqrt(lift / (a + k)) if lift > 0 else 0.0

    def leak(self, P: float, env: float = 0.0) -> float:
        p = self.p
        d = P - env
        c = p["leak_c"] * (1.0 + (p["door_extra"] if self.door_left > 0 else 0.0))
        return math.copysign(c * abs(d) ** p["leak_n"], d)

    def steady_p(self, speed: float, running: bool = True) -> float:
        """Building static where the air balances, no wind."""
        qin = self.oa_cfm() - self.exhaust()
        return _solve(lambda P: qin - self.relief(P, speed, running) - self.leak(P), -2.0, 3.0, 50)

    # ----- actions ---------------------------------------------------------------

    def action(self, name: str, value: Any = None) -> None:
        if name == "econ_to":
            self.p["econ_pct"] = max(0.0, min(100.0, float(value)))
            self.econ_target = max(self.p["econ_pct"], self.p["min_oa_pct"])
            self.log(f"economizer to {self.econ_target:.0f} % (90 s stroke)")
        elif name == "set_sa":
            self.set_param("sa_cfm", float(value))
            self.log(f"supply airflow {float(value):.0f} cfm")
        elif name == "exhaust":
            on = value if isinstance(value, bool) else str(value).lower() in ("1", "true", "on")
            self.p["exhaust_on"] = on
            self.log("exhaust fans on" if on else "exhaust fans off")
        elif name == "doors":
            self.door_left = self.p["door_s"]
            self.log(f"lobby doors open for {self.p['door_s']:.0f} s")
        elif name == "gust_burst":
            self.burst_left = self.p["burst_s"]
            self.log(f"gusty: wind 3x for {self.p['burst_s']:.0f} s")
        else:
            raise KeyError(f"{self.TYPE}: no action named {name!r}")

    # ----- physics ----------------------------------------------------------------

    def _step(self, h: float) -> None:
        p = self.p
        # economizer actuator
        rate = 100.0 * h / p["econ_stroke_s"]
        self.econ += max(-rate, min(rate, self.econ_target - self.econ))
        # relief fan drive
        self.running = bool(self.inputs["rlf_ss"]) and not self.fault("vfd_fault")
        cmd = float(self.inputs["rlf_spd_cmd"])
        goal = max(p["min_speed_pct"], min(100.0, cmd)) / 100.0 if self.running else 0.0
        r = h / p["ramp_s"]
        self.speed += max(-r, min(r, goal - self.speed))
        # wind
        a = math.exp(-h / max(p["wind_corr_s"], 0.1))
        self.w = a * self.w + math.sqrt(1 - a * a) * self.rng.gauss(0.0, 1.0)
        self.burst_left = max(0.0, self.burst_left - h)
        wind = p["wind_in"] * (3.0 if self.burst_left > 0 else 1.0) * self.w
        self.wind = wind
        env = p["wind_real"] * wind
        self.door_left = max(0.0, self.door_left - h)
        # building: implicit step  cap*(P - P0)/h = in - out(P)
        qin = self.oa_cfm()
        exh = self.exhaust()
        cap = self._cap() * 60.0 / h      # cfm per in. over this step
        P0 = self.P

        def f(P):
            return qin - exh - self.relief(P, self.speed, self.running) - self.leak(P, env) - cap * (P - P0)

        self.P = _solve(f, -3.0, 3.0, 40)
        self.q = {"oa": qin, "relief": self.relief(self.P, self.speed, self.running), "exh": exh,
                  "leak": self.leak(self.P, env)}
        # transmitter: building minus the roof reference (wind); tube off reads ~0
        if self.fault("ref_tube_off"):
            raw = 0.1 * wind
        else:
            raw = self.P - wind
        self.xmtr += (raw - self.xmtr) * min(1.0, h / max(p["damping_s"], h))
        self._gain_timer -= h
        if self._gain_timer <= 0.0:
            self._gain_timer = 1.0
            self.gain = self._process_gain()

    def _process_gain(self) -> float:
        if not self.running or self.speed <= 0.0:
            return 0.0
        s = self.speed
        return (self.steady_p(min(1.0, s + 0.005)) - self.steady_p(max(0.0, s - 0.005))) / 1.0

    def _publish(self) -> None:
        s, p, q = self.signals, self.p, self.q
        rng = p["range_in"]
        reading = self.fault_value("xmtr_failed") if self.fault("xmtr_failed") else self.xmtr
        s["bldg_static"] = round(max(-rng, min(rng, reading)), 4)
        s["bldg_static_actual"] = round(self.P, 4)
        s["econ_pos"] = round(self.econ, 1)
        s["sa_cfm"] = round(p["sa_cfm"], 0)
        s["rlf_status"] = bool(self.running and self.speed > 0.05)
        s["rlf_speed"] = round(self.speed * 100.0, 1)
        s["oa_cfm"] = round(q["oa"], 0)
        s["relief_cfm"] = round(q["relief"], 0)
        s["exhaust_cfm"] = round(q["exh"], 0)
        s["leak_cfm"] = round(q["leak"], 0)
        s["wind"] = round(getattr(self, "wind", 0.0), 4)
        s["process_gain"] = round(self.gain, 5)

    def loop(self) -> Dict[str, Any]:
        out = super().loop()
        if self.inputs.get("loop_sp", -1.0) == -1.0:
            out["setpoint"] = self.p["bldg_sp"]          # the reference until the controller writes LOOP_SP
        return out

    # ----- page ---------------------------------------------------------------------

    def page_spec(self) -> Dict[str, Any]:
        return {
            "pv": {"label": "Building static", "units": "in.", "digits": 3},
            "true_label": "True static (no wind at the reference)",
            "trip_text": "",
            "panels": [
                {"id": "cBldg", "title": "Building static", "units": "in. w.c.", "height": 220, "minSpan": 0.1,
                 "digits": 3, "overlay": "pv", "series": [
                     {"key": "pv", "label": "Transmitter", "color": "--series-1", "width": 2},
                     {"key": "sp", "label": "Setpoint", "color": "--text-secondary", "width": 1.5, "dash": [6, 4]},
                     {"key": "true", "label": "True static", "color": "--series-7", "width": 1.5, "optional": True}]},
                {"id": "cRlf", "title": "Relief fan and economizer", "units": "%", "height": 150, "fixedMin": 0,
                 "fixedMax": 100, "digits": 1, "ticks": True, "overlay": "out", "series": [
                     {"key": "out", "label": "Relief command (PID output)", "color": "--series-2", "width": 2, "step": True},
                     {"key": "speed", "label": "Relief fan speed", "color": "--series-3", "width": 2},
                     {"key": "econ", "label": "Economizer", "color": "--text-secondary", "width": 1.5, "dash": [6, 4]}]},
                {"id": "cAir", "title": "Air in and out", "units": "cfm", "height": 130, "minSpan": 2000, "digits": 0,
                 "series": [
                     {"key": "oa", "label": "Outside air in", "color": "--series-1", "width": 2},
                     {"key": "relief", "label": "Relief out", "color": "--series-3", "width": 2},
                     {"key": "leak", "label": "Leakage out", "color": "--text-secondary", "width": 1.5, "dash": [6, 4]}]},
            ],
            "tip": [["--series-1", "Static", "pv", 3, " in."], ["--text-secondary", "Setpoint", "sp", 3, " in."],
                    ["", "True static", "true", 3, " in."], ["", "Wind at the roof port", "wind", 3, " in."],
                    ["--series-2", "Command", "out", 1, " %"], ["--series-3", "Relief speed", "speed", 1, " %"],
                    ["", "Economizer", "econ", 0, " %"], ["--series-1", "OA in", "oa", 0, " cfm"],
                    ["--series-3", "Relief", "relief", 0, " cfm"], ["", "Leakage", "leak", 0, " cfm"],
                    ["", "Gain", "gain", 4, " in./%"]],
            "scores": {"digits": 3, "iae_units": "in.·s", "peaks": [["Highest true static", "peak_true", 3, " in."],
                                                                   ["Lowest true static", "low_true", 3, " in."]]},
            "controls": "building_static",
        }

    def tiles(self) -> List[Dict[str, Any]]:
        s, sp = self.signals, self.loop()["setpoint"]
        return [
            {"label": "Building static", "text": f"{s['bldg_static']:+.3f} in."},
            {"label": "Setpoint", "text": f"{sp:+.3f} in."},
            {"label": "Relief command", "text": f"{float(self.inputs['rlf_spd_cmd']):.1f} %"},
            {"label": "Relief speed", "text": f"{s['rlf_speed']:.0f} %"},
            {"label": "Economizer", "text": f"{s['econ_pos']:.0f} %"},
            {"label": "Process gain now", "text": f"{s['process_gain']:.4f} in./%"},
            {"label": "Relief fan", "status": {"ok": bool(s["rlf_status"]), "good": "Running",
                                               "bad": "Not proven" if self.inputs["rlf_ss"] else "Off",
                                               "warn": not self.inputs["rlf_ss"]}},
            {"label": "True static", "text": f"{s['bldg_static_actual']:+.3f} in."},
        ]

    def side_table(self) -> Dict[str, Any]:
        s, p = self.signals, self.p
        return {"title": "Building", "subtitle": "air balance", "rows": [
            ["Outside air in", f"{s['oa_cfm']:.0f} cfm (economizer {s['econ_pos']:.0f} % of {s['sa_cfm']:.0f} cfm)"],
            ["Relief out", f"{s['relief_cfm']:.0f} cfm at {s['rlf_speed']:.0f} % speed"],
            ["Exhaust fans", f"{s['exhaust_cfm']:.0f} cfm"],
            ["Envelope leakage", f"{s['leak_cfm']:+.0f} cfm (+ out)" + ("; lobby doors open" if self.door_left > 0 else "")],
            ["True static", f"{s['bldg_static_actual']:+.3f} in."],
            ["Wind at the roof port", f"{s['wind']:+.3f} in. now; {p['wind_in']:.3f} in. 1 sigma"
                                      + (" (gusty)" if self.burst_left > 0 else "")],
            ["Envelope", f"{'tight' if p['leak_c'] < 12000 else 'leaky'}: {p['leak_c'] * 0.05 ** p['leak_n']:.0f} cfm at 0.05 in."],
            ["Transmitter", f"±{p['range_in']:g} in., damping {p['damping_s']:g} s"],
        ]}
