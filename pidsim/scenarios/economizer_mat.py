"""
Scenario 3: mixed air temperature on the economizer dampers (docs/ECONOMIZER_MAT_DESIGN.md).

The trainee's controller runs the MAT loop, DIRECT acting (MAT above setpoint
needs more outside air):
  PV      mat          mixed air temperature, F (averaging element)
  output  econ_cmd     economizer damper command, 0-100 % = OA (and EA) open, RA closed
  start   sf_ss        supply fan start/stop; the damper actuator is powered with the fan

Air side (all pressures in. w.c., outdoors = 0, the space = 0):
  space -> return duct -> RETURN FAN -> return plenum (Pr) -> EA damper (opposed) -> EA louver -> out
                                                          -> RA damper (parallel) -> mixing plenum (Pm)
  out (+ wind gust) -> OA louver -> OA damper (opposed) -> mixing plenum (Pm) -> SUPPLY FAN -> supply duct
Each step solves Pm and Pr so that the flows balance at both plenums. Every
path is (K_fixed + K_damper / f(pos)^2) * Q^2, so the dampers' installed
characteristics and authority come from the resistances, not from a table.

Mixing: MAT = (Q_oa*OAT + Q_ra*RAT) / (Q_oa + Q_ra). Cold air doesn't mix
completely: across the coil face the spread is about k*x(1-x)*(RAT-OAT); the
coldest point (what the freezestat feels) is half of that below the average,
and the averaging element's reading wanders with it.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Tuple

from ..models.base import FaultDef, ParamInfo, SignalDef
from ..physics.actuator import ElectricActuator
from ..physics.temperature import TempSensor
from .base import Scenario

BLADES = {"opposed": 2.0, "parallel": 1.0}     # inherent conductance exponent *(A)*


def damper_fraction(pos_pct: float, blades: str, leak: float = 0.02) -> float:
    """Damper conductance as a fraction of wide open (2 % leakage when closed)."""
    x = max(0.0, min(1.0, pos_pct / 100.0))
    return leak + (1.0 - leak) * x ** BLADES[blades]


def sflow(dp: float, k: float) -> float:
    """Signed flow through resistance k (in. per cfm^2)."""
    if math.isinf(k):
        return 0.0
    return math.copysign(math.sqrt(abs(dp) / k), dp)


def _solve(f, guess: float, lo: float, hi: float, tol: float = 2e-5) -> float:
    """Root of a decreasing f, bracketed near the guess first (it moves little in 50 ms)."""
    w = 0.02
    a, b = max(lo, guess - w), min(hi, guess + w)
    while (f(a) < 0 or f(b) > 0) and (a > lo or b < hi):
        w *= 4.0
        a, b = max(lo, guess - w), min(hi, guess + w)
    for _ in range(60):
        if b - a < tol:
            break
        m = 0.5 * (a + b)
        if f(m) > 0:
            a = m
        else:
            b = m
    return 0.5 * (a + b)


class EconomizerMat(Scenario):
    TYPE = "economizer_mat"
    DESCRIPTION = "AHU mixing box, mixed air temperature on the economizer dampers"
    PV = "mat"
    OUTPUT = "econ_cmd"
    SETPOINT_INPUT = "loop_sp"
    DIRECT_ACTING = True
    PV_UNITS = "F"
    SCORE_BAND_MIN = 0.5
    TRUE_SIGNAL = "mat_actual"
    TREND_FIELDS = [("dmpr", "dmpr_pos"), ("oat", "oat"), ("rat", "rat"), ("coldest", "coil_coldest"),
                    ("oafrac", "oa_frac"), ("sa", "sa_cfm"), ("gain", "process_gain"), ("frz_ok", "frz_stat"),
                    ("running", "sf_status")]
    TRIP_FIELD = "frz_ok"
    PEAKS = [("coldest", "low_coldest", "min")]

    DEFAULTS: Dict[str, Any] = {
        # conditions
        "oat_f": 10.0,
        "rat_f": 72.0,
        "oat_ramp_f_h": 0.0,          # F per hour (instructor ramp; 0 = steady)
        # fans and ducts (constant speed)
        "sf_design_cfm": 10000.0,
        "sf_shutoff_in": 4.0,
        "sf_design_tsp": 3.0,          # at design flow
        "mix_design_in": -0.30,        # mixing plenum static at design (sets the supply system)
        "rf_design_cfm": 9000.0,
        "rf_shutoff_in": 1.5,
        "rf_design_tsp": 1.0,
        "ret_design_in": 0.10,         # return plenum static at design (sets the return duct)
        "fan_ramp_s": 10.0,
        # dampers and louvers (loss at the path's design flow, wide open)
        "oa_louver_in": 0.15,
        "oa_damper_in": 0.10,
        "ra_damper_in": 0.30,       # smaller RA damper: it carries the balancing drop
        "ea_louver_in": 0.08,
        "ea_damper_in": 0.05,
        "oa_blades": "opposed",
        "ra_blades": "parallel",
        "ea_blades": "opposed",
        "stroke_s": 90.0,
        "spring_s": 20.0,
        # mixing, sensor, wind
        "strat_k": 1.0,
        "mix_noise": 0.05,             # mixing fluctuation at the element: sd = mix_noise * x(1-x) * |RAT-OAT|
        "mix_corr_s": 8.0,             # how long a warm or cold eddy lasts
        "sensor_lag_s": 25.0,
        "gust_in": 0.008,              # 1-sigma wind pressure at the OA louver
        "gust_corr_s": 4.0,
        "gust_burst_s": 120.0,
        # safeties
        "frz_setpoint_f": 38.0,
        "coil_lag_s": 10.0,            # coil face / freezestat capillary with air moving
        "coil_still_s": 180.0,         # ... and with the fan off (it stays cold for a while)
    }
    PARAM_INFO = {
        "oat_f": ParamInfo("", "Outside air temperature", "Conditions", "F", minimum=-30, maximum=110),
        "rat_f": ParamInfo("", "Return air temperature", "Conditions", "F", minimum=50, maximum=90),
        "oat_ramp_f_h": ParamInfo("", "OAT ramp (0 = steady)", "Conditions", "F/h", minimum=-60, maximum=60),
        "gust_in": ParamInfo("", "Wind gusts at the OA louver (1 sigma)", "Outside", "in.", minimum=0, maximum=0.2),
        "strat_k": ParamInfo("", "Stratification factor", "Mixing", "", minimum=0, maximum=1.5),
        "mix_noise": ParamInfo("", "Mixing noise factor", "Mixing", "", minimum=0, maximum=0.3),
        "sensor_lag_s": ParamInfo("", "MAT sensor lag", "Sensor", "s", minimum=1, maximum=120),
        "stroke_s": ParamInfo("", "Damper actuator stroke time", "Dampers", "s", minimum=10, maximum=300),
        "frz_setpoint_f": ParamInfo("", "Freezestat", "Safeties", "F", minimum=30, maximum=45),
    }
    CONDITIONS = ["oat_f", "rat_f"]

    INPUTS = [
        SignalDef("econ_cmd", "analog", "percent", "Economizer damper command (loop output, 0-100 % OA)", 0.0),
        SignalDef("sf_ss", "binary", "", "Supply fan start/stop", False),
        SignalDef("loop_sp", "analog", "degreesFahrenheit", "Loop setpoint written by the controller (-1 = none)", -1.0),
    ]
    SIGNALS = [
        SignalDef("mat", "analog", "degreesFahrenheit", "Mixed air temperature (averaging element)", 0.0),
        SignalDef("mat_actual", "analog", "degreesFahrenheit", "True average mixed air temperature", 0.0),
        SignalDef("oat", "analog", "degreesFahrenheit", "Outside air temperature", 0.0),
        SignalDef("rat", "analog", "degreesFahrenheit", "Return air temperature", 0.0),
        SignalDef("sf_status", "binary", "", "Supply fan status (current switch)", False),
        SignalDef("frz_stat", "binary", "", "Freezestat (closed = normal)", True),
        SignalDef("dmpr_pos", "analog", "percent", "Damper position (OA open %)", 0.0),
        SignalDef("oa_frac", "analog", "percent", "Outside air fraction of the supply airflow", 0.0),
        SignalDef("oa_cfm", "analog", "cubicFeetPerMinute", "Outside airflow", 0.0),
        SignalDef("ra_cfm", "analog", "cubicFeetPerMinute", "Return airflow through the RA damper", 0.0),
        SignalDef("ea_cfm", "analog", "cubicFeetPerMinute", "Exhaust airflow", 0.0),
        SignalDef("sa_cfm", "analog", "cubicFeetPerMinute", "Supply airflow", 0.0),
        SignalDef("mix_static", "analog", "inchesOfWater", "Mixing plenum static", 0.0),
        SignalDef("ret_static", "analog", "inchesOfWater", "Return plenum static", 0.0),
        SignalDef("coil_coldest", "analog", "degreesFahrenheit", "Coldest point on the coil face (freezestat)", 0.0),
        SignalDef("process_gain", "analog", "noUnits", "MAT change per 1 % of damper right now (F/%)", 0.0),
    ]
    FAULTS = [
        FaultDef("linkage_slipped", "Damper linkage slipped (dampers stay where they are)", "Dampers"),
        FaultDef("actuator_failed", "Damper actuator failed (spring-closes)", "Dampers"),
        FaultDef("ra_stuck_open", "RA damper stuck open", "Dampers"),
        FaultDef("element_loose", "Averaging element pulled loose (reads near the OA side)", "Sensor"),
        FaultDef("oat_failed", "OAT sensor failed (value = reading, F)", "Sensor", kind="number", default=-40.0),
        FaultDef("frz_failed", "Freezestat failed (never trips)", "Safeties"),
    ]
    ACTIONS = ["frz_reset", "set_oat", "set_rat", "oat_ramp", "gust_burst"]

    # ----- build / reset ------------------------------------------------------

    def reset(self) -> None:
        p = self.p
        for k in ("oa_blades", "ra_blades", "ea_blades"):
            if p[k] not in BLADES:
                raise ValueError(f"{k} must be one of {sorted(BLADES)}")
        self._carry = 0.0
        self._resistances()
        self.act = ElectricActuator(stroke_s=p["stroke_s"], spring_s=p["spring_s"])
        self.oat = p["oat_f"]
        self.rat = p["rat_f"]
        self.speed = 0.0                    # both fans, 0..1
        self.running = False
        self.frz_latched = False
        self.pm, self.pr = 0.0, 0.0
        self.q = {"oa": 0.0, "ra": 0.0, "ea": 0.0, "sa": 0.0, "rf": 0.0}
        self.gust = 0.0
        self.burst_left = 0.0
        self.box = self._box_target()       # mixing box air temperature with the fan off
        self.mat_true = self.box
        self.coldest = self.box
        self.dmpr = 0.0                     # damper position the air sees (linkage)
        self.gain = 0.0
        self._gain_timer = 0.0
        self.mat_sensor = TempSensor(p["sensor_lag_s"], 0.03, self.rng, self.box)
        self._mn = 0.0                      # mixing fluctuation (eddies), before the element's lag

    def _resistances(self) -> None:
        p = self.p
        q, qr = p["sf_design_cfm"], p["rf_design_cfm"]
        # supply fan: total pressure P0*s^2 - a*Q^2 ; downstream system K_sys*Q^2
        self.sf_a = (p["sf_shutoff_in"] - p["sf_design_tsp"]) / q ** 2
        self.k_sys = (p["sf_design_tsp"] + p["mix_design_in"]) / q ** 2
        # return fan: from the space through the return duct (K_rd) into the return plenum
        self.rf_a = (p["rf_shutoff_in"] - p["rf_design_tsp"]) / qr ** 2
        self.k_rd = (p["rf_design_tsp"] - p["ret_design_in"]) / qr ** 2
        self.k_oa_fixed = p["oa_louver_in"] / q ** 2
        self.k_oa_d = p["oa_damper_in"] / q ** 2
        self.k_ra_d = p["ra_damper_in"] / q ** 2
        self.k_ea_fixed = p["ea_louver_in"] / qr ** 2
        self.k_ea_d = p["ea_damper_in"] / qr ** 2

    def set_param(self, name: str, value: Any) -> None:
        super().set_param(name, value)
        p = self.p
        self.act.stroke_s = p["stroke_s"]
        self.mat_sensor.lag_s = p["sensor_lag_s"]
        if name == "oat_f":
            self.oat = p["oat_f"]
        elif name == "rat_f":
            self.rat = p["rat_f"]
        self._resistances()

    def _box_target(self) -> float:
        """Mixing box with the fan off and the OA damper shut: near RAT, pulled a little toward OAT."""
        return self.rat - 0.1 * (self.rat - self.oat)

    # ----- air side ---------------------------------------------------------------

    def flows(self, dmpr_pct: float, speed: float, gust: float = 0.0, ra_open: bool = False,
              guess: Optional[Tuple[float, float]] = None) -> Dict[str, float]:
        """Solve both plenums for this damper position and fan speed."""
        p = self.p
        if speed <= 1e-3:
            return {"oa": 0.0, "ra": 0.0, "ea": 0.0, "sa": 0.0, "rf": 0.0, "pm": 0.0, "pr": 0.0}
        f_oa = damper_fraction(dmpr_pct, p["oa_blades"])
        f_ea = damper_fraction(dmpr_pct, p["ea_blades"])
        f_ra = damper_fraction(100.0 if ra_open else 100.0 - dmpr_pct, p["ra_blades"])
        k_oa = self.k_oa_fixed + self.k_oa_d / f_oa ** 2
        k_ea = self.k_ea_fixed + self.k_ea_d / f_ea ** 2
        k_ra = self.k_ra_d / f_ra ** 2
        s2 = speed * speed
        p0s, p0r = p["sf_shutoff_in"] * s2, p["rf_shutoff_in"] * s2

        def q_sf(pm: float) -> float:            # fan lifts from pm to the supply system
            return math.sqrt(max(0.0, p0s + pm) / (self.sf_a + self.k_sys))

        def q_rf(pr: float) -> float:            # fan lifts from the space (0) to pr
            return math.sqrt(max(0.0, p0r - pr) / (self.rf_a + self.k_rd))

        def ret(pm: float) -> float:
            # return plenum: return fan in = RA out + EA out
            return _solve(lambda pr: q_rf(pr) - sflow(pr - pm, k_ra) - sflow(pr, k_ea),
                          self.pr if guess is None else guess[1], -p0s - 1.0, p0r)

        def mix(pm: float) -> float:
            pr = ret(pm)
            return sflow(gust - pm, k_oa) + sflow(pr - pm, k_ra) - q_sf(pm)

        # mix(pm) falls as pm rises (less pull through the dampers, more fan flow)
        pm = _solve(mix, self.pm if guess is None else guess[0], -p0s, p0r)
        pr = ret(pm)
        q_oa, q_ra, q_ea = sflow(gust - pm, k_oa), sflow(pr - pm, k_ra), sflow(pr, k_ea)
        return {"oa": q_oa, "ra": q_ra, "ea": q_ea, "sa": q_sf(pm), "rf": q_rf(pr), "pm": pm, "pr": pr}

    def mix_temp(self, fl: Dict[str, float]) -> Tuple[float, float]:
        """(average MAT, OA fraction) from the flows into the mixing plenum."""
        qo, qr = max(0.0, fl["oa"]), max(0.0, fl["ra"])
        tot = qo + qr
        if tot <= 1.0:
            return self.box, 0.0
        x = qo / tot
        return x * self.oat + (1.0 - x) * self.rat, x

    def steady_mat(self, dmpr_pct: float, oat: Optional[float] = None, rat: Optional[float] = None) -> float:
        """MAT with the fans at full speed, no gusts, for a damper position (tests, gain)."""
        fl = self.flows(dmpr_pct, 1.0, 0.0, guess=(self.p["mix_design_in"], self.p["ret_design_in"]))
        qo, qr = max(0.0, fl["oa"]), max(0.0, fl["ra"])
        x = qo / (qo + qr)
        o = self.oat if oat is None else oat
        r = self.rat if rat is None else rat
        return x * o + (1.0 - x) * r

    def oa_fraction(self, dmpr_pct: float) -> float:
        fl = self.flows(dmpr_pct, 1.0, 0.0, guess=(self.p["mix_design_in"], self.p["ret_design_in"]))
        return max(0.0, fl["oa"]) / (max(0.0, fl["oa"]) + max(0.0, fl["ra"]))

    # ----- actions ---------------------------------------------------------------

    def action(self, name: str, value: Any = None) -> None:
        if name == "frz_reset":
            if not self.fault("frz_failed") and self.coldest < self.p["frz_setpoint_f"] + 2.0:
                raise ValueError("the coil face is still within 2 F of the freezestat setting")
            self.frz_latched = False
            self.log("freezestat reset")
        elif name == "set_oat":
            self.set_param("oat_f", float(value))
            self.log(f"OAT {float(value):.1f} F")
        elif name == "set_rat":
            self.set_param("rat_f", float(value))
            self.log(f"RAT {float(value):.1f} F")
        elif name == "oat_ramp":
            self.set_param("oat_ramp_f_h", float(value or 0.0))
            self.log(f"OAT ramp {float(value or 0.0):g} F/h" if value else "OAT ramp stopped")
        elif name == "gust_burst":
            self.burst_left = self.p["gust_burst_s"]
            self.log(f"wind gusts 3x stronger for {self.p['gust_burst_s']:.0f} s")
        else:
            raise KeyError(f"{self.TYPE}: no action named {name!r}")

    # ----- physics ----------------------------------------------------------------

    def _step(self, h: float) -> None:
        p = self.p
        # weather
        if p["oat_ramp_f_h"]:
            self.oat += p["oat_ramp_f_h"] * h / 3600.0
            p["oat_f"] = round(self.oat, 3)
        a = math.exp(-h / max(p["gust_corr_s"], 0.1))
        self.burst_left = max(0.0, self.burst_left - h)
        sigma = p["gust_in"] * (3.0 if self.burst_left > 0 else 1.0)
        self._g = a * getattr(self, "_g", 0.0) + math.sqrt(1 - a * a) * self.rng.gauss(0.0, 1.0)
        self.gust = sigma * self._g
        # fans: run on the start command unless the freezestat has tripped
        self.running = bool(self.inputs["sf_ss"]) and not self.frz_latched
        goal = 1.0 if self.running else 0.0
        self.speed += max(-h / p["fan_ramp_s"], min(h / p["fan_ramp_s"], goal - self.speed))
        # actuator: powered with the fan; spring-closes the OA damper otherwise
        powered = self.running and not self.fault("actuator_failed")
        self.act.step(h, float(self.inputs["econ_cmd"]), powered=powered)
        if not self.fault("linkage_slipped"):
            self.dmpr = self.act.stem
        # air
        fl = self.flows(self.dmpr, self.speed, self.gust, ra_open=self.fault("ra_stuck_open"))
        self.pm, self.pr = fl["pm"], fl["pr"]
        self.q = fl
        tau_box = 120.0
        self.box += (self._box_target() - self.box) * min(1.0, h / tau_box)
        if self.speed > 0.05:
            mat, x = self.mix_temp(fl)
            # the plenum follows the mix quickly when air moves, slowly when it doesn't
            self.mat_true += (mat - self.mat_true) * min(1.0, h * self.speed / 1.0)
            self.box = self.mat_true
        else:
            x = 0.0
            self.mat_true += (self.box - self.mat_true) * min(1.0, h / 30.0)
        dt_mix = abs(self.rat - self.oat)
        spread = p["strat_k"] * x * (1.0 - x) * dt_mix
        air_coldest = self.mat_true - 0.5 * spread if self.oat < self.rat else self.mat_true
        tau = p["coil_lag_s"] if self.speed > 0.2 else p["coil_still_s"]
        self.coldest += (air_coldest - self.coldest) * min(1.0, h / tau)
        self.x = x
        # MAT sensor: the element sees the plane average plus eddies that didn't mix, and its lag
        # smooths them (a loose element sits near the OA side: colder and three times as noisy)
        b = math.exp(-h / max(p["mix_corr_s"], 0.5))
        self._mn = b * self._mn + math.sqrt(1 - b * b) * self.rng.gauss(0.0, 1.0)
        sd = p["mix_noise"] * x * (1.0 - x) * dt_mix
        if self.fault("element_loose"):
            seen = air_coldest - 0.3 * spread + 3.0 * sd * self._mn
        else:
            seen = self.mat_true + sd * self._mn
        self.mat_sensor.step(h, seen)
        # freezestat on the coldest point of the coil face
        if (not self.fault("frz_failed") and not self.frz_latched and self.speed > 0.2
                and self.coldest < p["frz_setpoint_f"]):
            self.frz_latched = True
            self.log(f"FREEZESTAT TRIP: coil face {self.coldest:.1f} F (MAT reads {self.mat_sensor.reading:.1f} F): "
                     "fan stops, OA damper spring-closes")
        self._gain_timer -= h
        if self._gain_timer <= 0.0:
            self._gain_timer = 1.0
            self.gain = self._process_gain()

    def _process_gain(self) -> float:
        if self.speed < 0.5:
            return 0.0
        x = self.dmpr
        return self.steady_mat(min(100.0, x + 0.5)) - self.steady_mat(max(0.0, x - 0.5))

    def _publish(self) -> None:
        s, q = self.signals, self.q
        oat_read = self.fault_value("oat_failed") if self.fault("oat_failed") else self.oat
        s["mat"] = round(self.mat_sensor.reading, 2)
        s["mat_actual"] = round(self.mat_true, 2)
        s["oat"] = round(oat_read, 2)
        s["rat"] = round(self.rat, 2)
        s["sf_status"] = bool(self.running and self.speed > 0.05)
        s["frz_stat"] = not self.frz_latched
        s["dmpr_pos"] = round(self.dmpr, 2)
        s["oa_frac"] = round(100.0 * getattr(self, "x", 0.0), 1)
        s["oa_cfm"] = round(max(0.0, q["oa"]), 0)
        s["ra_cfm"] = round(q["ra"], 0)
        s["ea_cfm"] = round(q["ea"], 0)
        s["sa_cfm"] = round(q["sa"], 0)
        s["mix_static"] = round(self.pm, 3)
        s["ret_static"] = round(self.pr, 3)
        s["coil_coldest"] = round(self.coldest, 2)
        s["process_gain"] = round(self.gain, 3)

    # ----- page ---------------------------------------------------------------------

    def page_spec(self) -> Dict[str, Any]:
        p = self.p
        return {
            "pv": {"label": "MAT", "units": "°F", "digits": 1},
            "true_label": "True MAT",
            "trip_text": "FREEZESTAT TRIPPED",
            "panels": [
                {"id": "cMat", "title": "Mixed air", "units": "°F", "height": 220, "minSpan": 6, "digits": 1,
                 "overlay": "pv", "trip": True, "series": [
                     {"key": "pv", "label": "MAT (averaging element)", "color": "--series-1", "width": 2},
                     {"key": "sp", "label": "Setpoint", "color": "--text-secondary", "width": 1.5, "dash": [6, 4]},
                     {"key": "true", "label": "True MAT", "color": "--series-7", "width": 1, "optional": True}]},
                {"id": "cDmpr", "title": "Economizer dampers", "units": "% OA", "height": 150, "fixedMin": 0,
                 "fixedMax": 100, "digits": 1, "ticks": True, "overlay": "out", "series": [
                     {"key": "out", "label": "Damper command (PID output)", "color": "--series-2", "width": 2, "step": True},
                     {"key": "dmpr", "label": "Damper position", "color": "--series-3", "width": 2},
                     {"key": "oafrac", "label": "OA fraction", "color": "--text-secondary", "width": 1.5, "dash": [6, 4]}]},
                {"id": "cTemps", "title": "Outside, return, coil face", "units": "°F", "height": 140, "minSpan": 20,
                 "digits": 1, "series": [
                     {"key": "rat", "label": "RAT", "color": "--series-3", "width": 1.5},
                     {"key": "oat", "label": "OAT", "color": "--series-1", "width": 1.5},
                     {"key": "coldest", "label": f"Coldest point on the coil (freezestat {p['frz_setpoint_f']:g} °F)",
                      "color": "--series-2", "width": 1.5, "dash": [6, 4]}]},
            ],
            "tip": [["--series-1", "MAT", "pv", 1, " °F"], ["--text-secondary", "Setpoint", "sp", 1, " °F"],
                    ["", "True MAT", "true", 2, " °F"], ["--series-2", "Command", "out", 1, " %"],
                    ["--series-3", "Damper", "dmpr", 1, " %"], ["", "OA fraction", "oafrac", 1, " %"],
                    ["", "OAT", "oat", 1, " °F"], ["", "RAT", "rat", 1, " °F"],
                    ["", "Coil coldest", "coldest", 1, " °F"], ["", "Supply", "sa", 0, " cfm"],
                    ["", "Gain", "gain", 2, " °F/%"]],
            "scores": {"digits": 1, "iae_units": "°F·s", "peaks": [["Highest MAT", "peak_pv", 1, " °F"],
                                                                  ["Coldest coil face", "low_coldest", 1, " °F"]]},
            "controls": "economizer_mat",
        }

    def tiles(self) -> List[Dict[str, Any]]:
        s, sp = self.signals, self.loop()["setpoint"]
        return [
            {"label": "Mixed air", "text": f"{s['mat']:.1f} °F"},
            {"label": "Setpoint", "text": "not written" if sp is None else f"{sp:.1f} °F"},
            {"label": "Damper command", "text": f"{float(self.inputs['econ_cmd']):.1f} %"},
            {"label": "OA fraction", "text": f"{s['oa_frac']:.0f} %"},
            {"label": "Process gain now", "text": f"{s['process_gain']:.2f} °F/%"},
            {"label": "OAT / RAT", "text": f"{s['oat']:.0f} / {s['rat']:.0f} °F"},
            {"label": "Supply fan", "status": {"ok": bool(s["sf_status"]), "good": "Running",
                                               "bad": "Not proven" if self.inputs["sf_ss"] else "Off",
                                               "warn": not self.inputs["sf_ss"]}},
            {"label": "Freezestat", "status": {"ok": bool(s["frz_stat"]), "good": "Normal", "bad": "Tripped"}},
        ]

    def side_table(self) -> Dict[str, Any]:
        s, p = self.signals, self.p
        return {"title": "Mixing box", "subtitle": "airflows and pressures", "rows": [
            ["Supply airflow", f"{s['sa_cfm']:.0f} cfm"],
            ["Outside air", f"{s['oa_cfm']:.0f} cfm ({s['oa_frac']:.0f} %)"],
            ["Return air (RA damper)", f"{s['ra_cfm']:.0f} cfm"],
            ["Exhaust air", f"{s['ea_cfm']:.0f} cfm"],
            ["Mixing plenum", f"{s['mix_static']:.2f} in."],
            ["Return plenum", f"{s['ret_static']:.2f} in."],
            ["Coldest point on the coil", f"{s['coil_coldest']:.1f} °F (freezestat {p['frz_setpoint_f']:g} °F)"],
            ["Dampers", f"OA {p['oa_blades']}, RA {p['ra_blades']}, EA {p['ea_blades']} blades; "
                        f"{p['stroke_s']:.0f} s actuator, spring-closes OA with the fan off"],
            ["OAT ramp", f"{p['oat_ramp_f_h']:g} °F/h" if p["oat_ramp_f_h"] else "steady"],
        ]}
