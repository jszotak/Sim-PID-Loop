"""
Scenario 6: discharge air temperature on a chilled water valve (docs/DAT_CHW_VALVE_DESIGN.md).

The trainee's controller runs the DAT loop, DIRECT acting (DAT above setpoint
opens the valve):
  PV      dat        discharge air temperature, F (duct averaging sensor)
  output  chw_cmd    CHW valve command, 0-100 %
  start   sf_ss      supply fan start/stop (the AHU's airflow and MAT run in the simulator)

Water side: a 2-way equal-percentage valve with authority sets the CHW flow
from the branch DP; the coil is split into segments along the water path.
Each segment is one node (its tube water plus its share of the fin/tube
metal). Water moves through the nodes in plug flow (upwind), so a valve change
reaches the air only as the water works its way through the coil: the dead time
is about (coil water + metal) / flow, short at design flow and minutes at low
load.

Air side, counterflow: the air crosses the segments in the opposite order.
Per segment, effectiveness e = 1 - exp(-UA_seg / C_air). Dry when the node is
above the air's dew point: sensible only. Wet when it is below: the air's
enthalpy moves toward saturation at the node temperature (Lewis number 1),
its temperature by the same e, and the moisture removed is the difference.
That latent load is why a humid day needs more water for the same DAT.

The coil's UA is calibrated at reset so that the design point holds
(10,000 cfm, 78 F / 60 F dew point entering, 44 F water, design flow -> 55 F).
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Tuple

from ..models.base import FaultDef, ParamInfo, SignalDef
from ..physics import psychro as ps
from ..physics.actuator import ElectricActuator
from ..physics.temperature import TempSensor
from .base import Scenario

LB_PER_GAL = 8.33


def eq_pct(pos: float, rangeability: float, authority: float) -> float:
    """
    Installed flow fraction of an equal-percentage 2-way valve (pos 0..1).
    Inherent: R^(pos-1), less the (1-pos)/R it would leak at the seat, so it
    closes to zero smoothly instead of jumping to 1/R off the seat.
    """
    pos = min(1.0, pos)
    if pos <= 0.0:
        return 0.0
    f = rangeability ** (pos - 1.0) - (1.0 - pos) / rangeability
    if f <= 0.0:
        return 0.0
    return 1.0 / math.sqrt((1.0 - authority) + authority / (f * f))


class DatChwValve(Scenario):
    TYPE = "dat_chw_valve"
    DESCRIPTION = "AHU cooling coil, discharge air temperature on the chilled water valve"
    PV = "dat"
    OUTPUT = "chw_cmd"
    SETPOINT_INPUT = "loop_sp"
    DIRECT_ACTING = True
    PV_UNITS = "F"
    SCORE_BAND_MIN = 0.5
    TRUE_SIGNAL = "dat_actual"
    TREND_FIELDS = [("vlv", "vlv_pos"), ("mat", "mat"), ("gpm", "chw_gpm"), ("transit", "transit_s"),
                    ("chwr", "chwr_temp"), ("load", "coil_mbh"), ("cfm", "sa_cfm"), ("gain", "process_gain"),
                    ("running", "sf_status")]
    PEAKS = [("true", "peak_true"), ("true", "low_true", "min")]

    DEFAULTS: Dict[str, Any] = {
        # air side (run by the simulator)
        "design_cfm": 10000.0,
        "sa_cfm": 10000.0,
        "fan_ramp_s": 30.0,
        "mat_f": 78.0,
        "mat_dp_f": 60.0,           # entering dew point (wet coil)
        # CHW
        "chws_f": 44.0,
        "dp_psi": 12.0,
        "design_dp_psi": 12.0,
        # coil
        "segments": 12,
        "coil_gal": 15.0,
        "coil_metal_btu_f": 150.0,
        "design_gpm": 50.0,
        "design_dat_f": 55.0,
        "design_mat_f": 78.0,
        "design_mat_dp_f": 60.0,
        "design_chws_f": 44.0,
        # valve
        "design_pos_pct": 75.0,     # design flow at this position (sets the valve's full-open flow)
        "rangeability": 50.0,
        "authority": 0.5,
        "stroke_s": 90.0,
        "spring_s": 20.0,
        # sensor
        "sensor_lag_s": 20.0,
        "sensor_noise_f": 0.1,
        "dat_sp": 55.0,             # the reference setpoint (LOOP_SP overrides)
        # disturbances
        "ramp_cfm_s": 0.0,          # airflow ramp rate (set by the airflow_ramp action)
    }
    PARAM_INFO = {
        "sa_cfm": ParamInfo("", "Supply airflow", "Air side", "cfm", minimum=0, maximum=12000),
        "mat_f": ParamInfo("", "Mixed air temperature", "Air side", "F", minimum=50, maximum=100),
        "mat_dp_f": ParamInfo("", "Mixed air dew point", "Air side", "F", minimum=20, maximum=75),
        "chws_f": ParamInfo("", "CHW supply temperature", "Chilled water", "F", minimum=36, maximum=60),
        "dp_psi": ParamInfo("", "CHW branch DP", "Chilled water", "psi", minimum=0, maximum=30),
        "stroke_s": ParamInfo("", "Valve actuator stroke", "Valve", "s", minimum=5, maximum=300),
        "sensor_lag_s": ParamInfo("", "DAT sensor lag", "Sensor", "s", minimum=1, maximum=120),
        "sensor_noise_f": ParamInfo("", "DAT sensor noise", "Sensor", "F", minimum=0, maximum=2),
        "dat_sp": ParamInfo("", "Setpoint (reference; LOOP_SP overrides)", "Sensor", "F", minimum=45, maximum=70),
    }
    CONDITIONS = ["sa_cfm", "mat_f", "chws_f"]
    CALIBRATION = ("design_cfm", "design_gpm", "design_dat_f", "design_mat_f", "design_mat_dp_f", "design_chws_f",
                   "coil_gal", "segments", "design_pos_pct", "rangeability", "authority", "design_dp_psi")

    INPUTS = [
        SignalDef("chw_cmd", "analog", "percent", "CHW valve command (loop output)", 0.0),
        SignalDef("sf_ss", "binary", "", "Supply fan start/stop", False),
        SignalDef("loop_sp", "analog", "degreesFahrenheit", "Loop setpoint written by the controller (-1 = none)", -1.0),
    ]
    SIGNALS = [
        SignalDef("dat", "analog", "degreesFahrenheit", "Discharge air temperature (sensor)", 0.0),
        SignalDef("dat_actual", "analog", "degreesFahrenheit", "True discharge air temperature", 0.0),
        SignalDef("mat", "analog", "degreesFahrenheit", "Mixed air temperature", 0.0),
        SignalDef("sf_status", "binary", "", "Supply fan status", False),
        SignalDef("sa_cfm", "analog", "cubicFeetPerMinute", "Supply airflow", 0.0),
        SignalDef("chws_temp", "analog", "degreesFahrenheit", "CHW supply temperature at the coil", 0.0),
        SignalDef("vlv_pos", "analog", "percent", "CHW valve position", 0.0),
        SignalDef("chw_gpm", "analog", "usGallonsPerMinute", "CHW flow", 0.0),
        SignalDef("chwr_temp", "analog", "degreesFahrenheit", "CHW return temperature", 0.0),
        SignalDef("coil_mbh", "analog", "kiloBtusPerHour", "Coil load, total", 0.0),
        SignalDef("sens_mbh", "analog", "kiloBtusPerHour", "Coil load, sensible", 0.0),
        SignalDef("transit_s", "analog", "seconds", "Time for water to get through the coil (dead time)", 0.0),
        SignalDef("process_gain", "analog", "noUnits", "DAT change per 1 % of valve at steady state now (F/%)", 0.0),
    ]
    FAULTS = [
        FaultDef("valve_stuck", "CHW valve stuck where it is", "Valve"),
        FaultDef("actuator_failed", "Valve actuator failed (spring-closes)", "Valve"),
        FaultDef("dat_failed", "DAT sensor failed (value = reading, F)", "Sensor", kind="number", default=0.0),
        FaultDef("coil_fouled", "Coil air side fouled (UA -30 %)", "Coil"),
        FaultDef("chw_lost", "CHW supply lost (pump tripped: no flow)", "Chilled water"),
    ]
    ACTIONS = ["set_airflow", "airflow_ramp", "set_mat", "set_chws", "set_dp"]

    # ----- build / reset ------------------------------------------------------

    def reset(self) -> None:
        p = self.p
        self._carry = 0.0
        self.n = int(p["segments"])
        self._calibrate()
        self.act = ElectricActuator(stroke_s=p["stroke_s"], spring_s=p["spring_s"])
        self.cfm = 0.0
        self.cfm_target: Optional[float] = None
        self.nodes = [p["mat_f"]] * self.n        # coil sits at mixed air temperature, fan off
        self.dat_true = p["mat_f"]
        self.gpm = 0.0
        self.q_tot = self.q_sens = 0.0
        self.chwr = p["chws_f"]
        self.sensor = TempSensor(p["sensor_lag_s"], p["sensor_noise_f"], self.rng, p["mat_f"])
        self.gain = 0.0
        self._gain_timer = 0.0

    def _calibrate(self) -> None:
        """Valve full-open flow from the design position; coil UA so the design point gives design DAT."""
        p = self.p
        self.qmax = p["design_gpm"] / eq_pct(p["design_pos_pct"] / 100.0, p["rangeability"], p["authority"])
        lo, hi = math.log(500.0), math.log(500000.0)
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            self.ua = math.exp(mid)
            dat = self.steady(p["design_gpm"], p["design_cfm"], p["design_mat_f"], p["design_mat_dp_f"],
                              p["design_chws_f"])[0]
            if dat > p["design_dat_f"]:
                lo = mid
            else:
                hi = mid
        self.ua = math.exp(0.5 * (lo + hi))

    def set_param(self, name: str, value: Any) -> None:
        super().set_param(name, value)
        p = self.p
        self.act.stroke_s = p["stroke_s"]
        self.sensor.lag_s, self.sensor.noise_f = p["sensor_lag_s"], p["sensor_noise_f"]
        if name == "sa_cfm":
            self.cfm_target = None
        if name in self.CALIBRATION:
            self._calibrate()

    # ----- coil ---------------------------------------------------------------------

    def _ua(self) -> float:
        return self.ua * (0.7 if self.fault("coil_fouled") else 1.0)

    def air_pass(self, nodes: List[float], cfm: float, t_in: float, w_in: float, ua: float) -> Tuple[List[float], float, float]:
        """Air crosses the segments from the last (water outlet end) to the first.
        Returns (heat to each node Btu/h, leaving air temperature, leaving humidity ratio)."""
        n = len(nodes)
        m_a = 4.5 * cfm                      # lb dry air per h
        c_a = 1.08 * cfm
        q = [0.0] * n
        t, w = t_in, w_in
        if cfm <= 1.0:
            return q, t, w
        e = 1.0 - math.exp(-(ua / n) / c_a)
        for i in range(n - 1, -1, -1):
            ts = nodes[i]
            if ts < ps.dew_point(w):                     # wet: enthalpy toward saturation at the surface
                h = ps.enthalpy(t, w)
                h2 = h - e * (h - ps.h_sat(ts))
                t2 = t - e * (t - ts)
                w2 = min(max(0.0, ps.w_from_h(h2, t2)), ps.w_sat(t2))
                h2 = ps.enthalpy(t2, w2)
                q[i] = m_a * (h - h2)
                t, w = t2, w2
            else:                                       # dry
                t2 = t - e * (t - ts)
                q[i] = c_a * (t - t2)
                t = t2
        return q, t, w

    def steady(self, gpm: float, cfm: float, mat: float, mat_dp: float, chws: float,
               ua: Optional[float] = None) -> Tuple[float, float, float, float]:
        """(DAT, CHW return, total Btu/h, sensible Btu/h) once the coil has settled."""
        ua = self.ua if ua is None else ua
        n = int(self.p["segments"])
        if gpm <= 1e-6 or cfm <= 1.0:
            return mat, chws, 0.0, 0.0
        w_in = ps.w_from_dew_point(mat_dp)
        m_w = 500.0 * gpm
        nodes = [chws + (mat - chws) * (i + 0.5) / n * 0.5 for i in range(n)]
        for _ in range(300):
            q, t_out, w_out = self.air_pass(nodes, cfm, mat, w_in, ua)
            t, new = chws, []
            for i in range(n):
                t = min(mat, max(chws, t + q[i] / m_w))     # a node sits between the water and the air
                new.append(t)
            diff = max(abs(a - b) for a, b in zip(nodes, new))
            nodes = [0.5 * a + 0.5 * b for a, b in zip(nodes, new)]
            if diff < 1e-4:
                break
        q, t_out, w_out = self.air_pass(nodes, cfm, mat, w_in, ua)
        return t_out, nodes[-1], sum(q), 1.08 * cfm * (mat - t_out)

    def valve_gpm(self, pos_pct: float) -> float:
        p = self.p
        if self.fault("chw_lost"):
            return 0.0
        return self.qmax * eq_pct(pos_pct / 100.0, p["rangeability"], p["authority"]) * \
            math.sqrt(max(0.0, p["dp_psi"]) / p["design_dp_psi"])

    # ----- actions ---------------------------------------------------------------

    def action(self, name: str, value: Any = None) -> None:
        if name == "set_airflow":
            self.set_param("sa_cfm", float(value))
            self.log(f"supply airflow {float(value):.0f} cfm")
        elif name == "airflow_ramp":
            if isinstance(value, dict):
                to, secs = float(value["to"]), float(value.get("s", 600))
            else:
                a, _, b = str(value).partition("/")
                to, secs = float(a), float(b or 600)
            self.cfm_target = max(0.0, to)
            self.p["ramp_cfm_s"] = abs(to - self.p["sa_cfm"]) / max(secs, 0.1)
            self.log(f"supply airflow ramps to {to:.0f} cfm over {secs:.0f} s")
        elif name == "set_mat":
            self.set_param("mat_f", float(value))
            self.log(f"mixed air {float(value):.1f} F")
        elif name == "set_chws":
            self.set_param("chws_f", float(value))
            self.log(f"CHW supply {float(value):.1f} F")
        elif name == "set_dp":
            self.set_param("dp_psi", float(value))
            self.log(f"CHW branch DP {float(value):.1f} psi")
        else:
            raise KeyError(f"{self.TYPE}: no action named {name!r}")

    # ----- physics ----------------------------------------------------------------

    def _step(self, h: float) -> None:
        p = self.p
        # airflow setpoint ramp, then the fan
        if self.cfm_target is not None:
            d = self.cfm_target - p["sa_cfm"]
            stepv = p["ramp_cfm_s"] * h
            p["sa_cfm"] = self.cfm_target if abs(d) <= stepv else p["sa_cfm"] + math.copysign(stepv, d)
            if p["sa_cfm"] == self.cfm_target:
                self.cfm_target = None
        running = bool(self.inputs["sf_ss"])
        goal = p["sa_cfm"] if running else 0.0
        r = p["design_cfm"] * h / p["fan_ramp_s"]
        self.cfm += max(-r, min(r, goal - self.cfm))
        self.running = running
        # valve
        stem = self.act.step(h, float(self.inputs["chw_cmd"]), powered=not self.fault("actuator_failed"),
                             stuck=self.fault("valve_stuck"))
        self.gpm = self.valve_gpm(stem)
        # coil: air heats the nodes, water flows through them (plug flow)
        w_in = ps.w_from_dew_point(min(p["mat_dp_f"], p["mat_f"]))
        q, t_out, w_out = self.air_pass(self.nodes, self.cfm, p["mat_f"], w_in, self._ua())
        c_node = (p["coil_gal"] * LB_PER_GAL + p["coil_metal_btu_f"]) / self.n
        m_w = 500.0 * self.gpm                          # Btu/h per F
        new = list(self.nodes)
        upstream = p["chws_f"]
        for i in range(self.n):
            adv = m_w * (upstream - self.nodes[i])
            new[i] = self.nodes[i] + (q[i] + adv) * h / 3600.0 / c_node
            upstream = self.nodes[i]
        if self.cfm <= 1.0:                             # still air: the coil drifts toward the mixed air
            new = [x + (p["mat_f"] - x) * min(1.0, h / 600.0) for x in new]
        self.nodes = new
        self.q_tot = sum(q)
        self.q_sens = 1.08 * self.cfm * (p["mat_f"] - t_out) if self.cfm > 1.0 else 0.0
        self.chwr = self.nodes[-1] if self.gpm > 0 else p["chws_f"]
        # the duct: air leaving the coil; with no airflow it drifts to the mixed air
        if self.cfm > 1.0:
            self.dat_true += (t_out - self.dat_true) * min(1.0, h / 1.0)
        else:
            self.dat_true += (p["mat_f"] - self.dat_true) * min(1.0, h / 120.0)
        self.sensor.failed_value = self.fault_value("dat_failed") if self.fault("dat_failed") else None
        self.sensor.step(h, self.dat_true)
        self._gain_timer -= h
        if self._gain_timer <= 0.0:
            self._gain_timer = 2.0
            self.gain = self._process_gain()

    def _process_gain(self) -> float:
        p = self.p
        if self.cfm < 100.0 or self.fault("chw_lost"):
            return 0.0
        x = self.act.stem
        lo, hi = max(0.0, x - 0.5), min(100.0, x + 0.5)
        args = (self.cfm, p["mat_f"], min(p["mat_dp_f"], p["mat_f"]), p["chws_f"], self._ua())
        a = self.steady(self.valve_gpm(lo), *args)[0]
        b = self.steady(self.valve_gpm(hi), *args)[0]
        return (b - a) / max(hi - lo, 1e-6)

    def _publish(self) -> None:
        s, p = self.signals, self.p
        s["dat"] = round(self.sensor.reading, 2)
        s["dat_actual"] = round(self.dat_true, 2)
        s["mat"] = round(p["mat_f"], 2)
        s["sf_status"] = bool(getattr(self, "running", False) and self.cfm > 0.05 * p["design_cfm"])
        s["sa_cfm"] = round(self.cfm, 0)
        s["chws_temp"] = round(p["chws_f"], 2)
        s["vlv_pos"] = round(self.act.stem, 2)
        s["chw_gpm"] = round(self.gpm, 1)
        s["chwr_temp"] = round(self.chwr, 2)
        s["coil_mbh"] = round(self.q_tot / 1000.0, 1)
        s["sens_mbh"] = round(self.q_sens / 1000.0, 1)
        vol = p["coil_gal"] + p["coil_metal_btu_f"] / LB_PER_GAL
        s["transit_s"] = round(min(3600.0, vol / self.gpm * 60.0), 0) if self.gpm > 0.01 else 3600.0
        s["process_gain"] = round(self.gain, 3)

    def loop(self) -> Dict[str, Any]:
        out = super().loop()
        if self.inputs.get("loop_sp", -1.0) == -1.0:
            out["setpoint"] = self.p["dat_sp"]
        return out

    # ----- page ---------------------------------------------------------------------

    def page_spec(self) -> Dict[str, Any]:
        return {
            "pv": {"label": "DAT", "units": "°F", "digits": 1},
            "true_label": "True DAT",
            "trip_text": "",
            "panels": [
                {"id": "cDat", "title": "Discharge air", "units": "°F", "height": 220, "minSpan": 6, "digits": 1,
                 "overlay": "pv", "series": [
                     {"key": "pv", "label": "DAT (sensor)", "color": "--series-1", "width": 2},
                     {"key": "sp", "label": "Setpoint", "color": "--text-secondary", "width": 1.5, "dash": [6, 4]},
                     {"key": "true", "label": "True DAT", "color": "--series-7", "width": 1, "optional": True}]},
                {"id": "cVlv", "title": "CHW valve", "units": "%", "height": 150, "fixedMin": 0, "fixedMax": 100,
                 "digits": 1, "ticks": True, "overlay": "out", "series": [
                     {"key": "out", "label": "Valve command (PID output)", "color": "--series-2", "width": 2, "step": True},
                     {"key": "vlv", "label": "Valve position", "color": "--series-3", "width": 2}]},
                {"id": "cFlowD", "title": "CHW flow and dead time", "units": "gpm / s", "height": 130, "fixedMin": 0,
                 "minSpan": 60, "digits": 0, "series": [
                     {"key": "gpm", "label": "CHW flow, gpm", "color": "--series-1", "width": 2},
                     {"key": "transit", "label": "Cold-water front through the coil, s", "color": "--series-2",
                      "width": 1.5, "dash": [6, 4]}]},
            ],
            "tip": [["--series-1", "DAT", "pv", 1, " °F"], ["--text-secondary", "Setpoint", "sp", 1, " °F"],
                    ["", "True DAT", "true", 2, " °F"], ["", "MAT", "mat", 1, " °F"],
                    ["--series-2", "Command", "out", 1, " %"], ["--series-3", "Valve", "vlv", 1, " %"],
                    ["--series-1", "CHW flow", "gpm", 1, " gpm"], ["--series-2", "Coil transit", "transit", 0, " s"],
                    ["", "CHW return", "chwr", 1, " °F"], ["", "Airflow", "cfm", 0, " cfm"],
                    ["", "Gain", "gain", 2, " °F/%"]],
            "scores": {"digits": 1, "iae_units": "°F·s", "peaks": [["Highest DAT", "peak_true", 1, " °F"],
                                                                  ["Lowest DAT", "low_true", 1, " °F"]]},
            "controls": "dat_chw_valve",
        }

    def tiles(self) -> List[Dict[str, Any]]:
        s, sp = self.signals, self.loop()["setpoint"]
        return [
            {"label": "Discharge air", "text": f"{s['dat']:.1f} °F"},
            {"label": "Setpoint", "text": f"{sp:.1f} °F"},
            {"label": "Valve command", "text": f"{float(self.inputs['chw_cmd']):.1f} %"},
            {"label": "CHW flow", "text": f"{s['chw_gpm']:.0f} gpm"},
            {"label": "Process gain now", "text": f"{s['process_gain']:.2f} °F/%"},
            {"label": "Coil dead time", "text": f"{s['transit_s']:.0f} s" if s["transit_s"] < 3600 else "no flow"},
            {"label": "Supply fan", "status": {"ok": bool(s["sf_status"]), "good": "Running",
                                               "bad": "Not proven" if self.inputs["sf_ss"] else "Off",
                                               "warn": not self.inputs["sf_ss"]}},
            {"label": "Airflow", "text": f"{s['sa_cfm']:.0f} cfm"},
        ]

    def side_table(self) -> Dict[str, Any]:
        s, p = self.signals, self.p
        lat = s["coil_mbh"] - s["sens_mbh"]
        return {"title": "Cooling coil", "subtitle": "air and water", "rows": [
            ["Air", f"{s['sa_cfm']:.0f} cfm, {p['mat_f']:.1f} °F entering (dew point {p['mat_dp_f']:.0f} °F)"],
            ["Chilled water", f"{s['chw_gpm']:.1f} gpm, {s['chws_temp']:.1f} °F in, {s['chwr_temp']:.1f} °F out"],
            ["Coil load", f"{s['coil_mbh']:.0f} MBH ({s['sens_mbh']:.0f} sensible, {lat:.0f} latent)"],
            ["Valve", f"{s['vlv_pos']:.1f} % open, {self.qmax:.0f} gpm wide open at {p['dp_psi']:.1f} psi"],
            ["Cold-water front through the coil", f"{s['transit_s']:.0f} s" if s["transit_s"] < 3600 else "no flow"],
            ["Gain now", f"{s['process_gain']:.2f} °F per 1 % of valve (steady)"],
        ]}
