"""
Scenario 2: hot water converter with an oversized steam valve (docs/HW_CONVERTER_DESIGN.md).

The trainee's controller runs the HWS loop:
  PV      hws            HW supply temperature, F (thermowell downstream of the converter)
  output  stm_vlv_cmd    steam valve command, 0-100 %
  start   hwp_ss         HW pump start/stop (the valve should be interlocked with hwp_status)

What happens physically:
- The steam valve's stem moves over the whole stroke, but the oversized plug
  passes nothing until dead_pct (18 %). Above that, a few % of stroke passes
  the whole load: the gain in the live band is very high.
- The converter shell runs at whatever pressure makes the steam through the
  valve equal the steam condensing on the tubes; at a 140 F setpoint that is
  usually a vacuum *(A: condensate still drains)*.
- The loop: converter -> sensor pipe -> supply pipe -> building -> return
  pipe -> converter. The building gives off heat in proportion to load % x
  (average water temperature - room). A supply temperature change comes back
  as a return temperature change a loop time later (about 7.5 min).
- The high limit aquastat at the converter outlet cuts the actuator's power
  (spring return closes the valve) and latches until reset.

The valve's Cv is calibrated at reset: a steady cal_cmd_pct at cal_load_pct
gives cal_hws_f (215 F at 28 % at 50 % load by default).

Each 50 ms step: pump -> actuator -> shell (steam flow = condensing) ->
converter water -> pipes and building (plug flow in cells) -> sensors ->
high limit.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Tuple

from ..models.base import FaultDef, ParamInfo, SignalDef
from ..physics.steam import PSIA_ATM, ElectricActuator, SteamValve, hfg, psat, psig, steam_flow, tsat
from .base import Scenario

LB_PER_GAL = 8.2            # hot water
BTUH_PER_GPM_F = 500.0      # 1 gpm of water, Btu/h per F (rule of thumb used on drawings)


def _bisect(f, lo: float, hi: float, iters: int = 50) -> float:
    flo = f(lo)
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        fm = f(mid)
        if (fm > 0) == (flo > 0):
            lo, flo = mid, fm
        else:
            hi = mid
    return 0.5 * (lo + hi)


class Pipe:
    """Plug flow in equal cells (upwind): what goes in comes out volume / flow later."""

    def __init__(self, gal: float, cells: int, temp: float):
        self.n = max(1, cells)
        self.cell_gal = max(gal, 1e-3) / self.n
        self.t = [temp] * self.n

    def step(self, t_in: float, gal_moved: float) -> float:
        if gal_moved <= 0.0:
            return self.t[-1]
        f = min(1.0, gal_moved / self.cell_gal)
        for i in range(self.n - 1, 0, -1):
            self.t[i] += (self.t[i - 1] - self.t[i]) * f
        self.t[0] += (t_in - self.t[0]) * f
        return self.t[-1]

    @property
    def out(self) -> float:
        return self.t[-1]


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


class HwConverter(Scenario):
    TYPE = "hw_converter"
    DESCRIPTION = "Steam-to-hot-water converter, HW supply temperature on the steam valve"
    PV = "hws"
    OUTPUT = "stm_vlv_cmd"
    SETPOINT_INPUT = "loop_sp"
    PV_UNITS = "F"
    SCORE_BAND_MIN = 1.0
    TRUE_SIGNAL = "hws_actual"
    TREND_FIELDS = [("stem", "stem_pos"), ("hwr", "hwr"), ("conv", "conv_temp"), ("heat", "heat_mbh"),
                    ("load", "load_mbh"), ("steam", "steam_lbh"), ("shell", "shell_psig"), ("gpm", "hw_gpm"),
                    ("gain", "process_gain"), ("sgain", "steady_gain"), ("hl_ok", "hws_hi_lim"), ("running", "hwp_status")]
    TRIP_FIELD = "hl_ok"
    PEAKS = [("conv", "peak_conv")]

    DEFAULTS: Dict[str, Any] = {
        # building and loop
        "design_mbh": 2000.0,          # building load at 100 % with design water temperatures
        "hws_design_f": 140.0,
        "hwr_design_f": 120.0,
        "room_f": 70.0,
        "load_pct": 50.0,
        "loop_gal": 1500.0,            # supply 40 %, building 20 %, return 40 %
        "bldg_mass_btu_f": 2000.0,     # coils, radiation and piping metal in the building
        "hw_gpm": 200.0,
        "pump_ramp_s": 5.0,
        "init_temp_f": 100.0,
        # converter
        "ua_btuh_f": 80000.0,
        "conv_gal": 50.0,
        "conv_metal_btu_f": 60.0,
        # steam and valve
        "steam_psig": 15.0,
        "dip_s": 120.0,
        "valve_dead_pct": 18.0,
        "cal_cmd_pct": 28.0,           # a steady command of cal_cmd_pct ...
        "cal_hws_f": 215.0,            # ... gives cal_hws_f ...
        "cal_load_pct": 50.0,          # ... at this building load
        "stroke_s": 75.0,
        "valve_hyst_pct": 0.0,
        "spring_s": 20.0,
        # sensors and safeties
        "sensor_pipe_gal": 10.0,
        "well_lag_s": 10.0,
        "sensor_noise_f": 0.1,
        "hl_setpoint_f": 200.0,
    }
    PARAM_INFO = {
        "load_pct": ParamInfo("", "Building load", "Conditions", "%", minimum=0, maximum=120),
        "steam_psig": ParamInfo("", "Steam supply pressure", "Steam", "psig", minimum=2, maximum=35),
        "valve_dead_pct": ParamInfo("", "Valve dead band (no steam below)", "Steam valve", "%", minimum=0, maximum=60),
        "cal_cmd_pct": ParamInfo("", "Steady command that gives the calibration temperature", "Steam valve", "%",
                                 minimum=1, maximum=100),
        "cal_hws_f": ParamInfo("", "Calibration temperature", "Steam valve", "F", minimum=100, maximum=240),
        "stroke_s": ParamInfo("", "Actuator stroke time", "Steam valve", "s", minimum=5, maximum=300),
        "valve_hyst_pct": ParamInfo("", "Valve hysteresis (backlash)", "Steam valve", "%", minimum=0, maximum=10),
        "well_lag_s": ParamInfo("", "Thermowell lag", "Sensor", "s", minimum=0.5, maximum=60),
        "sensor_noise_f": ParamInfo("", "Sensor noise", "Sensor", "F", minimum=0, maximum=2),
        "hl_setpoint_f": ParamInfo("", "High limit aquastat", "Safeties", "F", minimum=120, maximum=240),
        "loop_gal": ParamInfo("", "Loop water volume (at reset)", "Loop", "gal", minimum=100, maximum=20000),
    }
    CONDITIONS = ["load_pct"]
    CALIBRATION = ("valve_dead_pct", "cal_cmd_pct", "cal_hws_f", "cal_load_pct", "ua_btuh_f", "hw_gpm",
                   "design_mbh", "hws_design_f", "hwr_design_f", "room_f")

    INPUTS = [
        SignalDef("stm_vlv_cmd", "analog", "percent", "Steam valve command (loop output)", 0.0),
        SignalDef("hwp_ss", "binary", "", "HW pump start/stop", False),
        SignalDef("loop_sp", "analog", "degreesFahrenheit", "Loop setpoint written by the controller (-1 = none)", -1.0),
    ]
    SIGNALS = [
        SignalDef("hws", "analog", "degreesFahrenheit", "HW supply temperature (thermowell)", 0.0),
        SignalDef("hws_actual", "analog", "degreesFahrenheit", "True HW supply temperature at the sensor", 0.0),
        SignalDef("hwr", "analog", "degreesFahrenheit", "HW return temperature", 0.0),
        SignalDef("conv_temp", "analog", "degreesFahrenheit", "Water temperature in the converter (high limit)", 0.0),
        SignalDef("hwp_status", "binary", "", "HW pump status (current switch)", False),
        SignalDef("hws_hi_lim", "binary", "", "High limit aquastat (closed = normal)", True),
        SignalDef("stem_pos", "analog", "percent", "Steam valve stem position", 0.0),
        SignalDef("steam_lbh", "analog", "poundsMassPerHour", "Steam flow", 0.0),
        SignalDef("heat_mbh", "analog", "kiloBtusPerHour", "Heat from the converter to the water", 0.0),
        SignalDef("load_mbh", "analog", "kiloBtusPerHour", "Heat the building is taking", 0.0),
        SignalDef("shell_psig", "analog", "poundsForcePerSquareInch",
                  "Converter shell pressure, psig (negative = vacuum)", 0.0),
        SignalDef("hw_gpm", "analog", "usGallonsPerMinute", "HW flow", 0.0),
        SignalDef("process_gain", "analog", "noUnits",
                  "HWS change per 1 % of valve right now, return water as it is (F/%)", 0.0),
        SignalDef("steady_gain", "analog", "noUnits",
                  "HWS change per 1 % of valve once the return water comes back around (F/%)", 0.0),
    ]
    FAULTS = [
        FaultDef("pump_trip", "HW pump trips (status off, no flow)", "Pump"),
        FaultDef("no_flow", "Pump runs, no flow (closed isolation valve; status stays on)", "Pump"),
        FaultDef("trap_failed", "Steam trap failed closed (shell floods)", "Steam"),
        FaultDef("valve_stuck", "Steam valve stuck where it is", "Steam valve"),
        FaultDef("sensor_failed", "HWS sensor failed (value = reading, F)", "Sensor", kind="number", default=0.0),
        FaultDef("hl_failed", "High limit failed (never trips)", "Safeties"),
    ]
    ACTIONS = ["hl_reset", "set_load", "steam_dip"]

    # ----- build / reset ------------------------------------------------------

    def reset(self) -> None:
        p = self.p
        t0 = p["init_temp_f"]
        self._carry = 0.0
        self.valve = SteamValve(dead_pct=p["valve_dead_pct"])
        self.valve.cv = self.calibrate_cv()
        self.act = ElectricActuator(stroke_s=p["stroke_s"], hysteresis_pct=p["valve_hyst_pct"], spring_s=p["spring_s"])
        v = p["loop_gal"]
        self.sensor_pipe = Pipe(p["sensor_pipe_gal"], 5, t0)
        self.supply = Pipe(0.4 * v - p["sensor_pipe_gal"], 40, t0)
        self.ret = Pipe(0.4 * v, 40, t0)
        self.bldg_gal = 0.2 * v
        self.t_conv = t0
        self.t_bldg = t0
        self.gpm = 0.0
        self.q = 0.0
        self.q_load = 0.0
        self.w_steam = 0.0
        self.p_shell = psat(t0)
        self.hl_latched = False
        self.trap = 1.0                      # UA multiplier (trap failed: falls to 0.3)
        self.dip_left = 0.0
        self.dip_psig = 0.0
        self.gain = 0.0
        self.steady_gain = 0.0
        self._gain_timer = 0.0
        self._steady_timer = 0.0
        self.hws_sensor = TempSensor(p["well_lag_s"], p["sensor_noise_f"], self.rng, t0)
        self.hwr_sensor = TempSensor(p["well_lag_s"], 0.0, self.rng, t0)

    @property
    def ua_bldg(self) -> float:
        p = self.p
        return p["design_mbh"] * 1000.0 / max(1.0, 0.5 * (p["hws_design_f"] + p["hwr_design_f"]) - p["room_f"])

    def set_param(self, name: str, value: Any) -> None:
        super().set_param(name, value)
        p = self.p
        self.act.stroke_s, self.act.hysteresis_pct = p["stroke_s"], p["valve_hyst_pct"]
        self.hws_sensor.lag_s = self.hwr_sensor.lag_s = p["well_lag_s"]
        self.hws_sensor.noise_f = p["sensor_noise_f"]
        if name in self.CALIBRATION:
            self.valve.dead_pct = p["valve_dead_pct"]
            self.valve.cv = self.calibrate_cv()

    # ----- steady state (calibration and process gain) -------------------------

    def shell(self, cv: float, p1: float, ua: float, t_water: float) -> Tuple[float, float, float]:
        """(heat Btu/h, steam lb/h, shell psia) with steam through the valve = steam condensing."""
        if cv <= 0.0 or t_water >= tsat(p1) - 1e-6:
            return 0.0, 0.0, psat(min(t_water, tsat(p1)))

        def f(p2: float) -> float:
            return steam_flow(cv, p1, p2) * hfg(p2) - ua * max(0.0, tsat(p2) - t_water)

        p2 = _bisect(f, 0.3, p1, 45)
        w = steam_flow(cv, p1, p2)
        return w * hfg(p2), w, p2

    def steady_hws(self, stem_pct: float, load_pct: float, cv: Optional[float] = None,
                   steam_psig: Optional[float] = None, ua: Optional[float] = None, gpm: Optional[float] = None) -> float:
        """HWS where converter heat = building load, valve held at stem_pct."""
        p = self.p
        cv_full = self.valve.cv if cv is None else cv
        cv_eff = cv_full * self.valve.flow_fraction(stem_pct)
        p1 = (p["steam_psig"] if steam_psig is None else steam_psig) + PSIA_ATM
        ua = p["ua_btuh_f"] if ua is None else ua
        m = BTUH_PER_GPM_F * (p["hw_gpm"] if gpm is None else gpm)
        lu = load_pct / 100.0 * self.ua_bldg
        room = p["room_f"]

        def bldg(hws: float) -> float:
            return lu * max(0.0, hws - room) / (1.0 + lu / (2.0 * m))

        def f(hws: float) -> float:
            return self.shell(cv_eff, p1, ua, hws)[0] - bldg(hws)

        if cv_eff <= 0.0:
            return room
        return _bisect(f, room, tsat(p1), 40)

    def calibrate_cv(self) -> float:
        """Full-stroke Cv so that a steady cal_cmd_pct at cal_load_pct gives cal_hws_f."""
        p = self.p
        if p["cal_cmd_pct"] <= p["valve_dead_pct"]:
            raise ValueError("the calibration command must be above the valve dead band")
        self.valve = getattr(self, "valve", SteamValve())
        self.valve.dead_pct = p["valve_dead_pct"]
        target, cmd, load = p["cal_hws_f"], p["cal_cmd_pct"], p["cal_load_pct"]
        if self.steady_hws(cmd, load, cv=1e5) < target:
            raise ValueError(f"the converter can't reach {target:.0f} F at {load:.0f} % load "
                             f"with {p['steam_psig']:.0f} psig steam")
        lo, hi = math.log(0.01), math.log(1e5)
        for _ in range(50):
            mid = 0.5 * (lo + hi)
            if self.steady_hws(cmd, load, cv=math.exp(mid)) < target:
                lo = mid
            else:
                hi = mid
        return math.exp(0.5 * (lo + hi))

    def converter_out(self, stem_pct: float, t_in: float, gpm: float, ua: float, p1: float) -> float:
        """Converter outlet once its own water settles, with the return water as it is now."""
        cv_eff = self.valve.cv_at(stem_pct)
        m = BTUH_PER_GPM_F * gpm
        if cv_eff <= 0.0 or m <= 0.0 or t_in >= tsat(p1):
            return t_in
        return _bisect(lambda tc: self.shell(cv_eff, p1, ua, tc)[0] - m * (tc - t_in), t_in, tsat(p1), 40)

    def _process_gain(self) -> float:
        """
        F of HWS per 1 % of valve right now: the converter's response with the
        return water as it is (what the loop sees before the return comes back).
        """
        if self.gpm < 0.1 * self.p["hw_gpm"]:
            return 0.0
        x, kw = self.act.stem, (self.ret.out, self.gpm, self.p["ua_btuh_f"] * self.trap, self.p1)
        return self.converter_out(min(100.0, x + 0.5), *kw) - self.converter_out(max(0.0, x - 0.5), *kw)

    def _steady_gain(self) -> float:
        if self.gpm < 0.1 * self.p["hw_gpm"]:
            return 0.0
        x = self.act.stem
        kw = dict(steam_psig=self.p1 - PSIA_ATM, ua=self.p["ua_btuh_f"] * self.trap, gpm=self.gpm)
        return (self.steady_hws(min(100.0, x + 0.5), self.p["load_pct"], **kw)
                - self.steady_hws(max(0.0, x - 0.5), self.p["load_pct"], **kw))

    # ----- actions ---------------------------------------------------------------

    def action(self, name: str, value: Any = None) -> None:
        if name == "hl_reset":
            if not self.fault("hl_failed") and self.t_conv > self.p["hl_setpoint_f"] - 5.0:
                raise ValueError("converter water is still within 5 F of the high limit")
            self.hl_latched = False
            self.log("high limit reset")
        elif name == "set_load":
            self.set_param("load_pct", float(value))
            self.log(f"building load {float(value):.0f} %")
        elif name == "steam_dip":
            psig_to = 8.0 if value in (None, "", True) else float(value)
            self.dip_psig = max(0.5, min(psig_to, self.p["steam_psig"]))
            self.dip_left = self.p["dip_s"]
            self.log(f"steam pressure dips to {self.dip_psig:.0f} psig for {self.p['dip_s']:.0f} s")
        else:
            raise KeyError(f"{self.TYPE}: no action named {name!r}")

    # ----- physics ----------------------------------------------------------------

    @property
    def p1(self) -> float:
        return (self.dip_psig if self.dip_left > 0 else self.p["steam_psig"]) + PSIA_ATM

    def _step(self, h: float) -> None:
        p = self.p
        # pump
        running = bool(self.inputs["hwp_ss"]) and not self.fault("pump_trip")
        target = p["hw_gpm"] if running and not self.fault("no_flow") else 0.0
        rate = p["hw_gpm"] * h / max(p["pump_ramp_s"], 0.1)
        self.gpm += max(-rate, min(rate, target - self.gpm))
        self.running = running
        # steam supply
        if self.dip_left > 0:
            self.dip_left -= h
            if self.dip_left <= 0:
                self.log(f"steam pressure back to {p['steam_psig']:.0f} psig")
        # trap failed: the shell floods over a few minutes and the tubes lose surface
        goal = 0.3 if self.fault("trap_failed") else 1.0
        self.trap += (goal - self.trap) * min(1.0, h / 60.0)
        # valve
        stem = self.act.step(h, float(self.inputs["stm_vlv_cmd"]), powered=not self.hl_latched,
                             stuck=self.fault("valve_stuck"))
        # shell and converter water
        ua = p["ua_btuh_f"] * self.trap
        self.q, self.w_steam, self.p_shell = self.shell(self.valve.cv_at(stem), self.p1, ua, self.t_conv)
        m = BTUH_PER_GPM_F * self.gpm
        c_conv = p["conv_gal"] * LB_PER_GAL + p["conv_metal_btu_f"]
        t_in = self.ret.out
        self.t_conv += (self.q + m * (t_in - self.t_conv)) * h / 3600.0 / c_conv
        # loop: plug flow, building as one mixed volume
        gal = self.gpm / 60.0 * h
        t_s = self.sensor_pipe.step(self.t_conv, gal)
        t_b_in = self.supply.step(t_s, gal)
        lu = p["load_pct"] / 100.0 * self.ua_bldg
        self.q_load = max(0.0, lu * (0.5 * (t_b_in + self.t_bldg) - p["room_f"])) if self.gpm > 1.0 else \
            max(0.0, lu * (self.t_bldg - p["room_f"]))
        c_b = self.bldg_gal * LB_PER_GAL + p["bldg_mass_btu_f"]
        self.t_bldg += (m * (t_b_in - self.t_bldg) - self.q_load) * h / 3600.0 / c_b
        self.ret.step(self.t_bldg, gal)
        # sensors
        self.hws_sensor.failed_value = self.fault_value("sensor_failed") if self.fault("sensor_failed") else None
        self.hws_sensor.step(h, self.sensor_pipe.out)
        self.hwr_sensor.step(h, self.ret.out)
        # high limit at the converter outlet
        if not self.fault("hl_failed") and not self.hl_latched and self.t_conv > p["hl_setpoint_f"]:
            self.hl_latched = True
            self.log(f"HIGH LIMIT TRIP at {self.t_conv:.1f} F in the converter: steam valve spring-closes")
        self._gain_timer -= h
        if self._gain_timer <= 0.0:
            self._gain_timer = 1.0
            self.gain = self._process_gain()
        self._steady_timer -= h
        if self._steady_timer <= 0.0:
            self._steady_timer = 5.0
            self.steady_gain = self._steady_gain()

    def _publish(self) -> None:
        s = self.signals
        s["hws"] = round(max(0.0, min(300.0, self.hws_sensor.reading)), 2)
        s["hws_actual"] = round(self.sensor_pipe.out, 2)
        s["hwr"] = round(self.hwr_sensor.reading, 2)
        s["conv_temp"] = round(self.t_conv, 2)
        s["hwp_status"] = bool(getattr(self, "running", False))
        s["hws_hi_lim"] = not self.hl_latched
        s["stem_pos"] = round(self.act.stem, 2)
        s["steam_lbh"] = round(self.w_steam, 1)
        s["heat_mbh"] = round(self.q / 1000.0, 1)
        s["load_mbh"] = round(self.q_load / 1000.0, 1)
        s["shell_psig"] = round(psig(self.p_shell), 2)
        s["hw_gpm"] = round(self.gpm, 1)
        s["process_gain"] = round(self.gain, 2)
        s["steady_gain"] = round(self.steady_gain, 2)

    def page_spec(self) -> Dict[str, Any]:
        dead = self.valve.dead_pct
        return {
            "pv": {"label": "HWS", "units": "°F", "digits": 1},
            "true_label": "True HWS",
            "trip_text": "HIGH LIMIT TRIPPED",
            "panels": [
                {"id": "cHws", "title": "HW supply", "units": "°F", "height": 220, "minSpan": 20, "digits": 1,
                 "overlay": "pv", "trip": True, "series": [
                     {"key": "pv", "label": "HWS (sensor)", "color": "--series-1", "width": 2},
                     {"key": "sp", "label": "Setpoint", "color": "--text-secondary", "width": 1.5, "dash": [6, 4]},
                     {"key": "hwr", "label": "HWR", "color": "--series-3", "width": 1.5},
                     {"key": "true", "label": "True HWS", "color": "--series-7", "width": 1, "optional": True}]},
                {"id": "cValve", "title": "Steam valve", "units": "%", "height": 150, "fixedMin": 0, "fixedMax": 100,
                 "digits": 1, "ticks": True, "overlay": "out", "band": [0, dead] if dead > 0 else None,
                 "band_label": f"No steam below {dead:g} %", "series": [
                     {"key": "out", "label": "Valve command (PID output)", "color": "--series-2", "width": 2, "step": True},
                     {"key": "stem", "label": "Stem position", "color": "--series-3", "width": 2}]},
                {"id": "cHeat", "title": "Heat", "units": "MBH", "height": 120, "fixedMin": 0, "minSpan": 500,
                 "digits": 0, "series": [
                     {"key": "heat", "label": "Converter to water", "color": "--series-1", "width": 2},
                     {"key": "load", "label": "Building load", "color": "--text-secondary", "width": 1.5, "dash": [6, 4]}]},
            ],
            "tip": [["--series-1", "HWS", "pv", 1, " °F"], ["--text-secondary", "Setpoint", "sp", 1, " °F"],
                    ["--series-3", "HWR", "hwr", 1, " °F"], ["", "Converter water", "conv", 1, " °F"],
                    ["--series-2", "Command", "out", 1, " %"], ["--series-3", "Stem", "stem", 1, " %"],
                    ["--series-1", "Heat", "heat", 0, " MBH"], ["--text-secondary", "Load", "load", 0, " MBH"],
                    ["", "Steam", "steam", 0, " lb/h"], ["", "Shell", "shell", 2, " psig"],
                    ["", "Flow", "gpm", 0, " gpm"], ["", "Gain now", "gain", 1, " °F/%"],
                    ["", "Gain, steady", "sgain", 1, " °F/%"]],
            "scores": {"digits": 1, "iae_units": "°F·s", "peaks": [["Peak HWS", "peak_pv", 1, " °F"],
                                                                  ["Peak converter water", "peak_conv", 1, " °F"]]},
            "controls": "hw_converter",
        }

    def tiles(self) -> List[Dict[str, Any]]:
        s, sp = self.signals, self.loop()["setpoint"]
        sh = s["shell_psig"]
        return [
            {"label": "HW supply", "text": f"{s['hws']:.1f} °F"},
            {"label": "Setpoint", "text": "not written" if sp is None else f"{sp:.1f} °F"},
            {"label": "Valve command", "text": f"{float(self.inputs['stm_vlv_cmd']):.1f} %"},
            {"label": "Stem position", "text": f"{s['stem_pos']:.1f} %"},
            {"label": "Process gain now", "text": f"{s['process_gain']:.1f} °F/%"},
            {"label": "Shell pressure", "text": f"{sh:.1f} psig" if sh >= 0 else f"{-sh * 2.036:.1f} in. Hg vac"},
            {"label": "HW pump", "status": {"ok": bool(s["hwp_status"]), "good": "Running",
                                            "bad": "Not proven" if self.inputs["hwp_ss"] else "Off",
                                            "warn": not self.inputs["hwp_ss"]}},
            {"label": "High limit", "status": {"ok": bool(s["hws_hi_lim"]), "good": "Normal", "bad": "Tripped"}},
        ]

    def side_table(self) -> Dict[str, Any]:
        s, i = self.signals, self.info()
        return {"title": "Converter", "subtitle": "steam side and loop", "rows": [
            ["Steam supply", f"{i['steam_psig']:.1f} psig" + (f" (dip, {i['dip_left']:.0f} s left)" if i["dip_left"] else "")],
            ["Steam flow", f"{s['steam_lbh']:.0f} lb/h"],
            ["Heat to water", f"{s['heat_mbh']:.0f} MBH"],
            ["Building load", f"{s['load_mbh']:.0f} MBH ({self.p['load_pct']:.0f} %)"],
            ["Converter water", f"{s['conv_temp']:.1f} °F (high limit {self.p['hl_setpoint_f']:.0f} °F)"],
            ["HW return", f"{s['hwr']:.1f} °F"],
            ["HW flow", f"{s['hw_gpm']:.0f} gpm"],
            ["Gain now / steady", f"{s['process_gain']:.1f} / {s['steady_gain']:.1f} °F per 1 % "
                                  "(steady: once the return water comes back around)"],
            ["Valve", f"Cv {i['cv']:.0f} at full stroke; no steam below {i['dead_pct']:g} %"],
            ["Tube surface", "flooded (trap failed)" if i["trap"] < 0.95 else "normal"],
        ]}

    def info(self) -> Dict[str, Any]:
        """Converter facts for the page."""
        live = self.valve.dead_pct
        return {"cv": round(self.valve.cv, 1), "dead_pct": live, "ua_bldg": round(self.ua_bldg),
                "steam_psig": round(self.p1 - PSIA_ATM, 1), "hl_latched": self.hl_latched,
                "dip_left": round(max(0.0, self.dip_left), 0), "trap": round(self.trap, 2)}
