"""
Scenario 1: AHU supply fan start-up and duct static pressure control.

The trainee's controller runs the PID loop:
  PV      duct_static     0-5 in. w.c. transmitter, about 2/3 down the longest run
  output  sf_spd_cmd      0-100 % fan speed
  start   sf_ss           fan start/stop; the fan runs only while this is on

What happens physically:
1. Filling. The boxes start wide open because they are short of their
   airflow setpoints. Extra fan speed mostly buys more air, and static only
   rises as the square of the flow through open boxes: low process gain.
2. Transition. Boxes close to the fan, on short branches, reach their
   setpoints first and start closing; the far ones follow. The gain climbs
   box by box.
3. Throttling. Every box holds its airflow, so the flow is pinned and extra
   speed goes almost all into pressure: the gain is several times higher. The
   boxes keep closing for tens of seconds after the fan stops changing, so
   static creeps up after the output settles.

Discharge static above the high static setpoint trips the high static switch
(manual reset), which drops the drive's run permissive.

Each 50 ms step: drive -> solve discharge static so fan flow equals the flow
out through the boxes (plus the duct volume, if any, as an implicit
capacitance) -> settle the boxes -> box controllers move -> transmitter.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict, List, Optional

from ..models.base import FaultDef, ParamInfo, SignalDef
from ..physics import Drive, Fan, PressureTransmitter, TrunkWithTaps, VavBox
from ..schedule import load_boxes
from .base import Scenario

P_ATM_IN = 407.0          # atmospheric pressure, in. w.c.
GAMMA = 1.4               # fast (adiabatic) compression of the duct air

DEFAULT_SCHEDULE = Path(__file__).resolve().parents[2] / "configs" / "vav_schedule.csv"


class AhuStartupStatic(Scenario):
    TYPE = "ahu_startup_static"
    DESCRIPTION = "AHU supply fan start-up and duct static pressure control"
    PV = "duct_static"
    OUTPUT = "sf_spd_cmd"
    SETPOINT_INPUT = "loop_sp"
    PV_UNITS = "in."
    SCORE_BAND_MIN = 0.05
    TRUE_SIGNAL = "duct_static_actual"
    TREND_FIELDS = [("speed", "sf_speed"), ("cfm", "sf_cfm"), ("demand", "vav_demand_cfm"),
                    ("discharge", "discharge_static"), ("satisfied", "boxes_satisfied"), ("gain", "process_gain"),
                    ("hs_ok", "hi_static"), ("running", "sf_status")]
    TRIP_FIELD = "hs_ok"
    PEAKS = [("discharge", "peak_discharge")]

    DEFAULTS: Dict[str, Any] = {
        # fan and unit
        "design_cfm": 20000.0,
        "design_tsp": 4.5,
        "shutoff_in": 6.0,
        "internal_loss_in": 2.0,
        # drive
        "accel_s": 30.0,
        "decel_s": 30.0,
        "min_speed_pct": 20.0,
        # duct
        "loss_to_sensor_in": 1.0,
        "sensor_position": 0.67,
        "duct_volume_ft3": 2500.0,
        "duct_leak_cfm": 3000.0,          # leak at 1 in. when the duct_leak fault is on
        # transmitter
        "sensor_range_in": 5.0,
        "sensor_damping_s": 1.0,
        "sensor_tube_lag_s": 0.3,
        "sensor_noise_in": 0.015,
        # safeties
        "hs_setpoint_in": 3.5,
        # VAV boxes
        "vav_schedule": "",               # CSV path; blank = configs/vav_schedule.csv
        "demand_pct": 75.0,               # airflow demand, % of each box's maximum
        "box_stroke_s": 0.0,              # 0 = per box from the schedule
        "box_deadband_pct": 5.0,
        "boxes_start_open": True,         # occupied start-up: boxes are open, short of airflow
    }
    PARAM_INFO = {
        "demand_pct": ParamInfo("", "VAV airflow demand", "Conditions", "%", minimum=0, maximum=100),
        "accel_s": ParamInfo("", "Drive accel time (0-100 %)", "Drive", "s", minimum=1, maximum=600),
        "decel_s": ParamInfo("", "Drive decel time (100-0 %)", "Drive", "s", minimum=1, maximum=600),
        "min_speed_pct": ParamInfo("", "Drive minimum speed", "Drive", "%", minimum=0, maximum=60),
        "sensor_damping_s": ParamInfo("", "Transmitter damping", "Transmitter", "s", minimum=0, maximum=10),
        "sensor_noise_in": ParamInfo("", "Duct turbulence noise", "Transmitter", "in.", minimum=0, maximum=0.2),
        "duct_volume_ft3": ParamInfo("", "Duct volume (fill lag)", "Duct", "ft3", minimum=0, maximum=500000),
        "hs_setpoint_in": ParamInfo("", "High static switch setpoint", "Safeties", "in.", minimum=1, maximum=6),
        "box_deadband_pct": ParamInfo("", "VAV airflow deadband", "VAV boxes", "%", minimum=0, maximum=25),
    }
    CONDITIONS = ["demand_pct"]

    INPUTS = [
        SignalDef("sf_spd_cmd", "analog", "percent", "Supply fan speed command (loop output)", 0.0),
        SignalDef("sf_ss", "binary", "", "Supply fan start/stop", False),
        SignalDef("loop_sp", "analog", "inchesOfWater", "Loop setpoint written by the controller (-1 = none)", -1.0),
    ]
    SIGNALS = [
        SignalDef("duct_static", "analog", "inchesOfWater", "Duct static pressure transmitter (0-5 in.)", 0.0),
        SignalDef("duct_static_actual", "analog", "inchesOfWater", "True duct static at the sensor", 0.0),
        SignalDef("discharge_static", "analog", "inchesOfWater", "Fan discharge static", 0.0),
        SignalDef("sf_status", "binary", "", "Supply fan status (current switch)", False),
        SignalDef("hi_static", "binary", "", "High static switch (closed = normal)", True),
        SignalDef("sf_speed", "analog", "percent", "Actual fan speed, % of max", 0.0),
        SignalDef("sf_cfm", "analog", "cubicFeetPerMinute", "Supply airflow", 0.0),
        SignalDef("vav_demand_cfm", "analog", "cubicFeetPerMinute", "Sum of the VAV airflow setpoints", 0.0),
        SignalDef("boxes_satisfied", "analog", "noUnits", "VAV boxes at their airflow setpoint", 0.0),
        SignalDef("boxes_starved", "analog", "noUnits", "VAV boxes wide open and short of air", 0.0),
        SignalDef("process_gain", "analog", "noUnits",
                  "Static change per 1 % of speed command right now, boxes held (in./%)", 0.0),
    ]
    FAULTS = [
        FaultDef("static_tube_off", "Static pressure tube off (reads 0)", "Transmitter"),
        FaultDef("duct_leak", "Duct leak near the fan", "Duct"),
        FaultDef("hs_failed", "High static switch failed (never trips)", "Safeties"),
        FaultDef("box_stuck", "VAV box damper stuck (value = box number, position from the param)", "VAV boxes",
                 kind="number", default=1.0),
        FaultDef("fire_damper", "Fire damper closed in a box branch (value = box number)", "VAV boxes",
                 kind="number", default=1.0),
        FaultDef("box_hunting", "VAV box flow loop hunting (value = box number)", "VAV boxes",
                 kind="number", default=1.0),
    ]
    ACTIONS = ["hs_reset", "set_demand", "boxes_to_min", "box_sp"]

    def __init__(self, params: Optional[Dict[str, Any]] = None, seed: Optional[int] = None,
                 timeline: Optional[List[Dict[str, Any]]] = None, boxes: Optional[List[VavBox]] = None):
        self._given_boxes = boxes
        self._seed = seed
        super().__init__(params, seed, timeline)

    # ----- build / reset ------------------------------------------------------

    def _load_boxes(self) -> List[VavBox]:
        if self._given_boxes is not None:
            return [VavBox(**{k: v for k, v in b.__dict__.items() if k in VavBox.__dataclass_fields__
                              and VavBox.__dataclass_fields__[k].init}) for b in self._given_boxes]
        path = self.p["vav_schedule"] or DEFAULT_SCHEDULE
        return load_boxes(path)

    def reset(self) -> None:
        p = self.p
        self._carry = 0.0
        self.fan = Fan(p["design_cfm"], p["design_tsp"], p["shutoff_in"], p["internal_loss_in"])
        self.drive = Drive(accel_s=p["accel_s"], decel_s=p["decel_s"], min_speed_pct=p["min_speed_pct"])
        self.boxes = self._load_boxes()
        for b in self.boxes:
            if p["box_stroke_s"] > 0:
                b.stroke_s = p["box_stroke_s"]
            b.deadband_pct = p["box_deadband_pct"]
            b.reset(1.0 if p["boxes_start_open"] else 0.0)
        self.duct = TrunkWithTaps(self.boxes, p["loss_to_sensor_in"], p["sensor_position"])
        self.sensor = PressureTransmitter(p["sensor_range_in"], p["sensor_damping_s"], p["sensor_tube_lag_s"],
                                          p["sensor_noise_in"], seed=self._seed)
        self.p_dis = 0.0
        self.q = 0.0
        self.p_sensor = 0.0
        self.hs_latched = False
        self.gain = 0.0
        self._gain_timer = 0.0
        self._boxes_to_min = False
        self._first_satisfied = set()
        self._apply_demand()

    def _apply_demand(self) -> None:
        for b in self.boxes:
            b.set_demand(0.0 if self._boxes_to_min else self.p["demand_pct"])

    def _clear_box_setpoints(self) -> None:
        """A batch change (demand %, boxes to minimum / back) takes every box back from a hand setpoint."""
        manual = [b.tag for b in self.boxes if b.sp_override is not None]
        for b in self.boxes:
            b.sp_override = None
        if manual:
            self.log(f"hand setpoints cleared: {', '.join(manual)}")

    def find_box(self, ref: Any) -> VavBox:
        """A box by tag ('VAV-3') or number (3)."""
        text = str(ref).strip()
        for b in self.boxes:
            if b.tag.lower() == text.lower():
                return b
        if text.isdigit():
            n = int(text)
            tagged = [b for b in self.boxes if b.tag.endswith(f"-{n}")]
            if tagged:
                return tagged[0]
            if 1 <= n <= len(self.boxes):
                return self.boxes[n - 1]
        raise ValueError(f"no VAV box {ref!r}")

    def set_box_sp(self, ref: Any, cfm: Optional[float]) -> None:
        """Set one box's airflow setpoint by hand (0 to its max cfm), or None to follow the demand again."""
        b = self.find_box(ref)
        if cfm is None:
            b.sp_override = None
            self._apply_demand()
            self.log(f"{b.tag} airflow setpoint back to demand ({b.flow_sp:.0f} cfm)")
            return
        cfm = float(cfm)
        if not 0.0 <= cfm <= b.box_max_cfm:
            raise ValueError(f"{b.tag}: airflow setpoint must be 0-{b.box_max_cfm:.0f} cfm")
        b.sp_override = cfm
        self._apply_demand()
        self.log(f"{b.tag} airflow setpoint {cfm:.0f} cfm (by hand)")

    def set_param(self, name: str, value: Any) -> None:
        super().set_param(name, value)
        p = self.p
        self.drive.accel_s, self.drive.decel_s, self.drive.min_speed_pct = p["accel_s"], p["decel_s"], p["min_speed_pct"]
        self.sensor.damping_s, self.sensor.noise_in = p["sensor_damping_s"], p["sensor_noise_in"]
        for b in self.boxes:
            b.deadband_pct = p["box_deadband_pct"]
        self._apply_demand()

    # ----- actions --------------------------------------------------------------

    def action(self, name: str, value: Any = None) -> None:
        if name == "hs_reset":
            if self.p_dis > self.p["hs_setpoint_in"] - 0.2:
                raise ValueError("duct pressure is still above the high static setting")
            self.hs_latched = False
            self.log("high static switch reset")
        elif name == "set_demand":
            self._clear_box_setpoints()
            self.set_param("demand_pct", float(value))
            self.log(f"VAV demand {float(value):.0f} %")
        elif name == "boxes_to_min":
            self._boxes_to_min = bool(value) if value is not None else True
            self._clear_box_setpoints()
            self._apply_demand()
            self.log("VAV boxes to minimum" if self._boxes_to_min else "VAV boxes back to demand")
        elif name == "box_sp":
            # {"box": "VAV-3", "cfm": 1200} from the page; "VAV-3=1200" or "VAV-3=demand" in a timeline
            if isinstance(value, dict):
                ref, cfm = value.get("box"), value.get("cfm")
            else:
                ref, _, cfm = str(value).partition("=")
            if cfm in (None, "", "demand", "auto"):
                cfm = None
            self.set_box_sp(ref, cfm)
        else:
            raise KeyError(f"{self.TYPE}: no action named {name!r}")

    def _box_fault(self, name: str) -> Optional[VavBox]:
        if not self.fault(name):
            return None
        n = int(round(self.fault_value(name) or 1))
        tagged = [b for b in self.boxes if b.tag.endswith(f"-{n}")]
        return tagged[0] if tagged else (self.boxes[n - 1] if 1 <= n <= len(self.boxes) else None)

    def _apply_faults(self) -> None:
        stuck, fire, hunt = self._box_fault("box_stuck"), self._box_fault("fire_damper"), self._box_fault("box_hunting")
        for b in self.boxes:
            if b is stuck and b.stuck_at is None:
                b.stuck_at = b.pos            # sticks where it is
            elif b is not stuck:
                b.stuck_at = None
            b.branch_closed = b is fire
            b.loop_gain = 6.0 if b is hunt else 1.0
            if b is hunt:
                b.deadband_pct = 0.0
            else:
                b.deadband_pct = self.p["box_deadband_pct"]
        self.duct.leak_cfm_at_1in = self.p["duct_leak_cfm"] if self.fault("duct_leak") else 0.0
        self.sensor.tube_off = self.fault("static_tube_off")

    # ----- physics ----------------------------------------------------------------

    def _capacitance_cfm(self, h: float) -> float:
        """Duct volume as cfm per in. of pressure change over this step."""
        c_ft3_per_in = self.p["duct_volume_ft3"] / (GAMMA * P_ATM_IN)
        return 60.0 * c_ft3_per_in / h

    def _solve_discharge(self, speed: float, h: float) -> float:
        """Discharge static where fan flow = flow out of the duct + flow into the duct volume."""
        c = self._capacitance_cfm(h)
        p_old = self.p_dis

        def f(P: float) -> float:
            return self.fan.flow(speed, P) - self.duct.outflow(P) - c * (P - p_old)

        top = max(self.fan.max_discharge(speed), p_old)
        if top <= 1e-6 or f(0.0) <= 0.0:
            # nothing pushing: the duct volume bleeds down through the boxes
            return max(0.0, p_old - self.duct.outflow(p_old) / c) if c > 0 else 0.0
        if f(top) >= 0.0:
            return top
        # bracket near the last answer first (it moves little in 50 ms), then bisect to 0.0005 in.
        lo, hi = 0.0, top
        w = 0.05
        while w < top:
            a, b = max(0.0, p_old - w), min(top, p_old + w)
            fa, fb = f(a), f(b)
            if fa > 0.0 >= fb:
                lo, hi = a, b
                break
            if fa <= 0.0:
                hi = a
            if fb > 0.0:
                lo = b
            w *= 4.0
        while hi - lo > 0.0005:
            mid = 0.5 * (lo + hi)
            if f(mid) > 0.0:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)

    def _process_gain(self, speed: float) -> float:
        """d(sensor static)/d(speed %) with the boxes held where they are (steady state)."""
        if not self.drive.running or speed < 0.05:
            return 0.0
        saved = (self.p_dis, list(self.duct._q_box))
        vol, self.p["duct_volume_ft3"] = self.p["duct_volume_ft3"], 0.0
        try:
            vals = []
            for s in (speed, speed + 0.01):
                self.p_dis = 0.0
                P = self._solve_discharge(s, 1.0)
                self.duct._solve(P)
                vals.append(self.duct._pressures(P, self.duct._q_box)[self.duct.sensor_position])
            # per 1 % of the speed command (the loop output): command = speed above the minimum,
            # and below the minimum the command does nothing
            if float(self.inputs["sf_spd_cmd"]) < self.p["min_speed_pct"]:
                return 0.0
            return vals[1] - vals[0]
        finally:
            self.p["duct_volume_ft3"] = vol
            self.p_dis, self.duct._q_box = saved[0], saved[1]

    def _step(self, h: float) -> None:
        self._apply_faults()
        speed = self.drive.step(h, bool(self.inputs["sf_ss"]), float(self.inputs["sf_spd_cmd"]),
                                permissive=not self.hs_latched)
        self.p_dis = self._solve_discharge(speed, h)
        self.duct.commit(self.p_dis)
        self.q = sum(b.q for b in self.boxes) + self.duct.leak(self.p_dis)
        for b in self.boxes:
            b.control(h)
            if b.tag not in self._first_satisfied and b.q > 0 and b.satisfied:
                self._first_satisfied.add(b.tag)
                self.log(f"{b.tag} reached its airflow setpoint and starts to throttle "
                         f"(tap {b.p_tap:.2f} in., branch loss {b.branch_loss_in:.2f} in.)")
        self.p_sensor = self.duct.static_at(self.duct.sensor_position)
        self.sensor.step(h, self.p_sensor, self.q / self.p["design_cfm"])
        if not self.fault("hs_failed") and self.p_dis > self.p["hs_setpoint_in"] and not self.hs_latched:
            self.hs_latched = True
            self.log(f"HIGH STATIC TRIP at {self.p_dis:.2f} in. discharge")
        self._gain_timer -= h
        if self._gain_timer <= 0.0:
            self._gain_timer = 1.0
            self.gain = self._process_gain(speed)

    def _publish(self) -> None:
        s = self.signals
        s["duct_static"] = round(self.sensor.reading, 3)
        s["duct_static_actual"] = round(self.p_sensor, 3)
        s["discharge_static"] = round(self.p_dis, 3)
        s["sf_status"] = bool(self.drive.running and self.drive.speed > 0.05)
        s["hi_static"] = not self.hs_latched
        s["sf_speed"] = round(self.drive.speed * 100.0, 2)
        s["sf_cfm"] = round(self.q, 0)
        s["vav_demand_cfm"] = round(sum(b.flow_sp for b in self.boxes), 0)
        s["boxes_satisfied"] = sum(1 for b in self.boxes if b.satisfied and b.q > 0)
        s["boxes_starved"] = sum(1 for b in self.boxes if b.starved)
        s["process_gain"] = round(self.gain, 4)

    def page_spec(self) -> Dict[str, Any]:
        return {
            "pv": {"label": "Static", "units": "in.", "digits": 2},
            "true_label": "True static",
            "trip_text": "HIGH STATIC TRIPPED",
            "panels": [
                {"id": "cStatic", "title": "Duct static", "units": "in. w.c.", "height": 220, "fixedMin": 0,
                 "minSpan": 0.5, "digits": 2, "overlay": "pv", "trip": True, "series": [
                     {"key": "pv", "label": "Static (transmitter)", "color": "--series-1", "width": 2},
                     {"key": "sp", "label": "Setpoint", "color": "--text-secondary", "width": 1.5, "dash": [6, 4]},
                     {"key": "true", "label": "True static", "color": "--series-3", "width": 1, "optional": True}]},
                {"id": "cFan", "title": "Fan", "units": "%", "height": 150, "fixedMin": 0, "fixedMax": 100,
                 "digits": 1, "ticks": True, "overlay": "out", "series": [
                     {"key": "out", "label": "Speed command (PID output)", "color": "--series-2", "width": 2, "step": True},
                     {"key": "speed", "label": "Actual speed", "color": "--series-3", "width": 2}]},
                {"id": "cFlow", "title": "Airflow", "units": "cfm", "height": 120, "fixedMin": 0, "minSpan": 2000,
                 "digits": 0, "series": [
                     {"key": "cfm", "label": "Supply airflow", "color": "--series-1", "width": 2},
                     {"key": "demand", "label": "VAV demand", "color": "--text-secondary", "width": 1.5, "dash": [6, 4]}]},
            ],
            "tip": [["--series-1", "Static", "pv", 3, " in."], ["--text-secondary", "Setpoint", "sp", 2, " in."],
                    ["--series-3", "True static", "true", 3, " in."], ["--series-2", "Command", "out", 1, " %"],
                    ["--series-3", "Actual speed", "speed", 1, " %"], ["--series-1", "Airflow", "cfm", 0, " cfm"],
                    ["--text-secondary", "Demand", "demand", 0, " cfm"], ["", "Discharge", "discharge", 2, " in."],
                    ["", "Boxes satisfied", "satisfied", 0, ""], ["", "Gain", "gain", 4, " in./%"]],
            "scores": {"digits": 2, "iae_units": "in.·s", "peaks": [["Peak static", "peak_pv", 2, " in."],
                                                                    ["Peak discharge", "peak_discharge", 2, " in."]]},
            "controls": "ahu_startup_static",
        }

    def tiles(self) -> List[Dict[str, Any]]:
        s, sp = self.signals, self.loop()["setpoint"]
        return [
            {"label": "Duct static", "text": f"{s['duct_static']:.2f} in."},
            {"label": "Setpoint", "text": "not written" if sp is None else f"{sp:.2f} in."},
            {"label": "Speed command", "text": f"{float(self.inputs['sf_spd_cmd']):.1f} %"},
            {"label": "Actual speed", "text": f"{s['sf_speed']:.1f} %"},
            {"label": "Process gain now", "text": f"{s['process_gain']:.3f} in./%"},
            {"label": "Boxes satisfied", "text": f"{s['boxes_satisfied']} / {len(self.boxes)}"},
            {"label": "Fan", "status": {"ok": bool(s["sf_status"]), "good": "Running",
                                        "bad": "Not proven" if self.inputs["sf_ss"] else "Off",
                                        "warn": not self.inputs["sf_ss"]}},
            {"label": "High static switch", "status": {"ok": bool(s["hi_static"]), "good": "Normal", "bad": "Tripped"}},
        ]

    def box_table(self) -> List[Dict[str, Any]]:
        """Per-box state for the page's box strip (ordered as in the duct)."""
        return [{"tag": b.tag, "pos": round(b.pos * 100, 1), "cfm": round(b.q, 0), "sp": round(b.flow_sp, 0),
                 "inlet": round(b.p_inlet, 3), "tap": round(b.p_tap, 3), "satisfied": b.satisfied,
                 "manual_sp": b.sp_override is not None, "max_cfm": b.box_max_cfm, "min_cfm": b.box_min_cfm,
                 "starved": b.starved, "trunk_position": b.trunk_position, "branch_loss_in": b.branch_loss_in}
                for b in self.boxes]
