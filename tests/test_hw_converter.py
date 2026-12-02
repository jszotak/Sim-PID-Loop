"""Physics checks for scenario 2 (HW converter, oversized steam valve), no BACnet."""

from __future__ import annotations

from pathlib import Path

import pytest

from pidsim.mockpid import MockPid
from pidsim.physics.steam import ElectricActuator, SteamValve, psat, steam_flow, tsat
from pidsim.scenarios import load_scenario
from pidsim.scenarios.hw_converter import HwConverter

ROOT = Path(__file__).resolve().parents[1]
OVERSIZED = ROOT / "configs" / "scenarios" / "hw_converter_oversized.yaml"
RIGHT = ROOT / "configs" / "scenarios" / "hw_converter_right_sized.yaml"


def conv(**params):
    return HwConverter(dict(sensor_noise_f=0.0, **params), seed=1)


def cmd_for(sc, hws, load):
    lo, hi = 0.0, 100.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if sc.steady_hws(mid, load) < hws:
            lo = mid
        else:
            hi = mid
    return mid


def gain_at(sc, hws, load):
    c = cmd_for(sc, hws, load)
    return sc.steady_hws(c + 0.5, load) - sc.steady_hws(c - 0.5, load)


def closed_loop(sc, pid, minutes, sp=140.0, every=1.0):
    """Pump on at t = 0; PID enabled once the pump proves. Returns [(t, hws, cmd, stem)]."""
    sc.set_input("hwp_ss", True)
    out, t, nxt = [], 0.0, 0.0
    h = sc.STEP_S
    while t < minutes * 60:
        cmd = pid.step(h, sc.signals["hws"], sp, enabled=bool(sc.signals["hwp_status"]))
        sc.set_input("stm_vlv_cmd", cmd)
        sc.step(h)
        t += h
        if t >= nxt:
            nxt += every
            out.append((t, sc.signals["hws"], cmd, sc.signals["stem_pos"]))
    return out


# ----- components ---------------------------------------------------------------

def test_steam_table_and_valve():
    assert tsat(14.696) == pytest.approx(212.0, abs=0.1)
    assert tsat(29.696) == pytest.approx(250.0, abs=0.5)        # 15 psig
    assert psat(212.0) == pytest.approx(14.696, rel=1e-3)
    assert steam_flow(10, 30, 31) == 0.0
    assert steam_flow(10, 30, 5) == steam_flow(10, 30, 0.58 * 30)   # choked
    v = SteamValve(cv=100, dead_pct=18)
    assert v.cv_at(18) == 0.0 and v.cv_at(10) == 0.0
    assert v.cv_at(100) == 100 and v.cv_at(59) == pytest.approx(50)


def test_actuator_stroke_spring_and_backlash():
    a = ElectricActuator(stroke_s=75, spring_s=20)
    for _ in range(int(37.5 / 0.05)):
        a.step(0.05, 100)
    assert a.stem == pytest.approx(50, abs=0.2)                 # 75 s stroke
    for _ in range(int(10 / 0.05)):
        a.step(0.05, 100, powered=False)
    assert a.stem == pytest.approx(0, abs=0.2)                  # spring return, 20 s full stroke
    b = ElectricActuator(stroke_s=10, hysteresis_pct=4)
    for _ in range(400):
        b.step(0.05, 50)
    assert b.stem == pytest.approx(48, abs=0.3)                 # 4 % slack: the plug lags 2 % behind going up
    for _ in range(400):
        b.step(0.05, 47)
    assert b.stem == pytest.approx(48, abs=0.3)                 # reversing inside the slack: the plug doesn't move
    for _ in range(400):
        b.step(0.05, 44)
    assert b.stem == pytest.approx(46, abs=0.3)                 # slack taken up from above


# ----- steady state: the oversized valve --------------------------------------------

def test_no_steam_below_the_dead_band():
    sc = conv()
    assert sc.steady_hws(17.9, 50) == pytest.approx(sc.p["room_f"])
    sc.set_input("hwp_ss", True)
    sc.set_input("stm_vlv_cmd", 17.0)
    sc.step(120)
    assert sc.signals["stem_pos"] == pytest.approx(17.0, abs=0.3)   # the stem moved ...
    assert sc.signals["steam_lbh"] == 0.0 and sc.signals["heat_mbh"] == 0.0   # ... nothing passes


def test_calibrated_215_at_28_pct_half_load():
    sc = conv()
    assert sc.steady_hws(28.0, 50) == pytest.approx(215.0, abs=0.3)
    with pytest.raises(ValueError):
        conv(cal_hws_f=239.0)                  # beyond what the converter can do


def test_gain_very_high_and_falls_with_load():
    sc = conv()
    cmds = {load: cmd_for(sc, 140, load) for load in (25, 50, 100)}
    gains = {load: gain_at(sc, 140, load) for load in (25, 50, 100)}
    # the setpoint is held only a few % above the dead band at every load
    assert all(18.0 < c < 24.0 for c in cmds.values())
    assert cmds[25] < cmds[50] < cmds[100]
    assert gains[25] > gains[50] > gains[100] > 10.0
    assert gains[25] > 3 * gains[100]


def test_right_sized_valve_gain_much_lower():
    over = conv()
    right = load_scenario(RIGHT, seed=1, sensor_noise_f=0.0)
    assert right.valve.dead_pct == 0.0
    assert cmd_for(right, 140, 100) == pytest.approx(75.0, abs=0.5)
    assert gain_at(over, 140, 50) > 8 * gain_at(right, 140, 50)


# ----- closed loop -------------------------------------------------------------------

def test_normal_valve_tuning_slams_the_valve():
    """A tuning that suits a right-sized valve cycles the oversized one shut-to-open."""
    tr = closed_loop(conv(), MockPid(kp=5, ti_s=60, interval_s=1.0), 12)
    late = [x for x in tr if x[0] > 360]
    assert max(x[1] for x in late) - min(x[1] for x in late) > 20.0
    assert min(x[2] for x in late) == 0.0 and max(x[2] for x in late) == 100.0


def test_low_gain_tuning_holds_setpoint():
    tr = closed_loop(conv(), MockPid(kp=1, ti_s=60, interval_s=1.0), 12)
    late = [x for x in tr if x[0] > 360]
    assert max(abs(x[1] - 140.0) for x in late) < 2.0


def test_output_low_limit_keeps_the_valve_at_the_dead_band():
    tr = closed_loop(conv(), MockPid(kp=5, ti_s=60, out_min=17.0, interval_s=1.0), 8)
    late = [x for x in tr if x[0] > 120]
    assert min(x[2] for x in late) == 17.0
    assert min(x[3] for x in late) > 15.0          # the stem never goes back to the seat


# ----- safeties, faults, disturbances ---------------------------------------------------

def test_high_limit_trips_with_steam_and_no_flow():
    sc = conv(init_temp_f=140.0)
    sc.set_input("hwp_ss", True)
    sc.set_fault("no_flow", True)                   # pump status on, no water moving
    sc.set_input("stm_vlv_cmd", 30.0)
    sc.step(180)
    assert sc.signals["hwp_status"] is True
    assert sc.signals["hws_hi_lim"] is False        # tripped
    assert sc.signals["conv_temp"] > 200.0
    assert sc.signals["hws"] < sc.signals["conv_temp"] - 20.0   # the HWS well never saw it
    sc.step(30)
    assert sc.signals["stem_pos"] < 1.0             # spring return closed the valve
    with pytest.raises(ValueError):
        sc.apply_event("hl_reset", None)            # still hot


def test_high_limit_failed_lets_it_run_away():
    sc = conv(init_temp_f=190.0)
    sc.set_fault("hl_failed", True)
    sc.set_input("hwp_ss", True)
    sc.set_input("stm_vlv_cmd", 60.0)
    sc.step(300)
    assert sc.signals["hws_hi_lim"] is True
    assert sc.signals["conv_temp"] > 205.0


def test_pump_trip_drops_status_and_flow():
    sc = conv()
    sc.set_input("hwp_ss", True)
    sc.step(20)
    assert sc.signals["hw_gpm"] == pytest.approx(200.0)
    sc.set_fault("pump_trip", True)
    sc.step(10)
    assert sc.signals["hwp_status"] is False and sc.signals["hw_gpm"] == 0.0


def test_steam_dip_cuts_heat_then_recovers():
    sc = conv(init_temp_f=140.0)
    sc.set_input("hwp_ss", True)
    sc.set_input("stm_vlv_cmd", 21.0)
    sc.step(120)
    before = sc.signals["heat_mbh"]
    sc.apply_event("steam_dip", 3)
    sc.step(10)
    assert sc.signals["heat_mbh"] < 0.8 * before
    sc.step(sc.p["dip_s"])
    assert sc.info()["steam_psig"] == pytest.approx(15.0)


def test_sensor_failed_reads_its_value_and_load_action():
    sc = conv()
    sc.set_fault("sensor_failed", True, 250.0)
    sc.step(1)
    assert sc.signals["hws"] == 250.0
    sc.apply_event("set_load", 80)
    assert sc.p["load_pct"] == 80.0


def test_scenario_files_load():
    sc = load_scenario(OVERSIZED, seed=1)
    assert sc.TYPE == "hw_converter" and sc.title
    assert sc.inputs["hwp_ss"] is False
    assert sc.steady_hws(28.0, 50) == pytest.approx(215.0, abs=0.3)


def test_fast_gain_grows_once_the_return_comes_back():
    sc = conv(init_temp_f=120.0)
    sc.set_input("hwp_ss", True)
    sc.set_input("stm_vlv_cmd", 21.0)
    sc.step(30)
    assert 2.0 < sc.signals["process_gain"] < 8.0          # what the loop sees now
    assert sc.signals["steady_gain"] > 3 * sc.signals["process_gain"]   # after the loop time


def test_trend_columns():
    from pidsim.trend import Trend
    assert HwConverter.trend_fields()[:5] == ["t", "pv", "true", "sp", "out"]
    tr = Trend()
    sc = conv()
    sc.step(1)
    tr.record(sc)
    assert tr.csv_text().splitlines()[0].startswith("t,pv,true,sp,out,stem,hwr,conv")
