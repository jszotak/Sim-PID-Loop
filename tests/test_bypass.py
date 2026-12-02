"""Physics checks for scenario 4 (chiller minimum flow bypass), no BACnet."""

from __future__ import annotations

from pathlib import Path

import pytest

from pidsim.mockpid import MockPid
from pidsim.scenarios import load_scenario
from pidsim.scenarios.min_flow_bypass import MinFlowBypass

ROOT = Path(__file__).resolve().parents[1]
SCEN = ROOT / "configs" / "scenarios"


def plant(**params):
    return MinFlowBypass(dict(flow_noise_gpm=0.0, **params), seed=1)


def run(sc, pid, minutes, sp=315.0, events=None):
    """Plant enabled at t = 0; bypass PID on the flow meter. Returns [(t, flow, dp, speed, byp)]."""
    sc.set_input("plant_en", True)
    out, t, n = [], 0.0, 0
    h = sc.STEP_S
    events = dict(events or {})
    while t < minutes * 60:
        for at in [a for a in events if a <= t]:
            name, value = events.pop(at)
            sc.apply_event(name, value)
        sc.set_input("byp_cmd", pid.step(h, sc.signals["chw_flow"], sp, enabled=bool(sc.signals["chwp_status"])))
        sc.step(h)
        t += h
        n += 1
        if n % 10 == 0:
            s = sc.signals
            out.append((t, s["chw_flow_actual"], s["chw_dp"], s["chwp_spd"], s["byp_pos"]))
    return out


def span(tr, i, after):
    v = [x[i] for x in tr if x[0] > after]
    return max(v) - min(v)


# ----- hydraulics and the pump loop ---------------------------------------------------------

def test_hydraulics_balance_and_bypass_position():
    sc = plant(load_pct=10, bypass_cv=140)
    cc = sc._cc_target(12.0)
    s = sc.speed_for_dp(40.0, cc, 12.0)
    h = sc.hydraulics(s, 40.0, cc)
    assert h["qe"] == pytest.approx(h["qb"] + h["qbl"], rel=1e-3)
    assert h["rem"] == pytest.approx(12.0, abs=0.05)
    assert h["qbl"] == pytest.approx(120.0, rel=0.02)              # 10 % of 1,200 gpm
    assert h["qe"] == pytest.approx(315.0, rel=0.03)               # about 40 % open carries the rest


def test_opening_the_bypass_drops_dp_and_the_pump_answers():
    sc = plant(load_pct=10)
    sc.set_input("plant_en", True)
    sc.set_input("byp_cmd", 6.0)
    sc.step(240)
    dp0, spd0, q0 = sc.signals["chw_dp"], sc.signals["chwp_spd"], sc.signals["chw_flow_actual"]
    sc.set_input("byp_cmd", 16.0)
    sc.step(4)
    assert sc.signals["chw_dp"] < dp0 - 0.3                          # DP drops right away
    q_fast = sc.signals["chw_flow_actual"]
    sc.step(120)
    assert sc.signals["chwp_spd"] > spd0 + 1.0                       # the pump speeds up ...
    assert sc.signals["chw_dp"] == pytest.approx(dp0, abs=0.3)      # ... and puts the DP back
    assert sc.signals["chw_flow_actual"] > q_fast > q0              # chiller flow rises twice
    sc.set_input("byp_cmd", 6.0)
    sc.step(4)
    assert sc.signals["chw_dp"] > dp0 + 0.3                          # closing: DP rises


def test_pump_loop_holds_dp_at_each_preset():
    for preset in ("slow", "medium", "fast"):
        sc = plant(load_pct=40, pump_loop=preset)
        sc.set_input("plant_en", True)
        sc.step(300)
        assert sc.signals["chw_dp"] == pytest.approx(12.0, abs=0.4), preset


# ----- the trainee's loop ----------------------------------------------------------------------

def test_quick_symmetric_tuning_yoyos_with_the_pump():
    sc = MinFlowBypass(dict(load_pct=10, pump_loop="fast"), seed=1)     # with flow meter noise
    tr = run(sc, MockPid(kp=0.2, ti_s=10), 15)
    assert span(tr, 1, 660) > 200                                    # chiller flow swings
    assert span(tr, 2, 660) > 2.0                                    # DP swings
    assert span(tr, 3, 660) > 5.0                                    # pump speed swings


def test_fast_open_slow_close_settles():
    sc = MinFlowBypass(dict(load_pct=10, pump_loop="fast"), seed=1)
    tr = run(sc, MockPid(kp=0.2, ti_s=10, rate_up=5.0, rate_down=0.05), 15)
    late = [x for x in tr if x[0] > 660]
    assert min(x[1] for x in late) > 280                             # never below setpoint by much
    assert span(tr, 2, 660) < 1.0                                    # DP stays put


def test_sluggish_bypass_trips_the_chiller_on_an_ahu_shutdown():
    sc = plant(load_pct=30)
    run(sc, MockPid(kp=0.02, ti_s=60), 8, events={300: ("ahu_shutdown", None)})
    assert sc.trips == 1
    assert any("LOW FLOW" in e for e in sc.events)
    assert any("restarted" in e for e in sc.events)                 # back on its own after a minute
    quick = plant(load_pct=30)
    run(quick, MockPid(kp=0.05, ti_s=30, rate_up=5.0, rate_down=0.05), 8, events={300: ("ahu_shutdown", None)})
    assert quick.trips == 0


def test_low_flow_trip_and_restart_timing():
    sc = plant(load_pct=10)
    sc.set_input("plant_en", True)
    sc.set_input("byp_cmd", 30.0)
    sc.step(120)
    assert sc.signals["chlr_status"] is True
    sc.set_input("byp_cmd", 0.0)                                     # 120 gpm through the coils only
    sc.step(9 + 30)
    assert sc.signals["chlr_lowflow"] is False and sc.signals["chlr_status"] is False
    assert 0 < sc.signals["recycle_left"] <= 60
    sc.set_input("byp_cmd", 30.0)
    sc.step(65)
    assert sc.signals["chlr_status"] is True and sc.signals["chlr_lowflow"] is True


def test_chiller_starts_after_flow_is_proven():
    sc = plant(load_pct=10)
    sc.set_input("plant_en", True)
    sc.step(60)
    assert sc.signals["chlr_status"] is False                        # coils alone: 120 gpm, never proven
    sc.set_input("byp_cmd", 30.0)
    sc.step(25)
    assert sc.signals["chlr_status"] is False
    sc.step(30)
    assert sc.signals["chlr_status"] is True


def test_faults_and_actions():
    sc = plant(load_pct=40)
    sc.set_input("plant_en", True)
    sc.step(120)
    sc.set_fault("dp_failed", True)
    sc.step(60)
    assert sc.signals["chwp_spd"] > 95                                # pump loop sees 0 psi: runs up
    sc.set_fault("dp_failed", False)
    sc.set_fault("meter_failed", True)
    sc.step(5)
    assert sc.signals["chw_flow"] == 0.0 and sc.signals["chw_flow_actual"] > 300
    sc.set_fault("meter_failed", False)
    sc.set_fault("vfd_hand", True)
    sc.step(60)
    assert sc.signals["chwp_spd"] == pytest.approx(70.0, abs=0.5)
    sc.apply_event("load_ramp", "20/10")
    sc.step(12)
    assert sc.p["load_pct"] == 20.0
    sc.apply_event("ahu_shutdown", None)
    assert sc.p["load_pct"] == 0.0
    sc.apply_event("set_dp_sp", 10)
    assert sc.signals["dp_sp"] in (10.0, 12.0)


def test_loop_setpoint_reference_and_scenario_files():
    sc = plant()
    assert sc.loop()["setpoint"] == 315.0                            # until LOOP_SP is written
    sc.set_input("loop_sp", 290.0)
    assert sc.loop()["setpoint"] == 290.0
    for name in ("bypass_load_drop", "bypass_fast_pump", "bypass_slow_pump", "bypass_right_sized", "bypass_start_up"):
        s = load_scenario(SCEN / f"{name}.yaml", seed=1)
        assert s.TYPE == "min_flow_bypass" and s.inputs["plant_en"] is False
    assert load_scenario(SCEN / "bypass_right_sized.yaml", seed=1).p["bypass_cv"] == 140
