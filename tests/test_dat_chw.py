"""Physics checks for scenario 6 (DAT on a chilled water valve, wet coil), no BACnet."""

from __future__ import annotations

from pathlib import Path

import pytest

from pidsim.mockpid import MockPid
from pidsim.scenarios import load_scenario
from pidsim.scenarios.dat_chw_valve import DatChwValve, eq_pct

ROOT = Path(__file__).resolve().parents[1]
SCEN = ROOT / "configs" / "scenarios"


def ahu(**params):
    return DatChwValve(dict(sensor_noise_f=0.0, **params), seed=1)


def pos_for(sc, dat, cfm, dp=60.0):
    lo, hi = 0.0, 100.0
    for _ in range(30):
        m = 0.5 * (lo + hi)
        if sc.steady(sc.valve_gpm(m), cfm, 78.0, dp, 44.0)[0] > dat:
            lo = m
        else:
            hi = m
    return m


def gain_at(sc, cfm, dp=60.0):
    m = pos_for(sc, 55.0, cfm, dp)
    f = lambda x: sc.steady(sc.valve_gpm(x), cfm, 78.0, dp, 44.0)[0]   # noqa: E731
    return f(m - 0.5) - f(m + 0.5)


def closed_loop(sc, pid, minutes, sp=55.0):
    sc.set_input("sf_ss", True)
    out, t, n = [], 0.0, 0
    h = sc.STEP_S
    while t < minutes * 60:
        cmd = pid.step(h, sc.signals["dat"], sp, enabled=bool(sc.signals["sf_status"]))
        sc.set_input("chw_cmd", cmd)
        sc.step(h)
        t += h
        n += 1
        if n % 20 == 0:
            out.append((t, sc.signals["dat_actual"], cmd))
    return out


def overshoot(tr, sp=55.0):
    start = tr[0][1]
    return (sp - min(x[1] for x in tr)) / (start - sp) * 100.0


def late_range(tr, after):
    v = [x[1] for x in tr if x[0] > after]
    return max(v) - min(v)


# ----- valve and coil ------------------------------------------------------------------

def test_valve_characteristic():
    assert eq_pct(0.0, 50, 0.5) == 0.0
    assert eq_pct(1.0, 50, 0.5) == pytest.approx(1.0)
    xs = [eq_pct(p / 100, 50, 0.5) for p in range(0, 101, 5)]
    assert all(b > a for a, b in zip(xs, xs[1:]))
    assert eq_pct(0.01, 50, 0.5) < 0.01                               # no jump off the seat


def test_design_point_and_wet_coil():
    sc = ahu()
    assert sc.valve_gpm(75.0) == pytest.approx(50.0, rel=1e-3)
    dat, chwr, total, sens = sc.steady(50.0, 10000, 78.0, 60.0, 44.0)
    assert dat == pytest.approx(55.0, abs=0.05)
    assert total > 1.3 * sens                                         # humid day: latent load on top
    dry = sc.steady(50.0, 10000, 78.0, 45.0, 44.0)
    assert dry[2] == pytest.approx(dry[3], rel=0.02)                  # dry entering air: sensible only
    assert pos_for(sc, 55, 10000, dp=60) > pos_for(sc, 55, 10000, dp=45) + 10   # humid needs more valve


def test_gain_and_dead_time_grow_at_low_load():
    sc = ahu()
    assert gain_at(sc, 4000) > 1.5 * gain_at(sc, 10000)
    assert gain_at(sc, 4000, dp=45) > 2.5 * gain_at(sc, 10000, dp=45)   # dry coil: more so
    vol = sc.p["coil_gal"] + sc.p["coil_metal_btu_f"] / 8.33
    t_design = vol / sc.valve_gpm(pos_for(sc, 55, 10000))
    t_low = vol / sc.valve_gpm(pos_for(sc, 55, 4000))
    assert t_low > 4 * t_design


def _time_to_63pct(cfm):
    """Hold the valve at the 55 F position, step it +5 %, time until DAT has made 63 % of its final change."""
    sc = ahu(sa_cfm=cfm)
    sc.set_input("sf_ss", True)
    pos = pos_for(sc, 55, cfm)
    sc.set_input("chw_cmd", pos)
    sc.step(1800)
    d0 = sc.signals["dat_actual"]
    final = sc.steady(sc.valve_gpm(pos + 5), cfm, 78.0, 60.0, 44.0)[0]
    target = d0 - 0.63 * (d0 - final)
    sc.set_input("chw_cmd", pos + 5)
    t = 0.0
    while sc.signals["dat_actual"] > target and t < 1800:
        sc.step(1.0)
        t += 1.0
    return t


def test_valve_step_takes_much_longer_to_show_at_low_load():
    assert _time_to_63pct(4000) > 2.5 * _time_to_63pct(10000)


# ----- closed loop (direct acting) ----------------------------------------------------------

def test_design_tuning_holds_at_design_and_overshoots_at_low_load():
    pid = lambda: MockPid(kp=20, ti_s=60, reverse=False)          # noqa: E731
    design = closed_loop(ahu(sa_cfm=10000), pid(), 20)
    low = closed_loop(ahu(sa_cfm=4000), pid(), 20)
    assert late_range(design, 900) < 0.6
    assert overshoot(low) > 2 * overshoot(design)


def test_aggressive_tuning_cycles_and_slams_the_valve_at_low_load():
    tr = closed_loop(ahu(sa_cfm=4000), MockPid(kp=40, ti_s=30, reverse=False), 25)
    assert late_range(tr, 900) > 3.0
    assert min(x[2] for x in tr if x[0] > 900) == 0.0


def test_derivative_helps_at_low_load():
    pi = closed_loop(ahu(sa_cfm=4000), MockPid(kp=10, ti_s=120, reverse=False), 20)
    pid = closed_loop(ahu(sa_cfm=4000), MockPid(kp=10, ti_s=120, td_s=20, reverse=False), 20)
    assert overshoot(pid) < 0.5 * overshoot(pi)


# ----- disturbances, faults --------------------------------------------------------------------

def test_chws_upset_and_recovery():
    sc = ahu()
    pid = MockPid(kp=10, ti_s=120, reverse=False)
    closed_loop(sc, pid, 12)
    sc.apply_event("set_chws", 50)
    tr = closed_loop(sc, pid, 10)
    assert max(x[1] for x in tr) > 56.0                               # warmer water: DAT rises ...
    assert sc.signals["vlv_pos"] > 95                                 # ... and the valve runs out of room
    sc.apply_event("set_chws", 44)
    tr = closed_loop(sc, pid, 12)
    assert tr[-1][1] == pytest.approx(55.0, abs=0.5)                 # back once the water is cold again


def test_faults_and_fan_off():
    sc = ahu()
    sc.set_input("sf_ss", True)
    sc.set_input("chw_cmd", 75)
    sc.step(600)
    assert sc.signals["dat_actual"] == pytest.approx(55.0, abs=0.5)
    sc.set_fault("coil_fouled", True)
    sc.step(300)
    assert sc.signals["dat_actual"] > 56.0
    sc.set_fault("coil_fouled", False)
    sc.set_fault("chw_lost", True)
    sc.step(5)
    assert sc.signals["chw_gpm"] == 0.0
    sc.set_fault("chw_lost", False)
    sc.set_fault("actuator_failed", True)
    sc.step(25)
    assert sc.signals["vlv_pos"] < 1.0
    sc.set_fault("dat_failed", True, 0.0)
    sc.step(1)
    assert sc.signals["dat"] == 0.0
    sc.set_input("sf_ss", False)
    sc.step(60)
    assert sc.signals["sf_status"] is False and sc.signals["coil_mbh"] == 0.0


def test_actions_and_scenario_files():
    sc = ahu()
    sc.apply_event("airflow_ramp", "4000/60")
    sc.step(61)
    assert sc.p["sa_cfm"] == 4000.0
    sc.apply_event("set_mat", 82)
    sc.apply_event("set_dp", 6)
    assert sc.valve_gpm(100) == pytest.approx(sc.qmax * (6 / 12) ** 0.5, rel=1e-3)
    assert sc.loop()["setpoint"] == 55.0
    for name in ("dat_design_load", "dat_low_load", "dat_airflow_turndown", "dat_chws_upset"):
        s = load_scenario(SCEN / f"{name}.yaml", seed=1)
        assert s.TYPE == "dat_chw_valve" and s.inputs["sf_ss"] is False
