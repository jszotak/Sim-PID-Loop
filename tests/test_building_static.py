"""Physics checks for scenario 5 (building static pressure on the relief fan), no BACnet."""

from __future__ import annotations

import statistics
from pathlib import Path

import pytest

from pidsim.mockpid import MockPid
from pidsim.scenarios import load_scenario
from pidsim.scenarios.building_static import BuildingStatic

ROOT = Path(__file__).resolve().parents[1]
SCEN = ROOT / "configs" / "scenarios"


def bldg(**params):
    return BuildingStatic(dict(params), seed=1)


def speed_for(sc, p_target):
    lo, hi = 0.0, 1.0
    for _ in range(40):
        m = 0.5 * (lo + hi)
        if sc.steady_p(m) > p_target:
            lo = m
        else:
            hi = m
    return m


def gain_at(sc, p_target):
    s = speed_for(sc, p_target)
    return abs(sc.steady_p(s + 0.005) - sc.steady_p(s - 0.005))


def run(sc, pid, minutes, sp=0.05, events=None):
    """Relief fan started at t = 0; direct-acting PID. Returns [(t, reading, true, speed, cmd)]."""
    sc.set_input("rlf_ss", True)
    events = dict(events or {})
    out, t, n = [], 0.0, 0
    h = sc.STEP_S
    while t < minutes * 60:
        for at in [a for a in events if a <= t]:
            name, value = events.pop(at)
            sc.apply_event(name, value)
        cmd = pid.step(h, sc.signals["bldg_static"], sp, enabled=bool(sc.signals["rlf_status"]))
        sc.set_input("rlf_spd_cmd", cmd)
        sc.step(h)
        t += h
        n += 1
        if n % 4 == 0:
            s = sc.signals
            out.append((t, s["bldg_static"], s["bldg_static_actual"], s["rlf_speed"], cmd))
    return out


def travel_per_min(tr, after):
    pts = [x[4] for x in tr if x[0] > after]
    minutes = (tr[-1][0] - after) / 60.0
    return sum(abs(b - a) for a, b in zip(pts, pts[1:])) / minutes


# ----- air balance ------------------------------------------------------------------------

def test_pressure_with_the_relief_fan_off():
    assert bldg(econ_pct=20).steady_p(0.0, running=False) == pytest.approx(0.009, abs=0.002)   # can't reach 0.05
    assert bldg(econ_pct=100).steady_p(0.0, running=False) == pytest.approx(0.255, abs=0.01)
    assert bldg(econ_pct=100, leak_c=7300).steady_p(0.0, running=False) > 1.0


def test_relief_needed_and_gain():
    leaky, tight = bldg(econ_pct=100), bldg(econ_pct=100, leak_c=7300)
    s = speed_for(leaky, 0.05)
    assert 0.6 < s < 0.85
    assert leaky.relief(0.05, s) == pytest.approx(10000 - 1000 - 21850 * 0.05 ** 0.65, rel=0.02)
    g_leaky, g_tight = gain_at(leaky, 0.05), gain_at(tight, 0.05)
    assert 0.001 < g_leaky < 0.003                                    # about 0.002 in. per 1 %
    assert g_tight > 1.8 * g_leaky


def test_relief_fan_moves_nothing_below_its_threshold():
    sc = bldg()
    assert sc.relief(0.05, 0.20) == 0.0                               # minimum speed: backdraft stays shut
    assert sc.relief(0.05, 0.40) > 1000


def test_transmitter_range_and_wind_noise():
    sc = bldg(econ_pct=100, wind_in=0.0)
    sc.step(60)
    assert sc.signals["bldg_static_actual"] > 0.25
    assert sc.signals["bldg_static"] == pytest.approx(0.25)            # clips at the +0.25 in. range
    calm = bldg(econ_pct=50, wind_in=0.0, damping_s=0.1)
    windy = bldg(econ_pct=50, wind_in=0.02, damping_s=0.1)
    r_calm, r_windy = [], []
    for _ in range(600):
        calm.step(0.5)
        windy.step(0.5)
        r_calm.append(calm.signals["bldg_static"])
        r_windy.append(windy.signals["bldg_static"])
    assert statistics.pstdev(r_calm) < 0.002
    assert statistics.pstdev(r_windy) > 0.012


# ----- closed loop (direct acting) ---------------------------------------------------------------

OPEN = {180: ("econ_to", 100)}


def test_moderate_tuning_follows_the_economizer():
    tr = run(bldg(), MockPid(kp=200, ti_s=30, reverse=False), 12, events=dict(OPEN))
    late = [x[2] for x in tr if x[0] > 540]
    assert statistics.mean(late) == pytest.approx(0.05, abs=0.01)
    assert max(x[2] for x in tr if x[0] > 180) < 0.16                # relief fan keeps it well under the 0.26 it would reach


def test_calm_day_tuning_chatters_in_the_wind():
    pid = lambda: MockPid(kp=1000, ti_s=10, reverse=False)          # noqa: E731
    calm = run(bldg(wind_in=0.005), pid(), 9, events=dict(OPEN))
    windy = run(bldg(wind_in=0.02), pid(), 9, events=dict(OPEN))
    assert travel_per_min(windy, 360) > 2.5 * travel_per_min(calm, 360)
    gentle = run(bldg(wind_in=0.02), MockPid(kp=200, ti_s=30, reverse=False), 9, events=dict(OPEN))
    assert travel_per_min(gentle, 360) < travel_per_min(windy, 360) / 4


def test_damping_cuts_fan_travel():
    pid = lambda: MockPid(kp=200, ti_s=30, reverse=False)           # noqa: E731
    d1 = run(bldg(damping_s=1), pid(), 9, events=dict(OPEN))
    d5 = run(bldg(damping_s=5), pid(), 9, events=dict(OPEN))
    assert travel_per_min(d5, 360) < 0.5 * travel_per_min(d1, 360)


def test_windup_at_minimum_oa_then_overshoot():
    """A loop left enabled with no anti-windup at minimum OA winds below 0; the economizer opens and it lags."""
    wound = run(bldg(), MockPid(kp=200, ti_s=30, reverse=False, anti_windup=False), 9, events=dict(OPEN))
    normal = run(bldg(), MockPid(kp=200, ti_s=30, reverse=False), 9, events=dict(OPEN))
    peak = lambda tr: max(x[2] for x in tr if x[0] > 180)          # noqa: E731
    assert peak(wound) > peak(normal) + 0.01


# ----- events and faults --------------------------------------------------------------------------

def test_events():
    sc = bldg(econ_pct=70, wind_in=0.0)
    sc.set_input("rlf_ss", True)
    sc.set_input("rlf_spd_cmd", 50)
    sc.step(120)
    p0 = sc.signals["bldg_static_actual"]
    sc.apply_event("doors", True)
    sc.step(2)
    assert sc.signals["bldg_static_actual"] < p0 - 0.01               # doors bleed it off
    sc.step(20)
    assert sc.signals["bldg_static_actual"] == pytest.approx(p0, abs=0.003)
    sc.apply_event("exhaust", False)
    sc.step(5)
    assert sc.signals["bldg_static_actual"] > p0 + 0.01
    sc.apply_event("exhaust", True)
    sc.apply_event("set_sa", 7000)
    sc.step(5)
    assert sc.signals["oa_cfm"] == pytest.approx(4900, abs=1)


def test_faults():
    sc = bldg(econ_pct=100, wind_in=0.0)
    sc.set_input("rlf_ss", True)
    sc.set_input("rlf_spd_cmd", 70)
    sc.step(60)
    assert sc.signals["relief_cfm"] > 4000
    sc.set_fault("damper_stuck", True)
    sc.step(10)
    assert sc.signals["relief_cfm"] == 0.0 and sc.signals["rlf_status"] is True
    sc.set_fault("damper_stuck", False)
    sc.set_fault("vfd_fault", True)
    sc.step(5)
    assert sc.signals["rlf_status"] is False
    sc.set_fault("vfd_fault", False)
    sc.set_fault("ref_tube_off", True)
    sc.step(10)
    assert abs(sc.signals["bldg_static"]) < 0.01
    sc.set_fault("xmtr_failed", True, -0.25)
    sc.step(1)
    assert sc.signals["bldg_static"] == -0.25


def test_setpoint_reference_and_scenario_files():
    sc = bldg()
    assert sc.loop()["setpoint"] == 0.05
    sc.set_input("loop_sp", 0.03)
    assert sc.loop()["setpoint"] == 0.03
    for name in ("bldg_economizer_opens", "bldg_calm_day", "bldg_tight_building", "bldg_disturbances"):
        s = load_scenario(SCEN / f"{name}.yaml", seed=1)
        assert s.TYPE == "building_static" and s.inputs["rlf_ss"] is False
