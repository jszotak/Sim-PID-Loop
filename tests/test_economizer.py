"""Physics checks for scenario 3 (economizer, mixed air temperature), no BACnet."""

from __future__ import annotations

from pathlib import Path

import pytest

from pidsim.mockpid import MockPid
from pidsim.scenarios import load_scenario
from pidsim.scenarios.economizer_mat import EconomizerMat

ROOT = Path(__file__).resolve().parents[1]
SCEN = ROOT / "configs" / "scenarios"


def econ(**params):
    return EconomizerMat(dict(gust_in=0.0, mix_noise=0.0, **params), seed=1)


def pos_for(sc, mat, oat):
    lo, hi = 0.0, 100.0
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        if sc.steady_mat(mid, oat=oat) > mat:
            lo = mid
        else:
            hi = mid
    return mid


def gain_at(sc, mat, oat):
    p = pos_for(sc, mat, oat)
    return sc.steady_mat(p - 0.5, oat=oat) - sc.steady_mat(p + 0.5, oat=oat)


def closed_loop(sc, pid, minutes, sp=55.0):
    """Fan on at t = 0; direct-acting PID enabled once the fan proves. [(t, mat, true mat, cmd)]"""
    sc.set_input("sf_ss", True)
    out, t, n = [], 0.0, 0
    h = sc.STEP_S
    while t < minutes * 60:
        cmd = pid.step(h, sc.signals["mat"], sp, enabled=bool(sc.signals["sf_status"]))
        sc.set_input("econ_cmd", cmd)
        sc.step(h)
        t += h
        n += 1
        if n % 10 == 0:
            out.append((t, sc.signals["mat"], sc.signals["mat_actual"], cmd))
    return out


def late_range(tr, after):
    v = [x[2] for x in tr if x[0] > after]
    return max(v) - min(v)


# ----- the mixing box -----------------------------------------------------------------

def test_oa_fraction_curves_by_blade_type():
    opp = econ()                                                    # OA, EA opposed; RA parallel
    par = econ(oa_blades="parallel", ea_blades="parallel")
    assert opp.oa_fraction(0) < 0.06 and par.oa_fraction(0) < 0.06
    assert opp.oa_fraction(100) > 0.95
    assert opp.oa_fraction(10) < 0.08                               # opposed: flat at first
    assert par.oa_fraction(10) > 0.12                               # parallel: most of it early
    assert par.oa_fraction(20) > 2 * opp.oa_fraction(20)
    xs = [opp.oa_fraction(p) for p in range(0, 101, 10)]
    assert all(b > a for a, b in zip(xs, xs[1:]))


def test_supply_airflow_stays_near_design():
    sc = econ()
    for p in (0, 30, 60, 100):
        fl = sc.flows(p, 1.0)
        assert fl["sa"] == pytest.approx(10000, rel=0.05)
        assert fl["oa"] + fl["ra"] == pytest.approx(fl["sa"], rel=1e-3)
    assert sc.flows(100, 1.0)["ea"] > 7000                          # economizer: most of the return goes out


def test_gain_scales_with_rat_minus_oat():
    sc = econ()
    g0 = sc.steady_mat(39.5, oat=0) - sc.steady_mat(40.5, oat=0)
    g45 = sc.steady_mat(39.5, oat=45) - sc.steady_mat(40.5, oat=45)
    assert g0 / g45 == pytest.approx(72.0 / 27.0, rel=1e-3)


def test_operating_gain_falls_with_weather():
    sc = econ()
    gains = [gain_at(sc, 55, oat) for oat in (0, 30, 50)]
    assert gains[0] > gains[1] > gains[2] > 0
    assert gains[0] > 2.5 * gains[2]
    par = econ(oa_blades="parallel", ea_blades="parallel")
    assert pos_for(par, 55, 0) < pos_for(sc, 55, 0) - 10           # parallel blades: much less open on a cold day


# ----- closed loop (direct acting) --------------------------------------------------------

def test_direct_acting_loop_holds_setpoint():
    tr = closed_loop(econ(oat_f=45), MockPid(kp=5, ti_s=60, reverse=False), 8)
    assert late_range(tr, 240) < 1.5
    assert abs(tr[-1][2] - 55.0) < 1.0


def test_reverse_acting_runs_away():
    tr = closed_loop(econ(oat_f=45), MockPid(kp=5, ti_s=60, reverse=True), 5)
    assert tr[-1][3] == 0.0 and tr[-1][2] > 65.0                    # wrong action: dampers shut, MAT at return air


def test_mild_day_tuning_hunts_on_a_cold_day():
    pid = lambda: MockPid(kp=20, ti_s=30, reverse=False)          # noqa: E731
    mild = closed_loop(econ(oat_f=45), pid(), 10)
    cold = closed_loop(econ(oat_f=10), pid(), 10)
    assert late_range(mild, 300) < 2.0
    assert late_range(cold, 300) > 2 * late_range(mild, 300)


def test_windup_with_the_fan_off_trips_the_freezestat_at_start():
    """PID left running while the fan is off winds to 100 %; the fan starts and the OA damper drives wide open."""
    sc = econ(oat_f=0)
    pid = MockPid(kp=5, ti_s=60, reverse=False, run_while_disabled=True)
    for _ in range(int(60 / sc.STEP_S)):                           # a minute before the fan is started
        sc.set_input("econ_cmd", pid.step(sc.STEP_S, sc.signals["mat"], 55.0, enabled=False))
        sc.step(sc.STEP_S)
    assert pid.out > 95.0
    closed_loop(sc, pid, 3)
    assert sc.signals["frz_stat"] is False
    assert sc.signals["sf_status"] is False                          # fan stopped
    assert sc.signals["dmpr_pos"] < 1.0                             # OA damper spring-closed
    normal = econ(oat_f=0)
    closed_loop(normal, MockPid(kp=5, ti_s=60, reverse=False), 6)  # enabled only once the fan proves
    assert normal.signals["frz_stat"] is True


def test_freezestat_trips_while_mat_still_reads_fine():
    """Stratification: the coldest corner of the coil freezes while the averaging element reads the 40s."""
    sc = econ(oat_f=0)
    sc.set_input("sf_ss", True)
    sc.set_input("econ_cmd", 55)
    sc.step(120)
    assert sc.signals["frz_stat"] is False
    trip = next(e for e in sc.events if "FREEZESTAT TRIP" in e)
    read = float(trip.split("MAT reads ")[1].split(" F")[0])
    assert read > 44.0


def test_freezestat_reset():
    sc = econ(oat_f=0)
    sc.set_input("sf_ss", True)
    sc.set_input("econ_cmd", 100)
    while sc.signals["frz_stat"] and sc.sim_time < 120:
        sc.step(0.5)
    assert sc.signals["frz_stat"] is False
    with pytest.raises(ValueError):
        sc.apply_event("frz_reset", None)                          # coil face still cold
    sc.step(300)
    sc.apply_event("frz_reset", None)
    sc.step(20)
    assert sc.signals["frz_stat"] is True and sc.signals["sf_status"] is True


# ----- actuator, faults, conditions ---------------------------------------------------------

def test_spring_return_on_fan_stop_and_stroke():
    sc = econ()
    sc.set_input("sf_ss", True)
    sc.set_input("econ_cmd", 100)
    sc.step(45)
    assert sc.signals["dmpr_pos"] == pytest.approx(50, abs=1.0)    # 90 s stroke
    sc.set_input("sf_ss", False)
    sc.step(12)
    assert sc.signals["dmpr_pos"] < 1.0                             # spring return, 20 s full stroke


def test_windup_when_oat_is_above_setpoint():
    tr = closed_loop(econ(oat_f=62), MockPid(kp=5, ti_s=60, reverse=False), 6)
    assert tr[-1][3] == 100.0 and tr[-1][2] > 58.0


def test_faults():
    sc = econ(oat_f=10)
    sc.set_input("sf_ss", True)
    sc.set_input("econ_cmd", 40)
    sc.step(60)
    sc.set_fault("linkage_slipped", True)
    before = sc.signals["dmpr_pos"]
    sc.set_input("econ_cmd", 90)
    sc.step(30)
    assert sc.signals["dmpr_pos"] == before                         # actuator turns, dampers don't
    sc.set_fault("linkage_slipped", False)
    sc.set_fault("ra_stuck_open", True)
    sc.step(60)
    assert sc.signals["oa_frac"] < 70
    sc.set_fault("ra_stuck_open", False)
    sc.set_fault("element_loose", True)
    sc.step(120)
    assert sc.signals["mat"] < sc.signals["mat_actual"] - 1.0      # reads cold, near the OA side
    sc.set_fault("oat_failed", True, -40.0)
    sc.step(1)
    assert sc.signals["oat"] == -40.0


def test_oat_ramp_and_actions():
    sc = econ(oat_f=5)
    sc.apply_event("oat_ramp", 36)
    sc.step(600)
    assert sc.signals["oat"] == pytest.approx(11.0, abs=0.1)
    sc.apply_event("oat_ramp", 0)
    sc.apply_event("set_rat", 70)
    sc.apply_event("gust_burst", True)
    assert sc.signals["rat"] == 72.0
    sc.step(1)
    assert sc.signals["rat"] == 70.0


def test_scenario_files_load():
    for name in ("econ_cold_day", "econ_mild_day", "econ_parallel_blades", "econ_morning_ramp"):
        sc = load_scenario(SCEN / f"{name}.yaml", seed=1)
        assert sc.TYPE == "economizer_mat" and sc.inputs["sf_ss"] is False
    ramp = load_scenario(SCEN / "econ_morning_ramp.yaml", seed=1)
    assert ramp.p["oat_ramp_f_h"] == 22.5 and ramp.timeline[0]["at"] == 7200
