"""Physics checks for scenario 1 (AHU start-up and duct static), no BACnet."""

from __future__ import annotations

from pathlib import Path

import pytest

from pidsim.metrics import response_scores
from pidsim.mockpid import MockPid
from pidsim.physics import Drive, Fan, PressureTransmitter, TrunkWithTaps, VavBox
from pidsim.scenarios import load_scenario
from pidsim.schedule import load_boxes

ROOT = Path(__file__).resolve().parents[1]
SCENARIO = ROOT / "configs" / "scenarios" / "ahu_startup_static.yaml"


def scenario(**params):
    return load_scenario(SCENARIO, seed=1, sensor_noise_in=0.0, **params)


def hold(sc, cmd, seconds):
    sc.set_input("sf_ss", True)
    sc.set_input("sf_spd_cmd", cmd)
    sc.step(seconds)
    return sc.signals["duct_static_actual"]


# ----- components ---------------------------------------------------------------

def test_fan_meets_design_point():
    fan = Fan(20000, 4.5, 6.0, 2.0)
    assert fan.total_pressure(1.0, 20000) == pytest.approx(4.5)
    # discharge static = total minus 2.0 in. internal losses at design
    assert fan.flow(1.0, 2.5) == pytest.approx(20000, rel=1e-6)


def test_drive_ramps_and_minimum_speed():
    d = Drive(accel_s=30, decel_s=30, min_speed_pct=20, inertia_s=0.01)
    for _ in range(int(15 / 0.05)):
        d.step(0.05, True, 100.0)
    assert d.speed == pytest.approx(0.5, abs=0.01)          # half way after half the accel time
    for _ in range(int(60 / 0.05)):
        d.step(0.05, True, 0.0)
    assert d.speed == pytest.approx(0.2, abs=0.001)         # 0 % command runs at minimum speed
    for cmd, want in ((20.0, 0.20), (15.0, 0.20), (25.0, 0.25), (60.0, 0.60), (100.0, 1.0)):
        for _ in range(int(60 / 0.05)):
            d.step(0.05, True, cmd)
        assert d.speed == pytest.approx(want, abs=0.001)    # command = speed, clamped at the minimum
    d.step(0.05, False, 0.0)
    assert not d.running


def test_trunk_calibrated_to_loss_at_sensor():
    boxes = load_boxes(ROOT / "configs" / "vav_schedule.csv")
    duct = TrunkWithTaps(boxes, loss_to_sensor_in=1.0, sensor_position=0.67)
    q_max = [b.box_max_cfm for b in duct.boxes]
    assert 0.0 - duct._pressures(0.0, q_max)[0.67] == pytest.approx(1.0)


def test_box_flow_loop_holds_setpoint():
    b = VavBox("VAV-T", box_max_cfm=1000, box_min_cfm=200)
    b.set_demand(50)
    for _ in range(int(300 / 0.05)):
        b.settle(1.0)
        b.control(0.05)
    assert b.q == pytest.approx(500, rel=0.06)
    assert 0.0 < b.pos < 1.0


def test_transmitter_damping_range_and_tube_off():
    t = PressureTransmitter(range_in=5.0, damping_s=1.0, tube_lag_s=0.01, noise_in=0.0)
    t.step(1.0 / 20, 2.0)
    assert t.reading < 0.2                                  # damped
    for _ in range(200):
        t.step(0.05, 7.0)
    assert t.reading == 5.0                                 # over range reads full scale
    t.tube_off = True
    for _ in range(400):
        t.step(0.05, 2.0)
    assert t.reading < 0.01


def test_schedule_rejects_unknown_column(tmp_path):
    p = tmp_path / "s.csv"
    p.write_text("tag,box_max_cfm,size_in\nVAV-1,1000,8\n")
    with pytest.raises(ValueError, match="unknown column"):
        load_boxes(p)


# ----- scenario behaviour -------------------------------------------------------------

def test_gain_much_higher_once_boxes_throttle():
    """Steady-state static per % command: low while the boxes are open, several times higher once they hold."""
    sc = scenario()
    a = hold(sc, 35, 150)
    b = hold(sc, 45, 150)
    filling = (b - a) / 10.0
    assert sc.signals["boxes_starved"] >= 6                 # still filling: most boxes wide open and short
    c = hold(sc, 78, 200)
    d = hold(sc, 83, 150)
    throttling = (d - c) / 5.0
    assert sc.signals["boxes_satisfied"] == 12
    assert throttling > 5.0 * filling


def test_boxes_near_the_fan_throttle_first():
    sc = scenario()
    hold(sc, 100, 60)
    order = [line.split()[2] for line in sc.events if "reached its airflow setpoint" in line]
    assert len(order) == 12
    assert "VAV-1" in order[:3]                             # short branch at the fan
    assert "VAV-12" in order[-3:]                           # end of the longest run, longest branch loss


def test_fixed_step_independent_of_call_size():
    a, b = scenario(), scenario()
    for sc in (a, b):
        sc.set_input("sf_ss", True)
        sc.set_input("sf_spd_cmd", 70)
    a.step(30.0)
    for _ in range(600):
        b.step(0.05)
    assert a.signals["duct_static_actual"] == pytest.approx(b.signals["duct_static_actual"], abs=1e-9)


def test_high_static_trips_and_needs_reset():
    sc = scenario(hs_setpoint_in=3.0)
    hold(sc, 100, 20)
    sc.action("boxes_to_min", True)
    sc.step(120)
    assert sc.signals["hi_static"] is False
    assert any("HIGH STATIC TRIP" in e for e in sc.events)
    sc.step(1)
    assert not sc.drive.running
    sc.step(600)                                            # fan coasts down, static bleeds off
    sc.action("hs_reset")
    sc.step(1)
    assert sc.signals["hi_static"] is True


def test_reset_refused_while_static_high():
    sc = scenario(hs_setpoint_in=3.0)
    hold(sc, 100, 20)
    sc.action("boxes_to_min", True)
    sc.step(120)
    sc.p_dis = 3.5
    with pytest.raises(ValueError):
        sc.action("hs_reset")


def run_pid(sc, pid, sp, seconds):
    sc.set_input("sf_ss", True)
    samples = []
    for _ in range(int(seconds / sc.STEP_S)):
        out = pid.step(sc.STEP_S, sc.signals["duct_static"], sp, enabled=bool(sc.signals["sf_status"]))
        sc.set_input("sf_spd_cmd", out)
        sc.step(sc.STEP_S)
        samples.append((sc.sim_time, sc.signals["duct_static"]))
    return response_scores(samples, sp, start_pv=0.0), max(p for _, p in samples)


def test_integral_windup_overshoots_on_startup():
    _, peak_ok = run_pid(scenario(), MockPid(kp=40, ti_s=10, anti_windup=True), 1.5, 150)
    _, peak_wound = run_pid(scenario(), MockPid(kp=40, ti_s=10, anti_windup=False), 1.5, 150)
    assert peak_wound > peak_ok + 0.3


def test_timeline_events_run():
    sc = scenario()
    sc.timeline = [{"at": 1.0, "set_demand": 40}]
    sc.step(2.0)
    assert sc.p["demand_pct"] == 40
    assert sc.signals["vav_demand_cfm"] == pytest.approx(sum(b.box_max_cfm * 0.4 for b in sc.boxes))


# ----- metrics -------------------------------------------------------------------------

def test_scores_on_a_known_response():
    import math
    sp = 1.0
    samples = [(t * 0.1, sp * (1 - math.exp(-t * 0.1 / 5.0))) for t in range(1000)]
    s = response_scores(samples, sp, start_pv=0.0)
    assert s["rise_s"] == pytest.approx(5.0 * math.log(10), abs=0.2)
    assert s["overshoot_pct"] == pytest.approx(0.0, abs=1e-9)


# ----- individual box setpoints ---------------------------------------------------

def test_schedule_stroke_is_150_s():
    assert {b.stroke_s for b in load_boxes(ROOT / "configs" / "vav_schedule.csv")} == {150.0}


def test_one_box_setpoint_by_hand():
    sc = scenario()
    b3 = sc.find_box("VAV-3")
    others = {b.tag: b.flow_sp for b in sc.boxes if b is not b3}
    sc.apply_event("box_sp", {"box": "VAV-3", "cfm": 600})
    assert b3.flow_sp == 600
    assert {b.tag: b.flow_sp for b in sc.boxes if b is not b3} == others
    # by number, and from a timeline string; below the box minimum is allowed (hand setpoint)
    sc.apply_event("box_sp", "12=100")
    assert sc.find_box("VAV-12").flow_sp == 100
    assert sc.box_table()[11]["manual_sp"] is True
    # a parameter change keeps hand setpoints; a batch demand change clears them
    sc.set_param("accel_s", 45)
    assert b3.flow_sp == 600
    sc.apply_event("set_demand", 50)
    assert b3.flow_sp == pytest.approx(b3.box_max_cfm * 0.5)
    assert not any(r["manual_sp"] for r in sc.box_table())
    # back to demand, and range checks
    sc.apply_event("box_sp", {"box": 3, "cfm": 900})
    sc.apply_event("box_sp", {"box": "VAV-3", "cfm": None})
    assert b3.flow_sp == pytest.approx(b3.box_max_cfm * 0.5)
    with pytest.raises(ValueError):
        sc.apply_event("box_sp", {"box": "VAV-3", "cfm": b3.box_max_cfm + 1})
    with pytest.raises(ValueError):
        sc.apply_event("box_sp", {"box": "VAV-99", "cfm": 500})


def test_boxes_to_min_clears_hand_setpoints():
    sc = scenario()
    sc.apply_event("box_sp", "VAV-1=1500")
    sc.apply_event("boxes_to_min", True)
    assert all(b.flow_sp == b.box_min_cfm for b in sc.boxes)


def test_hand_setpoint_box_reaches_it():
    sc = scenario()
    hold(sc, 85, 200)
    sc.apply_event("box_sp", "VAV-5=800")
    hold(sc, 85, 200)
    assert sc.find_box("VAV-5").q == pytest.approx(800, rel=0.06)


def test_scenario1_trend_columns_unchanged():
    from pidsim.trend import Trend
    tr = Trend()
    sc = scenario()
    sc.step(1)
    tr.record(sc)
    assert tr.csv_text().splitlines()[0] == "t,pv,true,sp,out,speed,cfm,demand,discharge,satisfied,gain,hs_ok,running,cmd"
