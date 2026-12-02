"""Web API and trend buffer tests (no BACnet traffic: the host is stepped by hand)."""

from __future__ import annotations

import asyncio
from pathlib import Path

import pytest

from pidsim.scenarios.base import Scenario
from aiohttp.test_utils import TestClient, TestServer

from pidsim.config import load_host_config
from pidsim.runner import Host
from pidsim.trend import SAMPLE_S, Trend
from pidsim.web import make_app

ROOT = Path(__file__).resolve().parents[1]


def make_host():
    cfg = load_host_config(str(ROOT / "configs" / "bench-1.yaml"))
    cfg["instances"][0]["seed"] = 1
    return Host(cfg, demo=True, demo_controllers=False)


def run_unit(host, seconds, cmd=80.0, sp=1.5):
    u = host.unit()
    u.model.set_input("sf_ss", True)
    u.model.set_input("sf_spd_cmd", cmd)
    u.model.set_input("loop_sp", sp)
    for _ in range(int(seconds / 0.1)):
        u.model.step(0.1)
        u.trend.record(u.model)


def with_client(fn):
    async def go():
        host = make_host()
        client = TestClient(TestServer(make_app(host)))
        await client.start_server()
        try:
            await fn(host, client)
        finally:
            await client.close()
            host.close()
    asyncio.run(go())


def test_trend_samples_and_incremental_fetch():
    async def t(host, client):
        run_unit(host, 10)
        r = await (await client.get("/api/trend?since=0")).json()
        assert len(r["samples"]) == pytest.approx(10 / SAMPLE_S, abs=2)
        last = r["seq"]
        run_unit(host, 2)
        r2 = await (await client.get(f"/api/trend?since={last}")).json()
        assert 8 <= len(r2["samples"]) <= 12
        assert r2["samples"][0]["seq"] == last + 1
        # a page that still holds a sequence from before a reset starts over
        r3 = await (await client.get("/api/trend?since=999999")).json()
        assert r3["samples"][0]["seq"] == 1
    with_client(t)


def test_state_page_and_csv():
    async def t(host, client):
        run_unit(host, 5)
        assert (await client.get("/")).status == 200
        st = await (await client.get("/api/state")).json()
        assert st["unit"]["name"] == "PID-SIM-1"
        assert len(st["boxes"]) == 12
        assert st["loop"]["setpoint"] == 1.5
        assert {p["name"] for p in st["param_info"]} >= {"demand_pct", "accel_s"}
        csv = await (await client.get("/api/trend.csv")).text()
        assert csv.splitlines()[0].startswith("t,pv,true,sp,out")
    with_client(t)


def test_actions_faults_params_mark_scoring():
    async def t(host, client):
        run_unit(host, 5)
        r = await client.post("/api/action", json={"name": "set_demand", "value": 50})
        assert (await r.json())["ok"]
        assert host.unit().model.p["demand_pct"] == 50
        assert host.unit().trend.mark_label.startswith("set_demand")
        r = await client.post("/api/fault", json={"name": "static_tube_off", "active": True})
        assert (await r.json())["ok"] and host.unit().model.fault("static_tube_off")
        r = await client.post("/api/param", json={"name": "accel_s", "value": "abc"})
        assert r.status == 400
        r = await client.post("/api/param", json={"name": "accel_s", "value": 45})
        assert host.unit().model.drive.accel_s == 45
        r = await client.post("/api/action", json={"name": "no_such_thing"})
        assert r.status == 400
        r = await client.post("/api/mark", json={"label": "step test"})
        sc = await (await client.get("/api/scores?sp=1.2")).json()
        assert sc["mark"] == "step test" and sc["setpoint"] == 1.2
    with_client(t)


def test_one_box_setpoint_from_the_page():
    async def t(host, client):
        run_unit(host, 2)
        r = await client.post("/api/action", json={"name": "box_sp", "value": {"box": "VAV-4", "cfm": 700}})
        assert (await r.json())["ok"]
        assert host.unit().model.find_box("VAV-4").flow_sp == 700
        assert host.unit().trend.mark_label == "VAV-4 setpoint 700 cfm"
        st = await (await client.get("/api/state")).json()
        assert [b["manual_sp"] for b in st["boxes"]].count(True) == 1
        r = await client.post("/api/action", json={"name": "box_sp", "value": {"box": "VAV-4", "cfm": 99999}})
        assert r.status == 400
        r = await client.post("/api/action", json={"name": "box_sp", "value": {"box": "VAV-4", "cfm": None}})
        assert (await r.json())["ok"] and host.unit().trend.mark_label == "VAV-4 setpoint follows demand"
    with_client(t)


def test_reset_scenario_whitelist_and_saved_runs():
    async def t(host, client):
        run_unit(host, 20)
        r = await client.post("/api/runs", json={"name": "first"})
        assert (await r.json())["name"] == "first"
        runs = (await (await client.get("/api/runs")).json())["runs"]
        assert runs[0]["samples"][0]["t"] <= SAMPLE_S          # aligned at the mark (reset = 0 s)
        r = await client.post("/api/reset", json={"scenario": "../bench-1.yaml"})
        assert r.status == 400
        sc = await (await client.get("/api/scenarios")).json()
        assert sc["current"] == "ahu_startup_static.yaml"
        r = await client.post("/api/reset", json={"scenario": "ahu_startup_static.yaml"})
        assert (await r.json())["ok"]
        assert host.unit().model.sim_time == 0.0
        assert not host.unit().trend.samples
        assert (await (await client.get("/api/runs")).json())["runs"]       # saved runs survive a reset
        r = await client.post("/api/pause", json={"paused": True})
        assert host.paused
    with_client(t)


def test_setpoint_change_moves_the_mark():
    tr = Trend()

    class M(Scenario):
        PV, PV_UNITS = "duct_static", "in."
        sim_time = 0.0
        signals = {"duct_static": 1.0}
        sp = 1.5

        def __init__(self):
            pass

        def loop(self):
            return {"pv": 1.0, "output": 50.0, "setpoint": self.sp}
    m = M()
    for i in range(20):
        m.sim_time = i * SAMPLE_S
        if i == 10:
            m.sp = 1.2
        tr.record(m)
    assert tr.mark_t == pytest.approx(10 * SAMPLE_S)
    assert "1.5 -> 1.2" in tr.mark_label
