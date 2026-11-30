"""
End-to-end BACnet tests: router + PID-SIM-1 on the virtual network, talking to a
mock controller on an in-process "LAN" (the same path --demo uses).
"""

from __future__ import annotations

import asyncio
from pathlib import Path

import pytest
from bacpypes3.basetypes import BinaryPV
from bacpypes3.pdu import Address
from bacpypes3.primitivedata import Null, Real

from pidsim import bacnet_io
from pidsim.config import ConfigError, load_host_config
from pidsim.mockalc import MockController
from pidsim.runner import DEMO_LAN, Host, apply_overrides

ROOT = Path(__file__).resolve().parents[1]
BENCH = ROOT / "configs" / "bench-1.yaml"


def bench_cfg(speed=1.0):
    cfg = load_host_config(str(BENCH))
    cfg["host"]["speed"] = speed
    inst = cfg["instances"][0]
    inst["seed"] = 1
    return cfg


async def wait_for(predicate, timeout=10.0):
    loop = asyncio.get_running_loop()
    end = loop.time() + timeout
    while loop.time() < end:
        if predicate():
            return True
        await asyncio.sleep(0.05)
    return predicate()


async def run_host(host, seconds, until=None):
    task = asyncio.create_task(host.run())
    try:
        if until is not None:
            await wait_for(until, seconds)
        else:
            await asyncio.sleep(seconds)
    finally:
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass


def test_bench_config_loads():
    cfg = load_host_config(str(BENCH))
    inst = cfg["instances"][0]
    assert inst["device_instance"] == 4090001
    assert cfg["host"]["device_instance"] == 4090000
    assert cfg["host"]["virtual_network"] == 5090
    assert inst["scenario"].endswith("ahu_startup_static.yaml")
    assert [c["name"] for c in inst["commands"]] == ["SF_SS", "SF_SPD_CMD", "LOOP_SP"]


def test_real_controller_requires_real_time():
    cfg = bench_cfg(speed=5.0)
    with pytest.raises(SystemExit):
        Host(cfg, demo=False)

    class Args:
        address = web_port = None
        controller = scenario = None
        speed = 5.0
        demo = False
    with pytest.raises(SystemExit):
        apply_overrides(load_host_config(str(BENCH)), Args)


def test_controller_drives_fan_and_gets_static():
    """A controller writes start + speed over BACnet; the sim writes duct_static etc. into its OOS inputs."""
    asyncio.run(_controller_test())


async def _controller_test():
    host = Host(bench_cfg(), demo=True, demo_controllers=False)
    ctl = MockController(240001, bacnet_io.virtual_port(1, DEMO_LAN, 1, 0x10), name="CTRL-240001")
    ctl.add_point("duct_static", "analog-input,7", "inchesOfWater")       # not the demo ids: found by name
    ctl.add_point("sf_status", "binary-input,3", "noUnits")
    ctl.add_point("hi_static", "binary-input,4", "noUnits")
    unit = host.unit()
    try:
        task = asyncio.create_task(host.run())
        await asyncio.sleep(0.5)
        i_ams = await ctl.app.who_is(4090001, 4090001, timeout=3)
        assert i_ams, "PID-SIM-1 not found through the router"
        addr = Address(str(i_ams[0].pduSource))
        assert str(addr).startswith("5090:")
        await ctl.app.write_property(addr, "binary-output,1", "present-value", BinaryPV.active, priority=10)
        await ctl.app.write_property(addr, "analog-output,1", "present-value", Real(80.0), priority=10)
        assert await wait_for(lambda: ctl.value("sf_status") is True, 10)
        assert await wait_for(lambda: (ctl.value("duct_static") or 0) > 0.1, 15)
        assert ctl.value("hi_static") is True
        assert unit.model.inputs["sf_ss"] is True
        assert unit.model.inputs["sf_spd_cmd"] == pytest.approx(80.0)
        # the controller's copy follows the simulator's transmitter
        await asyncio.sleep(0.6)
        assert ctl.value("duct_static") == pytest.approx(unit.model.signals["duct_static"], abs=0.05)
        # out-of-range speed command is refused
        with pytest.raises(BaseException):
            await ctl.app.write_property(addr, "analog-output,1", "present-value", Real(150.0), priority=10)
        # Mode B: the static is also readable from the simulator's own AI-1
        pv = await ctl.app.read_property(addr, "analog-input,1", "present-value")
        assert float(pv) == pytest.approx(unit.model.signals["duct_static"], abs=0.05)
        # relinquish the start: relinquish default is Stop, so the fan stops and status drops
        await ctl.app.write_property(addr, "binary-output,1", "present-value", Null(()), priority=10)
        assert await wait_for(lambda: unit.model.inputs["sf_ss"] is False, 5)
        assert await wait_for(lambda: ctl.value("sf_status") is False, 30)
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
    finally:
        ctl.app.close()
        host.close()


def test_demo_pid_brings_static_to_setpoint():
    """--demo: the mock controller's PID (1 s interval) runs the loop over BACnet, sped up 10x."""
    asyncio.run(_demo_test())


async def _demo_test():
    host = Host(bench_cfg(speed=10.0), demo=True)
    unit = host.unit()
    try:
        await run_host(host, 40.0, until=lambda: unit.model.sim_time > 240)
        assert unit.model.sim_time > 200
        assert unit.model.inputs["loop_sp"] == pytest.approx(1.5)
        assert unit.model.signals["boxes_satisfied"] == 12
        assert unit.model.signals["duct_static"] == pytest.approx(1.5, abs=0.15)
    finally:
        host.close()


def test_scenario_reset_keeps_bacnet_objects():
    asyncio.run(_reset_test())


async def _reset_test():
    host = Host(bench_cfg(speed=10.0), demo=True)
    unit = host.unit()
    try:
        await run_host(host, 3.0)
        before = unit.model.sim_time
        assert before > 0
        unit.reload()
        assert unit.model.sim_time == 0.0
        assert unit.link.model is unit.model
        await run_host(host, 1.0)
        assert unit.model.sim_time > 0
    finally:
        host.close()


def test_missing_scenario_is_a_config_error(tmp_path):
    cfg = (ROOT / "configs" / "bench-1.yaml").read_text().replace("    scenario: scenarios/ahu_startup_static.yaml\n", "")
    p = ROOT / "configs" / "_tmp_bench.yaml"
    p.write_text(cfg)
    try:
        with pytest.raises(ConfigError, match="scenario"):
            load_host_config(str(p))
    finally:
        p.unlink()
