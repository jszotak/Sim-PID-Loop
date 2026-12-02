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


def _args(**kw):
    base = dict(address=None, ip_network=None, web_port=None, controller=None, scenario=None, speed=None, demo=False)
    base.update(kw)
    return type("Args", (), base)


def test_address_is_required_on_the_command_line():
    with pytest.raises(SystemExit, match="--address"):
        apply_overrides(load_host_config(str(BENCH)), _args())
    cfg = apply_overrides(load_host_config(str(BENCH)), _args(demo=True))       # demo needs no address
    assert "address" not in cfg["host"]


def test_address_ip_network_and_controller_overrides():
    cfg = apply_overrides(load_host_config(str(BENCH)),
                          _args(address="10.20.30.40", ip_network=2400, controller=["240104"]))
    assert cfg["host"]["address"] == "10.20.30.40/24"          # bare IP gets /24
    assert cfg["host"]["ip_network"] == 2400
    assert cfg["instances"][0]["controller"]["device_instance"] == 240104
    cfg = apply_overrides(load_host_config(str(BENCH)), _args(address="172.16.5.9/22:47809"))
    assert cfg["host"]["address"] == "172.16.5.9/22:47809"
    for bad in ("192.168.1", "192.168.1.300/24", "10.0.0.1/33"):
        with pytest.raises(SystemExit):
            apply_overrides(load_host_config(str(BENCH)), _args(address=bad))
    with pytest.raises(SystemExit):
        apply_overrides(load_host_config(str(BENCH)), _args(address="10.0.0.1", ip_network=5090))


def test_controller_point_names_have_the_bench_suffix():
    inst = load_host_config(str(BENCH))["instances"][0]
    assert [w["object_name"] for w in inst["controller"]["writes"]] == ["duct_static_1", "sf_status_1", "hi_static_1"]


def test_controller_drives_fan_and_gets_static():
    """A controller writes start + speed over BACnet; the sim writes duct_static etc. into its OOS inputs."""
    asyncio.run(_controller_test())


async def _controller_test():
    host = Host(bench_cfg(), demo=True, demo_controllers=False)
    ctl = MockController(240001, bacnet_io.virtual_port(1, DEMO_LAN, 1, 0x10), name="CTRL-240001")
    ctl.add_point("duct_static_1", "analog-input,7", "inchesOfWater")       # not the demo ids: found by name
    ctl.add_point("sf_status_1", "binary-input,3", "noUnits")
    ctl.add_point("hi_static_1", "binary-input,4", "noUnits")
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
        assert await wait_for(lambda: ctl.value("sf_status_1") is True, 10)
        assert await wait_for(lambda: (ctl.value("duct_static_1") or 0) > 0.1, 15)
        assert ctl.value("hi_static_1") is True
        assert unit.model.inputs["sf_ss"] is True
        assert unit.model.inputs["sf_spd_cmd"] == pytest.approx(80.0)
        # the controller's copy follows the simulator's transmitter
        await asyncio.sleep(0.6)
        assert ctl.value("duct_static_1") == pytest.approx(unit.model.signals["duct_static"], abs=0.05)
        # out-of-range speed command is refused
        with pytest.raises(BaseException):
            await ctl.app.write_property(addr, "analog-output,1", "present-value", Real(150.0), priority=10)
        # Mode B: the static is also readable from the simulator's own AI-1
        pv = await ctl.app.read_property(addr, "analog-input,1", "present-value")
        assert float(pv) == pytest.approx(unit.model.signals["duct_static"], abs=0.05)
        # relinquish the start: relinquish default is Stop, so the fan stops and status drops
        await ctl.app.write_property(addr, "binary-output,1", "present-value", Null(()), priority=10)
        assert await wait_for(lambda: unit.model.inputs["sf_ss"] is False, 5)
        assert await wait_for(lambda: ctl.value("sf_status_1") is False, 30)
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


def test_switching_scenario_swaps_the_points():
    """Reset to the HW converter: same device, new object names, new controller writes; and back."""
    asyncio.run(_switch_test())


async def _switch_test():
    host = Host(bench_cfg(speed=10.0), demo=True)
    unit = host.unit()
    conv = str(ROOT / "configs" / "scenarios" / "hw_converter_oversized.yaml")
    try:
        await run_host(host, 1.0)
        unit.reload(conv)
        assert unit.model.TYPE == "hw_converter"
        names = sorted(c.name for c in unit.commands)
        assert names == ["HWP_SS", "LOOP_SP", "STM_VLV_CMD"]
        assert "SF_SS" not in unit.app.objectName and "HWP_SS" in unit.app.objectName
        assert [p.object_name for p in unit.link.points] == ["hws_1", "hwr_1", "hwp_status_1", "hws_hi_lim_1"]
        assert unit.cfg["controller"]["device_instance"] == 240001
        mock = host.mocks[0]
        # the demo controller's PID (Kp 1, Ti 60 s, output low limit 17 %) brings HWS to 140 F
        await run_host(host, 60.0, until=lambda: unit.model.sim_time > 420)
        assert unit.model.inputs["hwp_ss"] is True
        assert mock.value("hws_1") == pytest.approx(unit.model.signals["hws"], abs=0.5)
        assert unit.model.signals["hws"] == pytest.approx(140.0, abs=3.0)
        assert unit.model.inputs["stm_vlv_cmd"] >= 17.0
        # back to scenario 1: the original points return
        unit.reload(str(ROOT / "configs" / "scenarios" / "ahu_startup_static.yaml"))
        assert "SF_SS" in unit.app.objectName and "HWP_SS" not in unit.app.objectName
        assert [p.object_name for p in unit.link.points] == ["duct_static_1", "sf_status_1", "hi_static_1"]
    finally:
        host.close()


def test_host_can_start_on_the_converter_scenario():
    asyncio.run(_start_on_converter())


async def _start_on_converter():
    cfg = bench_cfg()
    cfg["instances"][0]["scenario"] = str(ROOT / "configs" / "scenarios" / "hw_converter_right_sized.yaml")
    host = Host(cfg, demo=True, demo_controllers=False)
    try:
        assert host.unit().model.TYPE == "hw_converter"
        assert "STM_VLV_CMD" in host.unit().app.objectName
    finally:
        host.close()


def test_switch_to_the_economizer_demo_runs_direct_acting():
    asyncio.run(_econ_switch())


async def _econ_switch():
    host = Host(bench_cfg(speed=10.0), demo=True)
    unit = host.unit()
    try:
        unit.reload(str(ROOT / "configs" / "scenarios" / "econ_mild_day.yaml"))
        assert "ECON_DMPR_CMD" in unit.app.objectName
        assert [p.object_name for p in unit.link.points] == ["mat_1", "oat_1", "rat_1", "sf_status_1", "frz_stat_1"]
        assert host.mocks[0].logics[0].pid.reverse is False
        await run_host(host, 40.0, until=lambda: unit.model.sim_time > 300)
        assert unit.model.signals["mat_actual"] == pytest.approx(55.0, abs=2.0)
        assert unit.model.signals["frz_stat"] is True
    finally:
        host.close()


def test_switch_to_the_bypass_demo_holds_minimum_flow():
    asyncio.run(_bypass_switch())


async def _bypass_switch():
    host = Host(bench_cfg(speed=10.0), demo=True)
    unit = host.unit()
    try:
        unit.reload(str(ROOT / "configs" / "scenarios" / "bypass_start_up.yaml"))
        assert "BYP_VLV_CMD" in unit.app.objectName and "PLANT_EN" in unit.app.objectName
        assert [p.object_name for p in unit.link.points] == [
            "chw_flow_1", "chw_dp_1", "chwp_spd_1", "chwp_status_1", "chlr_status_1", "chlr_lowflow_1"]
        pid = host.mocks[0].logics[0].pid
        assert pid.rate_up == 5.0 and pid.rate_down == 0.05
        await run_host(host, 40.0, until=lambda: unit.model.sim_time > 360)
        assert unit.model.signals["chlr_status"] is True
        assert unit.model.trips == 0
        assert unit.model.signals["chw_flow_actual"] > 300.0          # opened fast; closing slowly toward 315
    finally:
        host.close()


def test_switch_to_building_static_demo_holds_setpoint():
    asyncio.run(_bldg_switch())


async def _bldg_switch():
    host = Host(bench_cfg(speed=10.0), demo=True)
    unit = host.unit()
    try:
        unit.reload(str(ROOT / "configs" / "scenarios" / "bldg_disturbances.yaml"))
        assert "RLF_SPD_CMD" in unit.app.objectName
        assert [p.object_name for p in unit.link.points] == ["bldg_static_1", "rlf_status_1", "econ_pos_1", "sa_cfm_1"]
        assert host.mocks[0].logics[0].pid.reverse is False
        await run_host(host, 40.0, until=lambda: unit.model.sim_time > 230)
        assert unit.model.signals["rlf_status"] is True
        assert unit.model.signals["bldg_static_actual"] == pytest.approx(0.05, abs=0.04)
    finally:
        host.close()


def test_switch_to_dat_demo_holds_setpoint():
    asyncio.run(_dat_switch())


async def _dat_switch():
    host = Host(bench_cfg(speed=10.0), demo=True)
    unit = host.unit()
    try:
        unit.reload(str(ROOT / "configs" / "scenarios" / "dat_design_load.yaml"))
        assert "CHW_VLV_CMD" in unit.app.objectName
        assert [p.object_name for p in unit.link.points] == ["dat_1", "mat_1", "sf_status_1", "sa_cfm_1", "chws_temp_1"]
        assert host.mocks[0].logics[0].pid.reverse is False
        await run_host(host, 50.0, until=lambda: unit.model.sim_time > 420)
        assert unit.model.signals["dat_actual"] == pytest.approx(55.0, abs=1.0)
    finally:
        host.close()
