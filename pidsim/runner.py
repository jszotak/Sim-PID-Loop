"""
Run a PID tuning bench:  python -m pidsim configs/bench-1.yaml

The host is a BACnet router to a virtual network; each instance (normally one,
PID-SIM-1) is its own BACnet device there, serving one scenario's physics.

Timing:
- The physics advances in fixed 50 ms steps (Scenario.STEP_S) from the wall
  clock, whatever rate the controller's PID executes at or BACnet writes
  arrive. If the host falls behind, it catches up in the same fixed steps.
- Real time only (speed 1.0) when a real controller is in the loop. --speed
  is accepted only with --demo, where the mock controller's PID runs the loop.

Command-line options (each bench PC is on its own subnet, so the same config
file runs everywhere and the PC's own IP address is given here):
  --address 192.168.1.60/24      this PC's IP address and mask (required unless --demo;
                                 a bare IP gets /24). Port 47808, or add :47809
  --ip-network 1                 BACnet network number of that IP network (as in WebCTRL)
  --controller 240001            the bench controller's device instance
  --controller PID-SIM-1=240001  the same, naming the instance (hosts with several)
  --scenario PID-SIM-1=configs/scenarios/other.yaml
  --demo                         no network: in-process mock controller with a PID
  --speed 5                      (demo only) run faster than real time
"""

from __future__ import annotations

import argparse
import asyncio
import logging
import re
import time
from collections import deque
from typing import Any, Dict, List, Optional

from . import bacnet_io
from .config import load_host_config, scenario_template, with_template
from .mockpid import MockPid
from .scenarios import load_scenario
from .trend import Trend

log = logging.getLogger("pidsim")

DEMO_LAN = "demo-lan"


class UnitSim:
    """One bench device: a scenario's physics + its own BACnet device."""

    def __init__(self, inst: Dict[str, Any], host: "Host"):
        self.host = host
        self.name = inst["name"]
        self.scenario_path = inst["scenario"]
        tpl = scenario_template(self.scenario_path)
        self.cfg = with_template(inst, tpl) if tpl and tpl != inst.get("_template") else inst
        self.model = load_scenario(self.scenario_path, seed=inst.get("seed"))
        self.app = bacnet_io.build_node(self.cfg, host.vlan_name, host.virtual_network)
        self.commands, self.params = bacnet_io.add_command_points(self.app, self.model, self.cfg.get("commands"))
        self.monitors = bacnet_io.add_monitor_points(self.app, self.model, self.cfg.get("monitor"))
        self.link = bacnet_io.ControllerLink.from_config(
            self.app, self.model, self.cfg.get("controller") or {}, host.directory, host.ip_network)
        self.address = f"{host.virtual_network}:{inst['mac']}"
        self.events: deque = deque(maxlen=200)
        self._watch: Dict[str, Any] = {}
        self._seen_events = 0
        self.last_cmd_write: Optional[float] = None      # monotonic time of the last speed command write
        self.trend = Trend()

    def event(self, text: str) -> None:
        self.events.appendleft({"t": time.strftime("%H:%M:%S"), "sim": round(self.model.sim_time, 1), "text": text})
        log.info("%s: %s", self.name, text)

    def close(self) -> None:
        self.app.close()

    def reload(self, scenario_path: Optional[str] = None) -> None:
        """Reset the physics (optionally to another scenario). BACnet objects stay; their model changes."""
        if scenario_path:
            self.scenario_path = scenario_path
        model = load_scenario(self.scenario_path, seed=self.cfg.get("seed"))
        tpl = scenario_template(self.scenario_path)
        self.model = model
        self.link.model = model
        if tpl and tpl != self.cfg.get("_template"):
            self._swap_points(tpl)
        self._seen_events = 0
        self._watch = {}
        self.trend.clear()
        self.trend._meta_for = None
        self.event(f"scenario reset: {getattr(self.model, 'title', self.model.TYPE)}")

    def _swap_points(self, template_path: str) -> None:
        """
        The new scenario needs other points: replace the device's command and
        monitor objects and the controller writes. The device instance, its
        address and the controller it writes to stay the same.
        """
        old = [bacnet_io.objid_text(c.objid) for c in self.commands]
        for pt in list(self.commands) + list(self.params) + list(self.monitors):
            self.app.delete_object(pt.obj)
        self.cfg = with_template(self.cfg, template_path)
        self.commands, self.params = bacnet_io.add_command_points(self.app, self.model, self.cfg.get("commands"))
        self.monitors = bacnet_io.add_monitor_points(self.app, self.model, self.cfg.get("monitor"))
        fresh = bacnet_io.ControllerLink.from_config(
            self.app, self.model, self.cfg.get("controller") or {}, self.host.directory, self.host.ip_network)
        self.link.points = fresh.points
        self.link.min_interval, self.link.tick_s = fresh.min_interval, fresh.tick_s
        self.host.directory.invalidate(self.link.device_instance)
        self.last_cmd_write = None
        self.event(f"points changed for this scenario: {', '.join(c.name for c in self.commands)}; "
                   f"writes {', '.join(p.object_name or p.name for p in self.link.points)} (was {', '.join(old)})")
        self.host.sync_demo(self)

    def step(self, dt: float) -> None:
        bacnet_io.read_commands(self.model, self.commands, self.params)
        for cp in self.commands:
            if cp.input == self.model.OUTPUT:
                stamp = getattr(cp.obj, "_last_write", 0.0)
                if stamp and stamp != self.last_cmd_write:
                    self.last_cmd_write = stamp
                    self.trend.command_arrived()
        if dt > 0:
            self.model.step(dt)
            self.trend.record(self.model)
        bacnet_io.update_monitors(self.model, self.monitors)
        self._log_changes()

    def _log_changes(self) -> None:
        m = self.model
        for line in m.events[self._seen_events:]:
            self.event(re.sub(r"^\s*[\d.]+ s\s+", "", line))
        self._seen_events = len(m.events)
        watched = {f"input {d.name}": m.inputs[d.name] for d in m.INPUTS if d.kind == "binary"}
        watched.update({d.name: m.signals[d.name] for d in m.SIGNALS if d.kind == "binary"})
        for k, v in watched.items():
            if k in self._watch and self._watch[k] != v:
                extra = ""
                if k.startswith("input "):
                    for cp in self.commands:
                        if cp.input == k[6:]:
                            pr = bacnet_io.priority_summary(cp.obj)["active_priority"]
                            extra = f" ({cp.name} @ priority {pr})" if pr else f" ({cp.name} relinquished)"
                self.event(f"{k} -> {'ON' if v else 'OFF'}{extra}")
            self._watch[k] = v

    def state(self) -> Dict[str, Any]:
        m = self.model
        return {
            "page": {**m.page_spec(), "trip_field": m.TRIP_FIELD},
            "tiles": m.tiles(),
            "table": m.side_table(),
            "unit": {"name": self.name, "type": m.TYPE, "scenario": getattr(m, "title", m.TYPE), "description": m.DESCRIPTION,
                     "device_instance": int(self.cfg["device_instance"]), "address": self.address,
                     "sim_time": round(m.sim_time, 2)},
            "loop": m.loop(),
            "signals": m.signals,
            "inputs": m.inputs,
            "params": m.p,
            "param_info": [{"name": k, "label": i.label, "group": i.group, "units": i.units, "minimum": i.minimum,
                            "maximum": i.maximum, "choices": i.choices, "value": v} for k, i, v in m.param_items()],
            "conditions": m.CONDITIONS,
            "faults": [{"name": f.name, "label": f.label, "group": f.group, "kind": f.kind,
                        "active": m.faults[f.name].active, "value": m.faults[f.name].value} for f in m.FAULTS],
            "actions": m.ACTIONS,
            "boxes": m.box_table() if hasattr(m, "box_table") else [],
            "commands": [{"name": c.name, "object": bacnet_io.objid_text(c.objid), "input": c.input,
                          **bacnet_io.priority_summary(c.obj)} for c in self.commands],
            "monitor": [{"name": p.name, "object": bacnet_io.objid_text(p.objid), "signal": p.signal,
                         "value": m.signals[p.signal]} for p in self.monitors],
            "controller": self.link.snapshot(),
            "events": list(self.events)[:50],
            "scenario_path": self.scenario_path,
            "mark": {"t": self.trend.mark_t, "label": self.trend.mark_label},
        }


class Host:
    def __init__(self, cfg: Dict[str, Any], demo: bool = False, demo_controllers: bool = True):
        self.cfg = cfg
        self.demo = demo
        h = cfg["host"]
        self.name = h["name"]
        self.ip_network = int(h["ip_network"])
        self.virtual_network = int(h["virtual_network"])
        self.speed = float(h.get("speed", 1.0))
        if self.speed != 1.0 and not demo:
            raise SystemExit("host.speed must be 1.0 with a real controller in the loop; use --demo to run faster")
        self.tick_s = float(h.get("tick", 0.02))       # wall-clock wake-up; physics steps are fixed 50 ms
        self.paused = False
        self.directory = bacnet_io.NameDirectory()
        self.sim_time = 0.0

        self.vlan_name = f"vlan{self.virtual_network}"
        bacnet_io.make_virtual_network(self.vlan_name)
        if demo:
            bacnet_io.make_virtual_network(DEMO_LAN)
        self.router = bacnet_io.build_router(h, self.vlan_name, DEMO_LAN if demo else None)
        self.units: List[UnitSim] = [UnitSim(inst, self) for inst in cfg["instances"]]
        self.mocks = self._build_demo_controllers() if (demo and demo_controllers) else []

    def unit(self, name: Optional[str] = None) -> UnitSim:
        if not name:
            return self.units[0]
        for u in self.units:
            if u.name == name:
                return u
        raise KeyError(name)

    def _build_demo_controllers(self):
        from .mockalc import MockController, PidDemoLogic

        mocks = []
        for i, unit in enumerate(self.units):
            dev = unit.link.device_instance or 240000 + int(unit.cfg["mac"])
            port = bacnet_io.virtual_port(1, DEMO_LAN, self.ip_network, 0x10 + i)
            mock = MockController(dev, port, name=f"CTRL-DEMO-{dev}")
            mock.unit = unit
            mocks.append(mock)
            self._demo_logic(mock, unit)
        return mocks

    def sync_demo(self, unit: "UnitSim") -> None:
        """After a scenario switch: the demo controller gets the new points and PID settings."""
        for mock in self.mocks:
            if getattr(mock, "unit", None) is unit:
                self._demo_logic(mock, unit)

    def _demo_logic(self, mock, unit: "UnitSim") -> None:
        from .mockalc import PidDemoLogic

        for pt in unit.link.points:
            mock.add_point(pt.object_name, pt.demo_object, unit.model.signal_def(pt.signal).units)
        d = unit.cfg.get("demo") or {}
        pid = MockPid(kp=float(d.get("kp", 60)), ti_s=float(d.get("ti_s", 30)), td_s=float(d.get("td_s", 0)),
                      interval_s=float(d.get("interval_s", 1.0)), out_min=float(d.get("out_min", 0.0)),
                      reverse=bool(d.get("reverse", True)),
                      rate_up=float(d.get("rate_up", 0.0)), rate_down=float(d.get("rate_down", 0.0)))
        pid.reset()
        mock.period = pid.interval_s / self.speed
        names = {pt.signal: pt.object_name for pt in unit.link.points if pt.object_name}
        status = d.get("status_signal", "sf_status")
        mock.logics[:] = [PidDemoLogic(mock, int(unit.cfg["device_instance"]), float(d.get("setpoint", 1.5)),
                                       pid, pv_object=names.get(unit.model.PV, unit.model.PV),
                                       status_object=names.get(status, status), label=unit.name)]

    async def announce(self) -> None:
        try:
            await self.router.nse.i_am_router_to_network()
        except Exception as err:  # pragma: no cover - informational only
            log.warning("router announcement failed: %s", err)

    async def run(self) -> None:
        await asyncio.sleep(0.2)
        await self.announce()
        tasks = [asyncio.create_task(u.link.run()) for u in self.units]
        tasks += [asyncio.create_task(m.run()) for m in self.mocks]
        last = time.monotonic()
        try:
            while True:
                await asyncio.sleep(self.tick_s)
                now = time.monotonic()
                dt = 0.0 if self.paused else (now - last) * self.speed
                last = now
                self.step(min(dt, 5.0))          # a stall longer than 5 s is not replayed
        finally:
            for t in tasks:
                t.cancel()

    def step(self, dt: float) -> None:
        self.sim_time += dt
        for u in self.units:
            try:
                u.step(dt)
            except Exception:
                log.exception("%s: simulation step failed", u.name)

    def close(self) -> None:
        for u in self.units:
            u.close()
        for m in self.mocks:
            m.app.close()
        self.router.close()
        bacnet_io.release_virtual_network(self.vlan_name)
        if self.demo:
            bacnet_io.release_virtual_network(DEMO_LAN)

    def host_state(self) -> Dict[str, Any]:
        h = self.cfg["host"]
        return {"name": self.name, "device_instance": int(h["device_instance"]),
                "address": "in-process demo network" if self.demo else h.get("address"),
                "ip_network": self.ip_network, "virtual_network": self.virtual_network,
                "speed": self.speed, "paused": self.paused, "demo": self.demo,
                "units": [u.name for u in self.units],
                "demo_controllers": [m.snapshot() for m in self.mocks]}


def normalize_address(text: str) -> str:
    """'192.168.10.60' -> '192.168.10.60/24'; checks the IP, mask and optional :port."""
    text = text.strip()
    ip, _, port = text.partition(":")
    ip, slash, mask = ip.partition("/")
    parts = ip.split(".")
    if len(parts) != 4 or not all(p.isdigit() and 0 <= int(p) <= 255 for p in parts):
        raise SystemExit(f"--address: {text!r} is not an IPv4 address, e.g. 192.168.10.60/24")
    if slash and not (mask.isdigit() and 8 <= int(mask) <= 30):
        raise SystemExit(f"--address: mask /{mask} must be 8-30, e.g. 192.168.10.60/24")
    if port and not (port.isdigit() and 1 <= int(port) <= 65535):
        raise SystemExit(f"--address: port {port!r} is not a UDP port")
    return f"{ip}/{mask or 24}" + (f":{port}" if port else "")


def apply_overrides(cfg: Dict[str, Any], args: argparse.Namespace) -> Dict[str, Any]:
    h = cfg["host"]
    if getattr(args, "address", None):
        h["address"] = normalize_address(args.address)
    if getattr(args, "ip_network", None) is not None:
        if not 1 <= args.ip_network <= 65534 or args.ip_network == int(h["virtual_network"]):
            raise SystemExit(f"--ip-network must be 1-65534 and not the virtual network {h['virtual_network']}")
        h["ip_network"] = args.ip_network
    if not getattr(args, "demo", False) and not h.get("address"):
        raise SystemExit("give this PC's IP address: --address 192.168.x.y/24 (or run with --demo)")
    if args.speed is not None:
        if not args.demo and args.speed != 1.0:
            raise SystemExit("--speed needs --demo: with a real controller the physics runs in real time")
        h["speed"] = args.speed
    if args.web_port is not None:
        cfg.setdefault("web", {})["port"] = args.web_port
    for item in args.controller or []:
        name, _, dev = item.partition("=")
        if not dev and name.isdigit():
            if len(cfg["instances"]) != 1:
                raise SystemExit("--controller: this host has several instances; use NAME=DEVICE_ID")
            name, dev = cfg["instances"][0]["name"], name
        matches = [i for i in cfg["instances"] if i["name"] == name]
        if not matches or not dev.isdigit():
            raise SystemExit(f"--controller expects NAME=DEVICE_ID with a known instance name, got {item!r}")
        matches[0].setdefault("controller", {})["device_instance"] = int(dev)
    for item in args.scenario or []:
        name, _, path = item.partition("=")
        matches = [i for i in cfg["instances"] if i["name"] == name]
        if not matches or not path:
            raise SystemExit(f"--scenario expects NAME=PATH with a known instance name, got {item!r}")
        matches[0]["scenario"] = path
    return cfg


async def amain(args: argparse.Namespace) -> None:
    from .web import start_web

    cfg = apply_overrides(load_host_config(args.config), args)
    host = Host(cfg, demo=args.demo)
    web_cfg = cfg.get("web", {}) or {}
    port = int(web_cfg.get("port", 8080))
    await start_web(host, web_cfg.get("host", "0.0.0.0"), port)
    log.info("%s: router device %s on %s, IP network %s -> virtual network %s; %d instance(s); web :%d",
             host.name, cfg["host"]["device_instance"], "demo network" if args.demo else cfg["host"]["address"],
             host.ip_network, host.virtual_network, len(host.units), port)
    for u in host.units:
        u.event(f"started as device {u.cfg['device_instance']} at {u.address}, scenario "
                f"'{getattr(u.model, 'title', u.model.TYPE)}'; writing to controller {u.link.device_instance}")
    try:
        await host.run()
    finally:
        host.close()


def main() -> None:
    ap = argparse.ArgumentParser(description="PID loop tuning simulator host")
    ap.add_argument("config", help="host YAML file")
    ap.add_argument("--address", help="this PC's IP address, e.g. 192.168.10.60/24 (required unless --demo)")
    ap.add_argument("--ip-network", type=int, help="BACnet network number of the PC's IP network (as in WebCTRL)")
    ap.add_argument("--controller", action="append", metavar="[NAME=]ID", help="the bench controller's device instance")
    ap.add_argument("--scenario", action="append", metavar="NAME=PATH", help="scenario YAML for an instance")
    ap.add_argument("--web-port", type=int)
    ap.add_argument("--speed", type=float, help="time acceleration (demo only)")
    ap.add_argument("--demo", action="store_true", help="no network: in-process mock controller running a PID")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(name)s %(levelname)s %(message)s")
    try:
        asyncio.run(amain(args))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
