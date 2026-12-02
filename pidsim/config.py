# Copied from jason21psu-star/building_simulator @ 5dae180 (hvacsim/config.py).
# Changes: an instance names a scenario YAML (`scenario:`) instead of only equipment.type; plants removed.
"""
Load a simulator host config.

A host is one machine / one IP address.  It runs a BACnet router to a virtual
network, and every equipment instance is its own BACnet device on that
virtual network.

    host:       router device, IP address, network numbers, speed
    web:        web page port
    instances:  list of equipment instances; each normally references a
                template (shared points list) and overrides what differs

Template strings may contain {placeholders} filled from the instance's
`vars` plus {name}, {mac} and {device_instance}.  For example
`object_name: "fan_amps_{n}"` with `vars: {n: 2}` becomes `fan_amps_2`.
"""

from __future__ import annotations

import copy
import string
from pathlib import Path
from typing import Any, Dict, List

import yaml

LIST_KEYS = ("commands", "monitor")


class ConfigError(ValueError):
    pass


def _deep_merge(base: Dict[str, Any], over: Dict[str, Any]) -> Dict[str, Any]:
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


class _Vars(dict):
    def __missing__(self, key):
        raise ConfigError(f"template placeholder {{{key}}} has no value; add it to the instance's vars")


def _substitute(obj: Any, values: Dict[str, Any]) -> Any:
    if isinstance(obj, str):
        if "{" not in obj:
            return obj
        result = string.Formatter().vformat(obj, (), _Vars(values))
        # keep numbers numeric when the whole string was a placeholder
        if obj.strip().startswith("{") and obj.strip().endswith("}") and result.lstrip("-").isdigit():
            return int(result)
        return result
    if isinstance(obj, list):
        return [_substitute(x, values) for x in obj]
    if isinstance(obj, dict):
        return {k: _substitute(v, values) for k, v in obj.items()}
    return obj


def load_host_config(path: str) -> Dict[str, Any]:
    path_obj = Path(path)
    cfg = yaml.safe_load(path_obj.read_text()) or {}
    if "host" not in cfg or "instances" not in cfg:
        raise ConfigError(f"{path}: needs 'host' and 'instances' sections")
    cfg["instances"] = [resolve_instance(inst, path_obj.parent, i) for i, inst in enumerate(cfg["instances"])]
    validate(cfg)
    return cfg


def resolve_instance(inst: Dict[str, Any], base_dir: Path, index: int) -> Dict[str, Any]:
    inst = dict(inst)
    merged: Dict[str, Any] = {}
    if "template" in inst:
        tpath = (base_dir / inst.pop("template")).resolve()
        merged = yaml.safe_load(tpath.read_text()) or {}
        merged["_template"] = str(tpath)
    # list sections given on the instance replace the template's list; add_<key> appends to it
    for key in LIST_KEYS:
        if key in inst:
            merged[key] = inst.pop(key)
    for key in ("commands", "monitor"):
        if f"add_{key}" in inst:
            merged[key] = list(merged.get(key) or []) + list(inst.pop(f"add_{key}") or [])
    ctl = inst.get("controller")
    if isinstance(ctl, dict) and "add_writes" in ctl:
        ctl = dict(ctl)
        extra = list(ctl.pop("add_writes") or [])
        inst["controller"] = ctl
        merged.setdefault("controller", {})
        merged["controller"]["writes"] = list(merged["controller"].get("writes") or []) + extra
    merged = _deep_merge(merged, inst)

    if "name" not in merged:
        raise ConfigError(f"instance #{index + 1} needs a name")
    if merged.get("scenario"):
        # the scenario YAML (process physics) is relative to the file that names it
        merged["scenario"] = str((base_dir / merged["scenario"]).resolve())
    merged.setdefault("mac", index + 1)
    if "device_instance" not in merged:
        raise ConfigError(f"instance {merged['name']} needs a device_instance")
    values = {
        "name": merged["name"],
        "mac": merged["mac"],
        "device_instance": merged["device_instance"],
        **(merged.get("vars") or {}),
    }
    return _substitute(merged, values)


def validate(cfg: Dict[str, Any]) -> None:
    host = cfg["host"]
    for key in ("name", "device_instance", "ip_network", "virtual_network"):   # address: may come from --address
        if key not in host:
            raise ConfigError(f"host.{key} is required")
    if int(host["ip_network"]) == int(host["virtual_network"]):
        raise ConfigError("host.ip_network and host.virtual_network must be different network numbers")
    for key in ("ip_network", "virtual_network"):
        if not 1 <= int(host[key]) <= 65534:
            raise ConfigError(f"host.{key} must be 1-65534")

    seen_names, seen_dev, seen_mac = set(), {int(host["device_instance"])}, set()
    insts: List[Dict[str, Any]] = cfg["instances"]
    if not insts:
        raise ConfigError("at least one instance is required")
    for inst in insts:
        name = inst["name"]
        if name in seen_names:
            raise ConfigError(f"duplicate instance name {name}")
        seen_names.add(name)
        devs = [{"name": name, "device_instance": inst["device_instance"], "mac": inst["mac"]}]
        for d in devs:
            dev, mac = int(d["device_instance"]), int(d["mac"])
            if dev in seen_dev:
                raise ConfigError(f"{d['name']}: device instance {dev} is already used on this host")
            if not 1 <= mac <= 254:
                raise ConfigError(f"{d['name']}: mac must be 1-254")
            if mac in seen_mac:
                raise ConfigError(f"{d['name']}: mac {mac} is already used on this host")
            seen_dev.add(dev)
            seen_mac.add(mac)
        if not inst.get("scenario"):
            raise ConfigError(f"{name}: scenario (a scenario YAML file) is required")
        ctl = inst.get("controller") or {}
        if ctl.get("writes") and "device_instance" not in ctl:
            raise ConfigError(f"{name}: controller.device_instance is required when controller.writes are configured")
        for w in ctl.get("writes", []) or []:
            if not (w.get("object_name") or w.get("object")):
                raise ConfigError(f"{name}: controller write for {w.get('signal')} needs object_name or object")


def scenario_template(scenario_path: str) -> str | None:
    """The points template a scenario YAML names (`template:`, relative to the scenario file), or None."""
    path = Path(scenario_path)
    cfg = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    tpl = cfg.get("template") if isinstance(cfg, dict) else None
    return str((path.parent / tpl).resolve()) if tpl else None


# controller settings that belong to the bench (command line / host file), not to a scenario's points
BENCH_CONTROLLER_KEYS = ("device_instance", "address", "enabled")


def with_template(inst: Dict[str, Any], template_path: str) -> Dict[str, Any]:
    """
    The instance with another points template: the template's commands,
    monitor points, controller writes and demo settings replace the current
    ones; the bench settings (device instance, MAC, controller device and
    address, vars) stay. Used when the instructor switches to a scenario that
    needs different points.
    """
    tpath = Path(template_path).resolve()
    tpl = yaml.safe_load(tpath.read_text(encoding="utf-8")) or {}
    values = {"name": inst["name"], "mac": inst["mac"], "device_instance": inst["device_instance"],
              **(inst.get("vars") or {})}
    tpl = _substitute(tpl, values)
    out = {k: v for k, v in inst.items() if k not in ("commands", "monitor", "demo", "model_name", "description")}
    for key in ("commands", "monitor", "demo", "model_name", "description"):
        if key in tpl:
            out[key] = copy.deepcopy(tpl[key])
    bench = {k: v for k, v in (inst.get("controller") or {}).items() if k in BENCH_CONTROLLER_KEYS}
    out["controller"] = {**copy.deepcopy(tpl.get("controller") or {}), **bench}
    out["_template"] = str(tpath)
    return out
