"""
Scenario registry and the scenario YAML loader.

A scenario file:

    scenario: ahu_startup_static          # registered scenario type
    title: AHU start-up, duct static
    description: ...
    vav_schedule: ../vav_schedule.csv     # relative to this file
    params: { demand_pct: 75, accel_s: 30 }
    initial: { sf_ss: false }             # inputs at reset
    timeline:                             # scripted events, seconds after reset
      - { at: 600, set_demand: 50 }
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict

import yaml

from .ahu_startup_static import AhuStartupStatic
from .base import Scenario
from .hw_converter import HwConverter
from .economizer_mat import EconomizerMat
from .min_flow_bypass import MinFlowBypass
from .building_static import BuildingStatic
from .dat_chw_valve import DatChwValve

REGISTRY = {cls.TYPE: cls for cls in (AhuStartupStatic, HwConverter, EconomizerMat, MinFlowBypass, BuildingStatic, DatChwValve)}


def load_scenario(path: str | Path, seed: int | None = None, **param_overrides: Any) -> Scenario:
    path = Path(path)
    cfg: Dict[str, Any] = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    kind = cfg.get("scenario")
    if kind not in REGISTRY:
        raise ValueError(f"{path}: unknown scenario {kind!r} (have {sorted(REGISTRY)})")
    params = dict(cfg.get("params") or {})
    if cfg.get("vav_schedule"):
        params["vav_schedule"] = str((path.parent / cfg["vav_schedule"]).resolve())
    params.update(param_overrides)
    sc = REGISTRY[kind](params, seed=seed, timeline=cfg.get("timeline"))
    sc.title = cfg.get("title", kind)
    sc.initial = dict(cfg.get("initial") or {})
    for k, v in sc.initial.items():
        sc.set_input(k, v)
    return sc


__all__ = ["REGISTRY", "Scenario", "load_scenario", "AhuStartupStatic", "HwConverter", "EconomizerMat", "MinFlowBypass", "BuildingStatic", "DatChwValve"]
