"""
VAV schedule: one CSV row per box.

Columns (blank cells keep the default; rows whose tag starts with # are skipped):
  tag               box name (required)
  box_max_cfm       maximum airflow setpoint
  box_min_cfm       minimum airflow setpoint
  trunk_position    where the branch taps the trunk: 0 = at the fan, 1 = far end
  branch_loss_in    branch duct loss at box_max_cfm (in. w.c.)
  open_static_in    inlet static that delivers box_max_cfm fully open
  stroke_s          damper actuator full stroke time
  deadband_pct      box airflow loop deadband, % of setpoint
  demand_factor     this box's share of the scenario demand (1.0 = same as the rest)
  description       free text

Later, a ductwork layout will supply the losses, and the schedule will carry
box sizes and setpoints only.
"""

from __future__ import annotations

import csv
from pathlib import Path
from typing import Any, Dict, List

from .physics.vav_box import VavBox

FLOAT_COLS = {"box_max_cfm", "box_min_cfm", "trunk_position", "branch_loss_in", "open_static_in", "stroke_s",
              "deadband_pct", "demand_factor"}


def load_boxes(path: str | Path, overrides: Dict[str, Any] | None = None) -> List[VavBox]:
    """Boxes from a schedule CSV. overrides apply to every row where the CSV cell is blank."""
    overrides = overrides or {}
    boxes: List[VavBox] = []
    with open(path, newline="", encoding="utf-8") as f:
        for n, row in enumerate(csv.DictReader(f), start=2):
            tag = (row.get("tag") or "").strip()
            if not tag or tag.startswith("#"):
                continue
            kw: Dict[str, Any] = {k: v for k, v in overrides.items()}
            for col, cell in row.items():
                if col is None or col == "tag":
                    continue
                cell = (cell or "").strip()
                if not cell:
                    continue
                if col in FLOAT_COLS:
                    try:
                        kw[col] = float(cell)
                    except ValueError:
                        raise ValueError(f"{path}, line {n}: {col} = {cell!r} is not a number") from None
                elif col == "description":
                    kw[col] = cell
                else:
                    raise ValueError(f"{path}, line {n}: unknown column {col!r}")
            boxes.append(VavBox(tag=tag, **kw))
    if not boxes:
        raise ValueError(f"{path}: no VAV boxes")
    return boxes
