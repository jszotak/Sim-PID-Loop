"""
Trend buffer for the web page and CSV export.

- One sample every SAMPLE_S of simulated time (5 per second), up to 30 min.
- Each sample carries a sequence number so the page fetches only what's new.
- `cmd` marks samples where a speed command write arrived from the controller
  since the previous sample, so the page can show the PID's execution rate
  against the process.
- A "mark" is where tuning scores start: a reset, a setpoint change, or a
  disturbance. Scores run from the latest mark.
- Saved runs keep the samples after a mark so a later run can be overlaid on
  them (before / after a tuning change).
"""

from __future__ import annotations

import csv
import io
from collections import deque
from typing import Any, Deque, Dict, List, Optional

from .metrics import response_scores

SAMPLE_S = 0.2
KEEP_S = 30 * 60
FIELDS = ["t", "pv", "true", "sp", "out", "speed", "cfm", "demand", "discharge", "satisfied", "gain", "hs_ok",
          "running", "cmd"]
MAX_SAVED = 6


class Trend:
    def __init__(self) -> None:
        self.samples: Deque[Dict[str, Any]] = deque(maxlen=int(KEEP_S / SAMPLE_S))
        self.seq = 0
        self.next_t = 0.0
        self.mark_t = 0.0
        self.mark_label = "reset"
        self.saved: List[Dict[str, Any]] = []
        self._cmd_pending = False
        self._last_sp: Optional[float] = None

    def clear(self) -> None:
        self.samples.clear()
        self.next_t = 0.0
        self.mark(0.0, "reset")
        self._last_sp = None

    def command_arrived(self) -> None:
        self._cmd_pending = True

    def mark(self, t: float, label: str) -> None:
        self.mark_t = t
        self.mark_label = label

    def record(self, model) -> None:
        """Called after each model step; samples on the SAMPLE_S grid."""
        t = model.sim_time
        if t + 1e-9 < self.next_t:
            return
        self.next_t = (int(t / SAMPLE_S + 1e-6) + 1) * SAMPLE_S
        s = model.signals
        loop = model.loop()
        sp = loop["setpoint"]
        if sp is not None and self._last_sp is not None and abs(sp - self._last_sp) > 1e-6:
            self.mark(t, f"setpoint {self._last_sp:g} -> {sp:g} in.")
        self._last_sp = sp
        self.seq += 1
        self.samples.append({
            "seq": self.seq, "t": round(t, 2), "pv": s.get("duct_static"), "true": s.get("duct_static_actual"),
            "sp": sp, "out": round(float(loop["output"] or 0.0), 2), "speed": s.get("sf_speed"),
            "cfm": s.get("sf_cfm"), "demand": s.get("vav_demand_cfm"), "discharge": s.get("discharge_static"),
            "satisfied": s.get("boxes_satisfied"), "gain": s.get("process_gain"), "hs_ok": s.get("hi_static"),
            "running": s.get("sf_status"), "cmd": self._cmd_pending,
        })
        self._cmd_pending = False

    def since(self, seq: int) -> List[Dict[str, Any]]:
        if not self.samples or seq >= self.seq:
            return []
        first = self.samples[0]["seq"]
        start = max(0, seq + 1 - first)
        return list(self.samples)[start:]

    def after_mark(self) -> List[Dict[str, Any]]:
        return [x for x in self.samples if x["t"] >= self.mark_t - 1e-9]

    def scores(self, sp: Optional[float] = None) -> Dict[str, Any]:
        pts = self.after_mark()
        if sp is None:
            sp = next((x["sp"] for x in reversed(pts) if x["sp"] is not None), None)
        if sp is None or len(pts) < 2:
            return {"setpoint": sp, "mark_t": self.mark_t, "mark": self.mark_label, "scores": None}
        start_pv = 0.0 if self.mark_label == "reset" else pts[0]["pv"]
        sc = response_scores([(x["t"], x["pv"]) for x in pts], sp, start_pv=start_pv)
        cmd_t = [x["t"] for x in pts if x["cmd"]]
        interval = (cmd_t[-1] - cmd_t[0]) / (len(cmd_t) - 1) if len(cmd_t) > 2 else None
        return {"setpoint": sp, "mark_t": self.mark_t, "mark": self.mark_label, "duration_s": pts[-1]["t"] - pts[0]["t"],
                "peak_pv": max(x["pv"] for x in pts), "peak_discharge": max(x["discharge"] for x in pts),
                "cmd_interval_s": interval, "scores": sc}

    def save_run(self, name: str) -> Dict[str, Any]:
        pts = self.after_mark()
        run = {"name": name or f"Run {len(self.saved) + 1}", "mark": self.mark_label,
               "samples": [{"t": round(x["t"] - self.mark_t, 2), "pv": x["pv"], "out": x["out"], "sp": x["sp"]}
                           for x in pts],
               "scores": self.scores()}
        self.saved.append(run)
        del self.saved[:-MAX_SAVED]
        return run

    def csv_text(self) -> str:
        buf = io.StringIO()
        w = csv.DictWriter(buf, fieldnames=FIELDS, extrasaction="ignore")
        w.writeheader()
        for x in self.samples:
            w.writerow(x)
        return buf.getvalue()
