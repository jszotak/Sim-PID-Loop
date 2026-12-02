"""tools/run_offline.py runs every scenario file (a short smoke run each)."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
FILES = sorted((ROOT / "configs" / "scenarios").glob("*.yaml"))


@pytest.mark.parametrize("path", FILES, ids=[p.stem for p in FILES])
def test_run_offline_runs_every_scenario(path):
    r = subprocess.run([sys.executable, str(ROOT / "tools" / "run_offline.py"), str(path), "--minutes", "0.5",
                        "--kp", "1", "--ti", "60"], capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, r.stderr[-2000:]
    assert "rise" in r.stdout
