#!/usr/bin/env python3
"""
Run a scenario with the mock PID instead of a real controller: no BACnet,
faster than real time. For checking the physics and trying tunings.

    python tools/run_offline.py configs/scenarios/ahu_startup_static.yaml --sp 1.5 --kp 20 --ti 60 --minutes 10
    python tools/run_offline.py ... --csv run.csv        # write the trend
    python tools/run_offline.py ... --hold 75            # open loop: fixed speed command, no PID
    python tools/run_offline.py configs/scenarios/hw_converter_oversized.yaml --sp 140 --kp 1 --ti 60 --out-min 17

The fan (or HW pump) is started at t = 0. The PID is enabled once the fan proves
(sf_status), unless --pid-before-status, which leaves it running with the fan
off (the integral windup case).
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from pidsim.metrics import response_scores  # noqa: E402
from pidsim.mockpid import MockPid  # noqa: E402
from pidsim.scenarios import load_scenario  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario")
    ap.add_argument("--sp", type=float, default=1.5)
    ap.add_argument("--kp", type=float, default=20.0, help="%% output per in. of error")
    ap.add_argument("--ti", type=float, default=60.0, help="integral time, s (0 = none)")
    ap.add_argument("--td", type=float, default=0.0, help="derivative time, s")
    ap.add_argument("--interval", type=float, default=1.0, help="PID execution interval, s")
    ap.add_argument("--no-anti-windup", action="store_true")
    ap.add_argument("--out-min", type=float, default=0.0, help="PID output low limit, %%")
    ap.add_argument("--pid-before-status", action="store_true", help="run the PID before the fan proves")
    ap.add_argument("--hold", type=float, help="open loop: fixed speed command %%")
    ap.add_argument("--minutes", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--csv", help="write the trend (0.5 s samples) to this file")
    ap.add_argument("--set", action="append", default=[], metavar="PARAM=VALUE", help="override a scenario parameter")
    args = ap.parse_args()

    overrides = {}
    for kv in args.set:
        k, v = kv.split("=", 1)
        overrides[k] = v
    sc = load_scenario(args.scenario, seed=args.seed, **overrides)
    pid = MockPid(kp=args.kp, ti_s=args.ti, td_s=args.td, interval_s=args.interval, out_min=args.out_min,
                  anti_windup=not args.no_anti_windup, run_while_disabled=args.pid_before_status,
                  reverse=not getattr(sc, "DIRECT_ACTING", False))
    start = next(d.name for d in sc.INPUTS if d.kind == "binary")          # sf_ss / hwp_ss
    status = {"sf_ss": "sf_status", "hwp_ss": "hwp_status", "plant_en": "chwp_status", "rlf_ss": "rlf_status"}[start]
    sc.set_input(start, True)
    sc.set_input("loop_sp", args.sp)
    extra = [f for f, _ in sc.TREND_FIELDS]
    sig = dict(sc.TREND_FIELDS)

    h = sc.STEP_S
    rows = []
    samples = []
    t = 0.0
    next_sample = 0.0
    start_pv = sc.signals[sc.PV]
    while t < args.minutes * 60.0 - 1e-9:
        pv = sc.signals[sc.PV]
        if args.hold is not None:
            out = args.hold
        else:
            out = pid.step(h, pv, args.sp, enabled=bool(sc.signals[status]))
        sc.set_input(sc.OUTPUT, out)
        sc.step(h)
        t = sc.sim_time
        if t >= next_sample - 1e-9:
            next_sample += 0.5
            s = sc.signals
            samples.append((t, s[sc.PV]))
            row = {"t": round(t, 2), "sp": args.sp, "pv": s[sc.PV], "true": s.get(sc.TRUE_SIGNAL), "out": round(out, 2)}
            row.update({f: s[sig[f]] for f in extra})
            rows.append(row)

    if args.csv:
        with open(args.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)

    u = sc.PV_UNITS
    sc_ = response_scores(samples, args.sp, start_pv=start_pv, band_min=sc.SCORE_BAND_MIN)
    fmt = lambda v, d=1: "-" if v is None else f"{v:.{d}f}"  # noqa: E731
    print(f"{sc.title}: SP {args.sp} {u}, Kp {args.kp}, Ti {args.ti} s, Td {args.td} s, interval {args.interval} s"
          + (f", output low limit {args.out_min} %" if args.out_min else ""))
    print(f"  rise {fmt(sc_['rise_s'])} s, overshoot {fmt(sc_['overshoot_pct'])} %, settle {fmt(sc_['settle_s'])} s, "
          f"IAE {fmt(sc_['iae'], 0)}, period {fmt(sc_['period_s'])} s")
    late = [r["pv"] for r in rows if r["t"] > rows[-1]["t"] / 2]
    peaks = ", ".join(
        f"{'lowest' if mode and mode[0] == 'min' else 'peak'} {f} "
        f"{(min if mode and mode[0] == 'min' else max)(r[f] for r in rows if r.get(f) is not None):.2f}"
        for f, _key, *mode in sc.PEAKS)
    print(f"  peak PV {max(r['pv'] for r in rows):.2f} {u}, {peaks}; second half {min(late):.2f} to {max(late):.2f} {u}")
    for line in sc.events:
        print("  " + line)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
