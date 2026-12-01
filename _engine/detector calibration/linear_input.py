#!/usr/bin/env python3
"""
linear_input.py -- drive the MPC320 to EXACTLY LINEAR input states (H and V) and
check how perpendicular the two analysers are.

    python linear_input.py                 # real hardware
    python linear_input.py --b-poles       # also locate the two arm-B poles (second estimate)
    python linear_input.py --park V        # leave the paddles at the V pole when finished
    python linear_input.py --simulate      # dry run against the software model

WHY THE POLES OF ARM A ARE PURELY LINEAR
  Arm A measures s1:  n_A_H = (1 + s1)/2.   n_A_H is at its MAXIMUM only when s1 = +1,
  and s1 = +1 is the single point on the sphere with s2 = s3 = 0, i.e. linear H
  (for fully polarised light).  n_A_H at its MINIMUM  <=>  s1 = -1  <=>  linear V.
  Mid-level (n_A_H = n_A_V, s1 = 0) is NOT linear: it is the whole circle through
  +45, -45, RCP and LCP.  Only the two extremes certify linearity, and only to the
  flatness of the extreme: n = 1 - theta^2/4, so 1 mV off the maximum of a 5.6 V
  signal is up to about 1.5 deg on the sphere (the search stops at ~3 mV: up to ~2.5 deg).

WHAT THE LINEAR STATES ARE USED FOR
  With the input exactly H, an ideal arm B (analyser vector b perpendicular to arm
  A's a) reads exactly 50/50.  A deviation  c = a.b  is the quantity that makes
  s1^2 + s3^2 exceed 1:  rho_max = sqrt(1 + |c|).  It comes from the QWP
  retardance not being 90 deg at your wavelength (first order, c ~ -epsilon) and
  from QWP / PBS misalignment (second order, c ~ (2*delta)^2).

  A QWP fast-axis error delta to FIRST order only rotates the (s2, s3) frame about
  s1, which no pole measurement can see and which does not make rho > 1; it makes
  the reported s3 a mixture of s3 and s2.  That needs a mechanical / free-space
  reference (see README).

OUTPUT  linear_input_log.csv (appended) and a printed summary.
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from datetime import datetime
from typing import Dict, List, Tuple

import cal_common as cc
from cal_common import KEYS, RawLog, RealClock, ReadError, ScopeReader, Tracker, config
from cal_mpc320 import MoveFailed, MpcCalibrator, ResponseError

# pole -> (channel whose NULL is refined first, channel whose MAX is refined second)
POLES = {"H": ("A_V", "A_H"), "V": ("A_H", "A_V"),
         "B_V": ("B_H", "B_V"), "B_H": ("B_V", "B_H")}


def split(v: Dict[str, float], hi: str, lo: str) -> float:
    """(hi - lo)/(hi + lo) after subtracting each channel's configured dark."""
    h = v[hi] - config.CH[hi].v_dark_bg
    l = v[lo] - config.CH[lo].v_dark_bg
    return (h - l) / (h + l)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="Linear (H / V) input states with the MPC320, plus analyser orthogonality",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    cc.add_common_args(ap)
    ap.add_argument("--port", default=None)
    ap.add_argument("--serial", default=None)
    ap.add_argument("--grid", type=int, default=4, help="coarse grid points per paddle")
    ap.add_argument("--range", nargs=2, type=float, default=(0.0, 160.0), metavar=("LO", "HI"))
    ap.add_argument("--velocity", type=int, default=100)
    ap.add_argument("--deltas", default="12,4,1.5,0.5", help="refinement steps, deg")
    ap.add_argument("--polish", default="1.5,0.5,0.25", help="final drift-following steps, deg")
    ap.add_argument("--samples", type=int, default=8, help="readings averaged per channel at a pole")
    ap.add_argument("--settle", type=float, default=0.03)
    ap.add_argument("--b-poles", action="store_true",
                    help="also find the arm-B poles (independent estimate of a.b)")
    ap.add_argument("--park", choices=["H", "V"], default="H",
                    help="pole the paddles are left at when the script ends")
    ap.add_argument("--yes", action="store_true")
    args = ap.parse_args(argv)

    deltas = [float(x) for x in args.deltas.split(",") if x.strip()]
    polish = [float(x) for x in args.polish.split(",") if x.strip()]
    run_id = cc.new_run_id()
    out_dir = cc.Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    print("\n" + "=" * 70 + "\n  Linear input with the MPC320 (arm-A poles)\n" + "=" * 70)

    if args.simulate:
        import sim_hardware
        sim = sim_hardware.make_sim("mpc")
        clock, scope, pc = sim.clock, sim.scope, sim.mpc
        print("  SIMULATION MODE - no hardware is touched.")
    else:
        clock = RealClock()
        scope = cc.connect_scope_hw()
        from mpc320 import PolarizationController
        pc = PolarizationController.connect(args.port, serial=args.serial)
        print(f"  MPC320 connected: {pc.idn}")

    reader = ScopeReader(scope, clock, src_settle=args.src_settle, flush=args.flush,
                         timer=args.measure_timer, scale_rule=args.scale_rule)
    raw = RawLog(out_dir / f"raw_{run_id}_linear.csv", ["paddle1", "paddle2", "paddle3"])
    tracker = Tracker(median=1)
    poles: Dict[str, Tuple[tuple, Dict[str, float]]] = {}
    cal = None
    status = 0
    try:
        reader.configure(args.timebase)
        pc.enable()
        pc.velocity = args.velocity
        pc.check_enabled = False
        pc.move_timeout = 3.0
        start = pc.positions()
        noise = {k: 0.0 for k in KEYS}
        if not args.no_timing_check:
            noise = cc.timing_check(reader)
        if not args.yes and not args.simulate:
            print("\n  The paddles are about to move.  Hands off the paddles, light ON.")
            input("  Press ENTER to start > ")

        cal = MpcCalibrator(pc, reader, tracker, clock, raw, args.range[0], args.range[1],
                            args.settle, noise)
        cal.pos = [start[1], start[2], start[3]]
        cal.t0 = clock.now()

        print(f"\n  coarse scan ({args.grid ** 3} states) ...")
        cal.coarse_scan(args.grid)
        cal.require_response()

        order = ["H", "V"] + (["B_V", "B_H"] if args.b_poles else [])
        for name in order:
            null_ch, max_ch = POLES[name]
            p = cal.refine(null_ch, -1, deltas)                       # sharp null first
            p = cal.refine(max_ch, +1, polish, start=p)               # then its max, warm
            p = cal.goto(p)
            vals = {k: reader.read_avg(k, args.samples, 0.1)[0] for k in KEYS}
            poles[name] = (p, vals)
            print(f"\n  pole {name:<3}  paddles {p[0]:6.2f} {p[1]:6.2f} {p[2]:6.2f} deg   "
                  + "  ".join(f"{config.CH[k].name} {vals[k]:.4f}" for k in KEYS)
                  + f"   (t = {clock.now() - cal.t0:.0f} s)")

        # ---- analyse ---------------------------------------------------------
        D = {n: split(poles[n][1], "B_V", "B_H") for n in ("H", "V")}
        c_a, g_b = 0.5 * (D["H"] - D["V"]), 0.5 * (D["H"] + D["V"])
        print("\n" + "-" * 70)
        print(f"  arm B split at the H pole : {D['H']:+.4f}   at the V pole : {D['V']:+.4f}")
        print(f"    -> a.b = {c_a:+.4f}   (port gain/leakage mismatch of arm B: {g_b:+.4f}, harmless)")
        ests = [c_a]
        if args.b_poles:
            E = {n: split(poles[n][1], "A_H", "A_V") for n in ("B_V", "B_H")}
            c_b = 0.5 * (E["B_V"] - E["B_H"])
            print(f"  arm A split at the B_V pole : {E['B_V']:+.4f}   at the B_H pole : {E['B_H']:+.4f}")
            print(f"    -> a.b = {c_b:+.4f}   (arm A mismatch {0.5 * (E['B_V'] + E['B_H']):+.4f})")
            ests.append(c_b)
        c = sum(ests) / len(ests)
        spread = max(ests) - min(ests)
        print(f"\n  a.b = {c:+.4f}   ({math.degrees(math.asin(max(-1, min(1, c)))):+.2f} deg from perpendicular)"
              f"   largest rho you can see for a fully polarised input: {math.sqrt(1 + abs(c)):.4f}")
        print("  Resolution: each estimate is good to about +/-0.03-0.05 (a pole is flat, so its position is\n"
              "  only known to ~1-3 deg on the sphere).  Repeat the run and average the logged a.b.")
        if len(ests) > 1 and spread > 0.08:
            print(f"  !! the two estimates differ by {spread:.3f}: pole positions drifted or are "
                  "not settled; repeat.")
        if abs(c) < 0.05:
            print("  -> orthogonal within resolution: the QWP retardance / PBS orientation do NOT "
                  "explain rho > 1.\n     Look at calibration (v_max/v_min/dark) next.")
        else:
            print("  -> analysers are not perpendicular.  Likely QWP retardance != 90 deg at your "
                  "wavelength\n     (c ~ -epsilon in rad), or QWP/PBS several degrees off.  This is "
                  "what pushes s1^2+s3^2 above 1.")

        log = out_dir / "linear_input_log.csv"
        new = not log.exists()
        with open(log, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["timestamp", "run_id", "pole", "p1", "p2", "p3"]
                           + [f"V_{k}" for k in KEYS] + ["a_dot_b_est"])
            ts = datetime.now().isoformat(timespec="seconds")
            for n, (p, v) in poles.items():
                w.writerow([ts, run_id, n] + [f"{x:.2f}" for x in p]
                           + [f"{v[k]:.6f}" for k in KEYS] + [f"{c:.5f}"])
        print(f"\n  log -> {log}")

        # ---- park at the requested linear state ---------------------------------
        pp = poles[args.park][0]
        cal.goto(pp)
        print(f"\n  PARKED at the {args.park} pole (linear {args.park}): paddles "
              f"{pp[0]:.2f} / {pp[1]:.2f} / {pp[2]:.2f} deg.")
        print("  Fibre drift moves the state ~0.1-0.2 deg/s on the sphere: re-run (or run the "
              "polish step) before a measurement\n  that needs exact linearity.")
    except KeyboardInterrupt:
        print("\n  interrupted.")
        status = 130
    except (ReadError, MoveFailed, ResponseError) as exc:
        print(f"\n  FAILED: {exc}")
        status = 2
    finally:
        try:
            pc.stop_all()
        except Exception:
            pass
        raw.close()
        reader.restore()
        for dev in (pc, scope):
            try:
                dev.close()
            except Exception:
                pass
    return status


if __name__ == "__main__":
    sys.exit(main())
