#!/usr/bin/env python3
"""
hwp_sweep_log.py -- log the four photodiodes while you step the free-space HWP,
and compute the arm-B imbalance D and arm-A s1 for the QWP-alignment check.

    python hwp_sweep_log.py                        # 0..90 deg in 5 deg steps (19 points)
    python hwp_sweep_log.py --step 10              # coarser
    python hwp_sweep_log.py --start 0 --stop 90 --step 7.5 --samples 12
    python hwp_sweep_log.py --dark-scan            # re-measure v_dark_bg first (beam blocked)
    python hwp_sweep_log.py --simulate             # dry run, no hardware

PROCEDURE
  1. Input light linear (input-side QWP removed or left alone: a HWP keeps whatever
     ellipticity the light has, and the fit below tolerates a constant ellipticity).
  2. At each prompt turn the HWP to the angle shown (or type the angle you actually
     read from the mount), press ENTER.  The script averages --samples readings of
     every photodiode (about 2 s) and writes the row immediately.
  3. 0 -> 90 deg of HWP is one full turn of the state round the sphere (the sphere
     angle is 4 x the HWP angle), so the last point repeats the first: their difference
     is a free drift check.

WHAT IS LOGGED  (one row per angle, polarimeter-compatible definitions)
  hwp_deg, timestamp, raw volts + std for 4 channels, n for 4 channels (calibration.normalise,
  i.e. exactly what main.py uses, incl. a session dark scan if you ran one),
      s1 = (n_A_H - n_A_V) / (n_A_H + n_A_V)
      D  = (n_B_H - n_B_V) / (n_B_H + n_B_V)
  plus sumA, sumB, and main.py's s3.

FIT (printed + hwp_sweep_fits.csv)
  With theta = 4 x HWP angle:  s1 = c1 + A cos(theta - phi)  and
  D = c0 + p cos(theta - phi) + q sin(theta - phi)
     c0 : constant      = port-gain mismatch of arm B + any constant input ellipticity (harmless)
     p  : in phase with s1  ~ a.b  (QWP retardance != 90 deg, etc.)  -> makes s1^2+s3^2 > 1
     q  : in QUADRATURE with s1 ~ A sin(2 delta)  -> QWP fast-axis error delta from 45 deg
  The sign of q only tells the direction; find it by turning the QWP a little and seeing
  whether |q| shrinks.  Aim for |q|/A below about 0.02 (delta < 0.6 deg).

The calibration constants (v_max / v_min) are those in config.py -- stale ones make n leave
[0, 1]; the script warns when that happens.
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from datetime import datetime
from typing import Dict, List, Optional, Sequence, Tuple

import cal_common as cc
from cal_common import KEYS, RealClock, ReadError, ScopeReader, config
import calibration


# ---------------------------------------------------------------- maths -----

def _solve3(a: List[List[float]], b: List[float]) -> List[float]:
    """Gaussian elimination, 3x3."""
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for i in range(3):
        piv = max(range(i, 3), key=lambda r: abs(m[r][i]))
        if abs(m[piv][i]) < 1e-12:
            raise ValueError("singular fit (angles do not cover enough of the circle)")
        m[i], m[piv] = m[piv], m[i]
        for r in range(3):
            if r != i:
                f = m[r][i] / m[i][i]
                m[r] = [x - f * y for x, y in zip(m[r], m[i])]
    return [m[i][3] / m[i][i] for i in range(3)]


def fit_sinusoid(theta: Sequence[float], y: Sequence[float]) -> Tuple[float, float, float, float]:
    """y ~ c + a cos(theta) + b sin(theta).  Returns (c, a, b, rms residual)."""
    rows = [(1.0, math.cos(t), math.sin(t)) for t in theta]
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(3)] for i in range(3)]
    aty = [sum(r[i] * yy for r, yy in zip(rows, y)) for i in range(3)]
    c, a, b = _solve3(ata, aty)
    res = [yy - (c + a * math.cos(t) + b * math.sin(t)) for t, yy in zip(theta, y)]
    return c, a, b, math.sqrt(sum(r * r for r in res) / max(1, len(res)))


def analyse(hwp: Sequence[float], s1: Sequence[float], D: Sequence[float]) -> Dict[str, float]:
    th = [math.radians(4.0 * h) for h in hwp]
    c1, a1, b1, r1 = fit_sinusoid(th, s1)
    A = math.hypot(a1, b1)
    phi = math.atan2(b1, a1)
    c0, a2, b2, r2 = fit_sinusoid(th, D)
    p = a2 * math.cos(phi) + b2 * math.sin(phi)
    q = -a2 * math.sin(phi) + b2 * math.cos(phi)
    delta = 0.5 * math.degrees(math.asin(max(-1.0, min(1.0, q / A)))) if A > 0.2 else float("nan")
    return dict(c1=c1, A=A, phi_deg=math.degrees(phi), c0=c0, p=p, q=q,
                delta_deg=delta, rms_s1=r1, rms_D=r2)


# ----------------------------------------------------------------- main -----

def angles_from(args) -> List[float]:
    if args.angles:
        return [float(x) for x in args.angles.split(",") if x.strip()]
    out, x = [], args.start
    while x <= args.stop + 1e-9:
        out.append(round(x, 4))
        x += args.step
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="Log the 4 photodiodes vs free-space HWP angle; compute D and s1",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    cc.add_common_args(ap)
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--stop", type=float, default=90.0)
    ap.add_argument("--step", type=float, default=5.0, help="HWP step, degrees (5-10 recommended)")
    ap.add_argument("--angles", default=None, help="explicit comma list of HWP angles; overrides start/stop/step")
    ap.add_argument("--samples", type=int, default=8, help="readings averaged per channel per angle")
    ap.add_argument("--dark-scan", action="store_true",
                    help="run the start-up dark scan first (beam blocked), as main.py does")
    ap.add_argument("--tag", default="", help="free text stored in every row (e.g. 'QWP at 44.5')")
    args = ap.parse_args(argv)

    angles = angles_from(args)
    run_id = cc.new_run_id()
    out_dir = cc.Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / f"hwp_sweep_{run_id}.csv"

    print("\n" + "=" * 70 + "\n  HWP sweep logger  (D = (n_B_H - n_B_V)/(n_B_H + n_B_V))\n" + "=" * 70)

    sim = None
    if args.simulate:
        import sim_hardware
        sim = sim_hardware.make_sim("manual", drift_deg_s=0.0)
        clock, scope = sim.clock, sim.scope
        b = sim.bench
        state = {"h": 0.0}
        b.operator = lambda t: (state["h"], 0.0)
        b.t_op0 = 0.0
        b.stokes = lambda params, t=0.0: (       # input exactly linear, HWP turns it
            math.cos(math.radians(4 * params[0] + 20.0)),
            math.sin(math.radians(4 * params[0] + 20.0)), 0.0)
        for k, (vmx, vmn) in b.truth().items():   # dry run only: calibrate config to the model
            c = config.CH[k]
            c.v_max, c.v_min, c.v_dark_bg = vmx, vmn, b.DARK[k] + b.BG[k]
        print("  SIMULATION MODE - no hardware; the model's calibration is loaded into config in memory.")
    else:
        clock = RealClock()
        scope = cc.connect_scope_hw()

    reader = ScopeReader(scope, clock, src_settle=args.src_settle, flush=args.flush,
                         timer=args.measure_timer, scale_rule=args.scale_rule)
    rows: List[Dict[str, float]] = []
    status = 0
    f = open(csv_path, "w", newline="", encoding="utf-8")
    w = csv.writer(f)
    header = (["run_id", "step", "timestamp", "hwp_deg", "tag"]
              + [f"V_{k}" for k in KEYS] + [f"Vstd_{k}" for k in KEYS]
              + [f"n_{k}" for k in KEYS]
              + ["sumA", "sumB", "s1", "D", "s3_main", "dark_offset_applied"])
    w.writerow(header)
    try:
        reader.configure(args.timebase)
        if not args.no_timing_check:
            cc.timing_check(reader)
        if args.dark_scan and not args.simulate:
            import session_dark
            print("\n  Block the beam for the dark scan.")
            session_dark.run_startup(scope)
            reader._src = None                       # session_dark switched the source itself
        offs_on = bool(calibration._SESSION_OFFSET)

        print(f"\n  {len(angles)} angles: {', '.join(f'{a:g}' for a in angles)}")
        print("  At each prompt: ENTER = angle as shown, a number = the angle you actually set,"
              "\n  r = redo previous, s = skip, q = finish and fit.\n")
        print(f"  {'step':>4} {'HWP':>7} {'A_H':>7} {'A_V':>7} {'B_H':>7} {'B_V':>7}"
              f"   {'s1':>8} {'D':>8}")

        i = 0
        while i < len(angles):
            target = angles[i]
            hwp = target
            if sim is None:
                try:
                    ans = input(f"  set HWP to {target:g} deg  [ENTER/number/r/s/q] > ").strip().lower()
                except (EOFError, KeyboardInterrupt):
                    ans = "q"
                if ans == "q":
                    break
                if ans == "s":
                    i += 1
                    continue
                if ans == "r":
                    if rows:
                        rows.pop()
                        i = max(0, i - 1)
                    continue
                if ans:
                    try:
                        hwp = float(ans)
                    except ValueError:
                        print("   -> not understood")
                        continue
            else:
                state["h"] = target
                clock.sleep(1.0)

            v, sd = {}, {}
            for k in KEYS:
                v[k], sd[k] = reader.read_avg(k, args.samples, 0.1)
            n = {k: calibration.normalise(v[k], config.CH[k]) for k in KEYS}
            sumA, sumB = n["A_H"] + n["A_V"], n["B_H"] + n["B_V"]
            if sumA <= 0 or sumB <= 0:
                print("   !! non-positive arm total: check calibration/dark; point not logged")
                continue
            s1 = (n["A_H"] - n["A_V"]) / sumA
            D = (n["B_H"] - n["B_V"]) / sumB
            s3m = config.S3_SIGN * (n["B_V"] - n["B_H"]) / sumB
            ts = datetime.now().isoformat(timespec="seconds")
            w.writerow([run_id, len(rows) + 1, ts, f"{hwp:g}", args.tag]
                       + [f"{v[k]:.6f}" for k in KEYS] + [f"{sd[k]:.6f}" for k in KEYS]
                       + [f"{n[k]:.5f}" for k in KEYS]
                       + [f"{sumA:.5f}", f"{sumB:.5f}", f"{s1:.5f}", f"{D:.5f}", f"{s3m:.5f}",
                          int(offs_on)])
            f.flush()
            rows.append(dict(hwp=hwp, s1=s1, D=D, sumA=sumA, sumB=sumB))
            odd = any(not (-0.05 <= n[k] <= 1.05) for k in KEYS)
            print(f"  {len(rows):>4} {hwp:7.2f} " + " ".join(f"{n[k]:7.4f}" for k in KEYS)
                  + f"   {s1:+8.4f} {D:+8.4f}" + ("   !! n outside [0,1]: stale v_max/v_min?" if odd else ""))
            i += 1

    except KeyboardInterrupt:
        print("\n  interrupted - fitting what was logged.")
        status = 130
    except ReadError as exc:
        print(f"\n  SCOPE READ FAILED: {exc}")
        status = 2
    finally:
        f.close()
        reader.restore()
        try:
            scope.close()
        except Exception:
            pass

    print(f"\n  data -> {csv_path}")
    if len(rows) >= 6:
        span = max(r["hwp"] for r in rows) - min(r["hwp"] for r in rows)
        try:
            fit = analyse([r["hwp"] for r in rows], [r["s1"] for r in rows], [r["D"] for r in rows])
        except ValueError as exc:
            print(f"  fit failed: {exc}")
            return status or 1
        print("\n" + "-" * 70)
        print(f"  arm A:  s1 = {fit['c1']:+.4f} + {fit['A']:.4f} cos(4 HWP - {fit['phi_deg']:.1f} deg)"
              f"      rms {fit['rms_s1']:.4f}")
        print(f"  arm B:  D  = {fit['c0']:+.4f} + {fit['p']:+.4f} cos(.) + {fit['q']:+.4f} sin(.)"
              f"      rms {fit['rms_D']:.4f}")
        print(f"     c0 = {fit['c0']:+.4f}   constant (gain mismatch / constant ellipticity): harmless")
        print(f"     p  = {fit['p']:+.4f}   in phase with s1 (retardance != 90 deg etc.; |p| ~ a.b)")
        print(f"     q  = {fit['q']:+.4f}   quadrature: QWP fast-axis error,  delta ~ "
              f"{fit['delta_deg']:+.2f} deg  (q/A = {fit['q'] / fit['A']:+.4f})")
        if span < 80:
            print(f"  !! only {span:.0f} deg of HWP covered; sweep 0..90 deg for a reliable fit.")
        if fit["A"] < 0.9:
            print(f"  !! s1 amplitude A = {fit['A']:.2f} < 0.9: the input is not close to fully "
                  "linear-polarised (or calibration is stale).")
        if fit["rms_D"] > 0.02:
            print("  !! D does not follow a pure sinusoid (rms > 0.02): drift, stale v_max/v_min or "
                  "unsettled readings.")
        first, last = rows[0], rows[-1]
        if abs(last["hwp"] - first["hwp"] - 90) < 1e-6 or abs(last["hwp"] - first["hwp"]) < 1e-6:
            print(f"  drift check (first vs last point): ds1 = {last['s1'] - first['s1']:+.4f},"
                  f"  dD = {last['D'] - first['D']:+.4f}")
        print("  Turn the QWP a little, repeat, and keep the direction in which |q| falls.")
        fits = out_dir / "hwp_sweep_fits.csv"
        new = not fits.exists()
        with open(fits, "a", newline="", encoding="utf-8") as g:
            gw = csv.writer(g)
            if new:
                gw.writerow(["run_id", "tag", "points", "A", "phi_deg", "c0", "p_inphase",
                             "q_quadrature", "delta_deg", "rms_D", "csv"])
            gw.writerow([run_id, args.tag, len(rows), f"{fit['A']:.4f}", f"{fit['phi_deg']:.2f}",
                         f"{fit['c0']:.5f}", f"{fit['p']:.5f}", f"{fit['q']:.5f}",
                         f"{fit['delta_deg']:.3f}", f"{fit['rms_D']:.5f}", csv_path.name])
        print(f"  fit  -> {fits}\n")
    elif rows:
        print("  fewer than 6 points: no fit.")
    return status


if __name__ == "__main__":
    sys.exit(main())
