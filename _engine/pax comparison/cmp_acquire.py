#!/usr/bin/env python3
"""
cmp_acquire.py -- drive the MPC320 through many polarisation states and record the
PAX1000 and the fiberbench polarimeter (4-channel scope) at every one of them.

    python cmp_acquire.py --wavelength 1550                  # sweep (the main test)
    python cmp_acquire.py --wavelength 1550 --mode hold --minutes 5     # noise/drift baseline
    python cmp_acquire.py --simulate                         # dry run, no hardware
    python cmp_acquire.py --simulate --sim-fault gain        # dry run with a planted fault

SWEEP DESIGN  (--pool-factor, default 3)
    The sweep is even on the POINCARE SPHERE, not in paddle-angle space.  How the three paddle angles map to an
    SOP depends on the fibres, so before the sweep the paddles visit pool-factor x steps Halton paddle triples and the
    PAX alone records where each lands (fast: no fiberbench).  Then a farthest-point (maximin) selection keeps the
    `steps` SOPs that are most evenly spread over the sphere; only those get the full fiberbench + PAX measurement.
    --pool-factor 1 skips the pre-scan and uses the plain paddle-space Halton sweep (the old behaviour).

WHAT ONE STEP DOES  (step-and-hold: both instruments always see a STATIC SOP)
    1. paddles -> target angles, wait for the scope's VAVG window to refill
    2. fiberbench block A   (--n-fb frames, all four detectors)
    3. PAX1000              (--n-pax scans, Stokes-averaged; first scan discarded)
    4. fiberbench block B   (--n-fb frames)
    A and B bracket the PAX read: their difference is a direct measure of
    in-step drift, and their mean cancels any linear drift between the instruments.

OUTPUT (--out-dir, default ./runs)
    cmp_<run>_steps.csv      one row per step: paddles, PAX Stokes, raw fiberbench volts
    cmp_<run>_pax_scans.csv  every PAX scan
    cmp_<run>_fb_frames.csv  every fiberbench frame (raw volts)
    cmp_<run>_meta.json      instruments, settings, fiberbench calibration in force, sweep plan
and, unless --no-analyze, the analysis (cmp_analyze.py) is run on the result.

BEFORE YOU RUN
    * Laser -> MPC320 -> 50:50 splitter -> {fiberbench, PAX1000}.  Tape the fibres down
      after the splitter: any movement there changes the "constant" rotation.
    * PAX1000: warm up 15 min (Thorlabs' accuracy spec), DS15 supply connected, light between
      -40 and +3 dBm.  Enter the true laser wavelength (--wavelength): it is mandatory.
    * Fiberbench: same gain (config.GAIN), same alignment as when v_max/v_min were calibrated.
    * Close Kinesis, the Thorlabs PAX GUI and the PC-DSO software (they hold the ports).
    * Never turn the MPC320 paddles by hand.
"""

from __future__ import annotations

import argparse
import math
import time
import statistics
import sys
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace
from typing import Dict, List, Optional, Tuple

import numpy as np

import cmp_common as cm
from cmp_common import KEYS, CsvLog, config

import cal_common as cc                                           # noqa: E402
from cal_common import ReadError, RealClock, ScopeReader          # noqa: E402

try:
    from pax1000 import PaxError
except ImportError:                                               # pragma: no cover
    PaxError = RuntimeError
from mp720681 import ScopeError                                   # noqa: E402
try:
    from mpc320 import AptError
except ImportError:                                               # pragma: no cover
    AptError = RuntimeError
try:
    import pyvisa
    _VISA_ERRORS = (pyvisa.errors.VisaIOError,)
except ImportError:
    _VISA_ERRORS = ()


class PrescanFailed(RuntimeError):
    """The pre-scan could not find enough usable states.  FATAL."""


class MoveFailed(RuntimeError):
    """A paddle would not go where it was told, even after a retry.  FATAL (unlike STEP_ERRORS)."""


#: Anything that should cost ONE step, not a 10-minute run: a transient scope/USB/serial glitch.
#: (5 in a row still aborts.)  MoveFailed is deliberately NOT in here.
STEP_ERRORS = (ReadError, PaxError, ScopeError, AptError, OSError) + _VISA_ERRORS


# ===========================================================================
#  Paddles
# ===========================================================================

class Paddles:
    """MPC320 wrapper: snap to the encoder grid, skip sub-deadband moves, verify arrival."""

    MIN_MOVE_COUNTS = 2          # smaller moves are inside the motor dead-band: never sent

    def __init__(self, pc, lo: float, hi: float, sleep=None, reopen=None):
        self.pc, self.lo, self.hi = pc, lo, hi
        self.sleep = sleep or time.sleep         # clock.sleep (virtual time in the simulator)
        self.reopen = reopen                     # () -> new connected controller, or None
        self.reopened = 0
        self.cpd = getattr(pc, "COUNTS_PER_DEG", 1370.0 / 170.0)
        self.pos: List[Optional[float]] = [None, None, None]
        self.lost_completions = 0
        self.lost_completions_this_move = False

    def snap(self, p) -> List[float]:
        return [min(self.hi, max(self.lo, round(float(x) * self.cpd) / self.cpd)) for x in p]

    def read_positions(self) -> List[float]:
        d = self.pc.positions()
        return [d[1], d[2], d[3]]

    def goto(self, target) -> Tuple[List[float], List[float]]:
        """Move to `target`.  Returns (angles actually reached, angles commanded)."""
        cmd = self.snap(target)
        moves = {}
        for i in range(3):
            if self.pos[i] is None or abs(cmd[i] - self.pos[i]) * self.cpd >= self.MIN_MOVE_COUNTS - 1e-9:
                moves[i + 1] = cmd[i]
        if moves:
            self._move(moves)
        return list(self.pos), cmd

    def _send(self, moves: Dict[int, float]) -> Dict[int, float]:
        """Move and wait for MOVE_COMPLETED.  Returns {paddle: angle the controller REPORTED on
        completion} (empty if the driver gives none)."""
        if len(moves) == 1:
            n, a = next(iter(moves.items()))
            res = {n: self.pc.paddle[n].move_to(a)}
        else:
            res = self.pc.move_all(moves)
        out = {}
        if isinstance(res, dict):
            for n, st in res.items():
                d = getattr(st, "position_deg", None)
                if d is not None:
                    out[n] = float(d)
        return out

    def _move(self, moves: Dict[int, float]) -> None:
        tol, small = 2.0 / self.cpd, 6.0 / self.cpd
        reported: Dict[int, float] = {}
        try:
            reported = self._send(moves)
        except Exception as exc:
            if type(exc).__name__ != "MoveTimeout":          # also matches the simulator's class
                raise
            self.lost_completions += 1                      # MOVE_COMPLETED lost: where are we?
            self.lost_completions_this_move = True
            where = self.read_positions()
            bad = {n: a for n, a in moves.items() if abs(where[n - 1] - a) > tol}
            if bad:
                try:
                    self._send(bad)
                except Exception as exc2:
                    if type(exc2).__name__ != "MoveTimeout":
                        raise
            where = self.read_positions()
            hard = {n: (a, where[n - 1]) for n, a in moves.items() if abs(where[n - 1] - a) > small}
            if hard:
                raise MoveFailed("MPC320 did not reach the commanded position after a retry: "
                                 + "; ".join(f"paddle {n}: wanted {w:.2f}, at {g:.2f} deg"
                                             for n, (w, g) in hard.items())
                                 + ".  Check the paddles are enabled and free, the USB cable, "
                                   "and that Kinesis is closed.") from exc
        # MOVE_COMPLETED arrived (or the retry path above verified the position).  The position inside the
        # MOVE_COMPLETED message is the one from BEFORE the move (measured: it equals the previous state's
        # target in 100 % of states), so it must not be used.  The move is complete and the target is on the
        # encoder grid, so the commanded value is the position.  Only the lost-completion path asks the
        # controller (a status request can time out, which is what broke the pre-scan).
        if self.lost_completions_this_move or not moves:
            self.pos = self.read_positions()
        else:
            for n, a in moves.items():
                self.pos[n - 1] = a
        self.lost_completions_this_move = False

    def recover(self) -> bool:
        """After a controller communication error: flush, wait, probe the controller; if it is still
        silent close and re-open the serial port.  True = the controller answers again and self.pos is
        known (so nothing has to be re-sent)."""
        t = getattr(self.pc, "_t", None)
        for wait in (0.5, 1.5):
            try:
                if t is not None and hasattr(t, "clear"):
                    t.clear()
                self.sleep(wait)
                self.pos = self.read_positions()
                return True
            except STEP_ERRORS:
                continue
        if self.reopen is None:
            return False
        try:
            self.pc = self.reopen()
            self.reopened += 1
            self.pos = self.read_positions()
            return True
        except Exception as exc:                              # noqa: BLE001
            print(f"    MPC320 re-open failed: {exc}")
            return False


# ===========================================================================
#  One measurement of the (static) SOP
# ===========================================================================

def fb_block(ctx, n: int, step: int, block: str) -> Tuple[Dict[str, float], Dict[str, float]]:
    frames = []
    for _ in range(n):
        f = ctx.reader.read_frame()
        frames.append(f)
        ctx.flog.write({"step": step, "block": block, "t_s": ctx.clock.now() - ctx.t0,
                        **{f"V_{k}": f[k] for k in KEYS}})
    mean = {k: statistics.fmean(fr[k] for fr in frames) for k in KEYS}
    sd = {k: (statistics.stdev([fr[k] for fr in frames]) if n > 1 else 0.0) for k in KEYS}
    return mean, sd


def pax_block(ctx, n: int, step: int):
    """n clean PAX scans taken AFTER the SOP has settled.  Returns (samples, n_bad)."""
    pax = ctx.pax
    ref = pax.latest().key
    pax.measure(ctx.args.pax_timeout, after=ref)       # discard: this scan may straddle the settle
    samples, bad = [], 0
    while len(samples) < n:
        s = pax.measure(ctx.args.pax_timeout)
        ok = s.ok
        ctx.slog.write({"step": step, "revs": s.revs, "timestamp": s.timestamp, "flags": s.flags,
                        "power_w": s.power_w, "dop": s.dop, "az_deg": s.azimuth_deg,
                        "el_deg": s.ellipticity_deg, "s1": s.s1, "s2": s.s2, "s3": s.s3,
                        "ok": int(ok)})
        if ok:
            samples.append(s)
        else:
            bad += 1
            if bad > 2 * n + 4:
                raise PaxError(f"too many unusable PAX scans (last: {'; '.join(s.problems)})")
    return samples, bad


def measure_state(ctx, step: int, phase: str, pad_cmd, pad_act) -> Dict[str, object]:
    """FB block A -> PAX -> FB block B.  Returns the step row (also written to the CSV)."""
    a = ctx.args
    row: Dict[str, object] = {"step": step, "phase": phase, "ok": 1, "note": ""}
    if pad_cmd is not None:
        row.update({"p1_cmd": pad_cmd[0], "p2_cmd": pad_cmd[1], "p3_cmd": pad_cmd[2],
                    "p1": pad_act[0], "p2": pad_act[1], "p3": pad_act[2]})
    notes: List[str] = []

    mA, sdA = fb_block(ctx, a.n_fb, step, "A")
    samples, bad = pax_block(ctx, a.n_pax, step)
    mB, sdB = fb_block(ctx, a.n_fb, step, "B")
    row["t_s"] = ctx.clock.now() - ctx.t0
    row["timestamp"] = datetime.now().isoformat(timespec="milliseconds")

    # ---- PAX ----
    avg = ctx.pax.average_of(samples)
    m = np.array([avg.s1, avg.s2, avg.s3])
    dev = [cm.angle_deg([s.s1, s.s2, s.s3], m) for s in samples]
    row.update({"pax_n": len(samples), "pax_s1": avg.s1, "pax_s2": avg.s2, "pax_s3": avg.s3,
                "pax_dop": avg.dop, "pax_dop_mean": avg.dop_mean,
                "pax_power_dbm": avg.power_dbm if avg.power_dbm is not None else math.nan,
                "pax_power_rel_std": avg.power_std_w / avg.power_w if avg.power_w else math.nan,
                "pax_az_deg": math.degrees(0.5 * math.atan2(avg.s2, avg.s1)),
                "pax_el_deg": math.degrees(0.5 * math.asin(max(-1.0, min(1.0, avg.s3)))),
                "pax_sop_std_deg": math.sqrt(statistics.fmean(d * d for d in dev)),
                "pax_bad_scans": bad})

    # ---- fiberbench ----
    V = {k: 0.5 * (mA[k] + mB[k]) for k in KEYS}
    for k in KEYS:
        row[f"VA_{k}"], row[f"VB_{k}"] = mA[k], mB[k]
        row[f"Vsd_{k}"] = math.sqrt(0.5 * (sdA[k] ** 2 + sdB[k] ** 2))
    row["fb_frames"] = 2 * a.n_fb
    clipped = [k for k in KEYS if V[k] >= 0.98 * ctx.reader.clip_level(k)]
    if clipped:
        notes.append("CLIPPED " + ",".join(clipped))
        row["ok"] = 0
    try:
        from stokes import stokes
        r = stokes(V)
        row.update({"fb_S0": r["S0"], "fb_s1": r["s1"], "fb_s3": r["s3"], "fb_rho": r["rho"],
                    "fb_sumA": r["sumA"], "fb_sumB": r["sumB"]})
    except ValueError as exc:
        notes.append(f"stokes: {exc}")
        row["ok"] = 0
    if avg.dop < a.min_dop:
        notes.append(f"PAX DOP {avg.dop:.3f} < {a.min_dop}")
        row["ok"] = 0
    row["note"] = "; ".join(notes)
    ctx.steplog.write(row)
    return row


# ===========================================================================
#  Pre-scan: find where the paddles actually put the SOP, then pick an even spread
# ===========================================================================

def prescan(args, clock, pad, pax, lo: float, hi: float):
    """Visit a pool of paddle states and record the PAX SOP at each (no fiberbench: ~1 s per state).

    Returns (pool, anchor_u): pool = list of dicts {p_cmd, p_act, u}; anchor_u = SOP of the anchor state.
    Pool point 0 is the anchor (mid-range paddles).
    """
    n_pool = max(1, int(round(args.pool_factor * args.steps)))
    targets = [(0.5 * (lo + hi),) * 3] + cm.halton_points(n_pool, lo, hi)
    pool, fails, skipped = [], 0, 0
    t0 = clock.now()
    print(f"\n  [pre-scan] {len(targets)} paddle states, PAX only, to find an even spread on the sphere "
          f"(about {len(targets) * 1.0 / 60:.0f} min)")
    for i, tgt in enumerate(targets):
        try:
            clock.sleep(args.pool_pause)                       # let the bus-powered controller breathe
            act, cmd = pad.goto(tgt)
            clock.sleep(args.settle)
            ref = pax.latest().key
            pax.measure(args.pax_timeout, after=ref)           # discard: may straddle the settle
            got = []
            for _ in range(2 * args.pool_scans + 2):
                s = pax.measure(args.pax_timeout)
                if s.ok:
                    got.append([s.s1, s.s2, s.s3])
                if len(got) >= args.pool_scans:
                    break
            fails = 0
        except MoveFailed:
            raise
        except STEP_ERRORS as exc:
            fails += 1
            skipped += 1
            print(f"    pre-scan state {i} failed ({type(exc).__name__}): {exc}")
            if isinstance(exc, AptError):                       # controller went quiet: resync / re-open
                if pad.recover():
                    print("    MPC320 communication recovered")
                else:
                    pad.pos = [None, None, None]
            if fails >= 5:
                raise
            continue
        if not got:
            skipped += 1
            continue
        u = np.mean(cm.unit_rows(np.array(got)), axis=0)
        u = u / np.linalg.norm(u)
        pool.append({"p_cmd": cmd, "p_act": act, "u": u, "anchor": i == 0})
        if (i + 1) % 50 == 0:
            print(f"    pre-scan {i + 1}/{len(targets)}   {cm.fmt_hms(clock.now() - t0)}")
    print(f"  [pre-scan] done: {len(pool)} usable states ({skipped} skipped) in {cm.fmt_hms(clock.now() - t0)}")
    anchor_u = pool[0]["u"] if pool and pool[0]["anchor"] else None
    return pool, anchor_u


def even_plan(args, pool, anchor_u, lo: float, hi: float):
    """Choose args.steps pool states evenly spread on the sphere and build the run plan.
    Returns (plan, info)."""
    cand = [q for q in pool if not q["anchor"]]
    U = np.array([q["u"] for q in cand])
    vis = np.array([anchor_u]) if anchor_u is not None else None
    idx = cm.select_even(U, args.steps, visited=vis)
    chosen = [cand[i] for i in idx]
    plan = cm.plan_from_points([q["p_cmd"] for q in chosen], lo, hi, args.seed, args.anchor_every)
    first = U[:len(idx)]                                       # what the same number of Halton states gives
    sel = U[idx]
    info = {"pool_n": len(cand), "selected_n": len(idx),
            "coverage_pool": cm.coverage(U), "coverage_selected": cm.coverage(sel),
            "coverage_first_n_of_pool": cm.coverage(first)}
    return plan, info, chosen


# ===========================================================================
#  Console output
# ===========================================================================

def live_line(i: int, total: int, row: Dict[str, object], ctx) -> str:
    dv = max(abs(row[f"VA_{k}"] - row[f"VB_{k}"]) for k in KEYS) * 1e3
    pad = (f" pad {row['p1']:6.1f}{row['p2']:6.1f}{row['p3']:6.1f} |"
           if row.get("p1") is not None else " (hold) |")
    return (f" [{i:>3}/{total}] {row['phase']:<6}{pad} PAX {row['pax_s1']:+.3f} {row['pax_s2']:+.3f} "
            f"{row['pax_s3']:+.3f} DOP {row['pax_dop']:.3f} {row['pax_power_dbm']:6.1f} dBm | "
            f"FB s1 {row.get('fb_s1', math.nan):+.3f} s3 {row.get('fb_s3', math.nan):+.3f} "
            f"| A-B {dv:4.1f} mV | {cm.fmt_hms(row['t_s'])}"
            + (f"  !! {row['note']}" if row["note"] else ""))


def live_fit(ctx) -> Optional[str]:
    """Quick running fit so a bad bench shows up after a minute, not after ten."""
    rows = [r for r in ctx.rows if r["ok"] and r["phase"] != "hold" and "fb_s1" in r]
    if len(rows) < 15:
        return None
    U = cm.unit_rows(np.array([[r["pax_s1"], r["pax_s2"], r["pax_s3"]] for r in rows]))
    f1 = cm.fit_axis(U, np.array([r["fb_s1"] for r in rows]))
    f3 = cm.fit_axis(U, np.array([r["fb_s3"] for r in rows]))
    return (f"    live fit (n={len(rows)}):  s1: |alpha|={f1['gain']:.3f} rms={f1['rms']:.4f}"
            f"   s3: |beta|={f3['gain']:.3f} rms={f3['rms']:.4f}"
            f"   (ideal: gain 1.000, rms ~0.005)")


# ===========================================================================
#  Setup
# ===========================================================================

def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="PAX1000 vs fiberbench comparison: MPC320 sweep + simultaneous logging",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--mode", choices=("sweep", "hold"), default="sweep",
                    help="sweep = step through SOPs (main test);  hold = paddles still, log "
                         "noise/drift for --minutes")
    ap.add_argument("--wavelength", type=float, default=None, metavar="NM",
                    help="laser wavelength in nm -- MANDATORY for the PAX (waveplate retardance "
                         "depends on it).  Not needed with --simulate.")
    ap.add_argument("--steps", type=int, default=150, help="number of SOPs in the sweep")
    ap.add_argument("--anchor-every", type=int, default=15,
                    help="re-visit the anchor SOP every N sweep steps (drift/repeatability check)")
    ap.add_argument("--pool-factor", type=float, default=3.0,
                    help="pre-scan pool size = this x --steps paddle states, measured by the PAX alone; the "
                         "sweep then keeps the --steps most evenly spread on the sphere.  1 = no pre-scan "
                         "(plain paddle-space sweep)")
    ap.add_argument("--pool-pause", type=float, default=0.3,
                    help="extra pause before each pre-scan move, s (the pre-scan moves back to back, much "
                         "faster than the sweep; raise it if the MPC320 stops answering)")
    ap.add_argument("--pool-scans", type=int, default=2, help="PAX scans averaged per pre-scan state")
    ap.add_argument("--minutes", type=float, default=5.0, help="duration of --mode hold")
    ap.add_argument("--seed", type=int, default=1, help="shuffle seed of the sweep order")
    ap.add_argument("--range", nargs=2, type=float, default=(0.0, 160.0), metavar=("LO", "HI"),
                    help="paddle angle limits, deg")
    ap.add_argument("--velocity", type=int, default=100, help="paddle speed, %% of 400 deg/s")
    ap.add_argument("--settle", type=float, default=0.3,
                    help="extra wait after each move, on top of the scope's VAVG flush, s")
    ap.add_argument("--n-fb", type=int, default=4, help="fiberbench frames per block (2 blocks/step)")
    ap.add_argument("--n-pax", type=int, default=10, help="PAX scans averaged per step")
    ap.add_argument("--pax-mode", default="H512",
                    help="PAX averaging mode H512..D2048 (D2048 = slowest, most averaged)")
    ap.add_argument("--pax-timeout", type=float, default=5.0, help="max wait for one PAX scan, s")
    ap.add_argument("--min-dop", type=float, default=0.90,
                    help="steps whose PAX DOP is below this are flagged ok=0 (light is not "
                         "fully polarised -> the rotation model does not apply)")
    ap.add_argument("--port", default=None, help="MPC320 COM port (default: auto-detect)")
    ap.add_argument("--serial", default=None, help="MPC320 8-digit APT serial")
    ap.add_argument("--pax-resource", default=None, help="PAX VISA resource (default: auto)")
    ap.add_argument("--out-dir", default=str(cm.RUNS), help="output folder")
    # scope read-out (same meaning as in the detector-calibration scripts)
    ap.add_argument("--timebase", default="1.0ms", metavar="TOKEN",
                    help="scope timebase for the run (restored at exit).  DC levels do not "
                         "care; a fast timebase makes VAVG refill quickly.  'none' = leave it.")
    ap.add_argument("--src-settle", type=float, default=0.04)
    ap.add_argument("--flush", type=float, default=None)
    ap.add_argument("--measure-timer", type=float, default=0.02)
    ap.add_argument("--scale-rule", choices=("headroom", "cli"), default="headroom")
    ap.add_argument("--no-timing-check", action="store_true")
    ap.add_argument("--skip-dark", action="store_true",
                    help="skip the beam-blocked session dark scan (main.py offers it at start-up)")
    ap.add_argument("--yes", action="store_true", help="never wait for ENTER")
    ap.add_argument("--no-analyze", action="store_true", help="do not run cmp_analyze at the end")
    # simulation
    ap.add_argument("--simulate", action="store_true", help="software model of the bench")
    ap.add_argument("--sim-fault", choices=("none", "gain", "offset", "drift", "ortho"), default="none",
                    help="plant a fault in the simulated bench (to see how the analysis reacts)")
    ap.add_argument("--sim-seed", type=int, default=1)
    ap.add_argument("--sim-pax-noise-deg", type=float, default=0.15, help="simulated PAX scan noise")
    ap.add_argument("--sim-fb-noise-v", type=float, default=0.0008, help="simulated scope VAVG noise")
    return ap


def _safe(fn, default: str = "<unavailable>"):
    """Metadata reads (identification queries) must never abort a run."""
    try:
        return fn()
    except Exception as exc:                                   # noqa: BLE001
        return f"{default}: {exc}"


def _ask(prompt: str, args) -> None:
    if args.yes or args.simulate:
        return
    try:
        input(prompt)
    except EOFError:
        pass


def connect_hw(args, hw) -> None:
    """Fill hw.clock / scope / pc / pax ONE BY ONE, so that if the 2nd or 3rd connection fails the
    1st is still in `hw` and gets closed by main()'s cleanup (a leaked VISA/COM session otherwise
    shows up as VI_ERROR_RSRC_LOCKED on the next run)."""
    if args.simulate:
        import cmp_sim
        rig = cmp_sim.make_rig(args.sim_fault, seed=args.sim_seed, pax_noise_deg=args.sim_pax_noise_deg,
                               fb_noise_v=args.sim_fb_noise_v)
        print("  SIMULATION MODE - no hardware is touched "
              f"(fault: {args.sim_fault}).  config.CH was overwritten in memory with the "
              "simulated bench's true calibration.")
        hw.clock, hw.scope, hw.pc, hw.pax, hw.rig = rig.clock, rig.scope, rig.mpc, rig.pax, rig
        return
    hw.clock = RealClock()
    hw.scope = cc.connect_scope_hw()
    from mpc320 import PolarizationController
    hw.pc = PolarizationController.connect(args.port, serial=args.serial)
    print(f"  MPC320 connected: {hw.pc.idn}")
    from pax1000 import Polarimeter
    hw.pax = Polarimeter.connect(args.pax_resource)
    print(f"  PAX1000 connected: {hw.pax.idn}")


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if not args.simulate and args.wavelength is None:
        print("error: --wavelength NM is required (the PAX1000 needs the true laser wavelength).")
        return 2
    if args.wavelength is None:
        args.wavelength = 1550.0
    if args.timebase.lower() == "none":
        args.timebase = None

    run_id = cm.new_run_id()
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    stem = out / f"cmp_{run_id}"

    print("\n" + "=" * 74)
    print(f"  PAX1000 vs fiberbench   --   mode: {args.mode}   run {run_id}")
    print("=" * 74)
    print(f"  fiberbench GAIN must be {getattr(config, 'GAIN', '?')} (calibration is gain-specific)")

    hw = SimpleNamespace(clock=None, scope=None, pc=None, pax=None, rig=None)
    reader = None
    steplog = flog = slog = None
    ctx = None
    rows: List[Dict[str, object]] = []
    status = 0
    try:
        connect_hw(args, hw)
        clock, scope, pc, pax = hw.clock, hw.scope, hw.pc, hw.pax
        reader = ScopeReader(scope, clock, src_settle=args.src_settle, flush=args.flush,
                             timer=args.measure_timer, scale_rule=args.scale_rule)
        # ---- fiberbench / scope ------------------------------------------------
        reader.configure(args.timebase)
        print(f"  scope timebase {reader.timebase}, VAVG flush {reader.flush_s * 1e3:.0f} ms")
        if reader.flush_s > 0.5:
            print("  !! flush > 0.5 s: the scope timebase is slow and every step waits for it.\n"
                  "     Use --timebase 1.0ms (DC levels do not care).")
        if not args.no_timing_check:
            print("\n  [0a] checking the scope reads fresh values ...")
            cc.timing_check(reader)
        offsets_applied = False
        if not args.skip_dark and not args.simulate and getattr(config, "SESSION_DARK_SCAN", False):
            import session_dark
            offsets_applied = session_dark.run_startup(scope)     # prompts, like main.py
        else:
            import calibration
            if not args.simulate:
                calibration.clear_session_offsets()
            print("  session dark scan skipped - fiberbench uses config.py values only.")

        # ---- PAX -------------------------------------------------------------------
        print(f"\n  [0b] starting the PAX1000 at {args.wavelength:g} nm, mode {args.pax_mode}")
        _ask("      Has the PAX warmed up for 15 min?  Light on, DS15 connected.  ENTER > ", args)
        first = pax.start(wavelength_nm=args.wavelength, mode=args.pax_mode)
        pstate = pax.state()
        print(f"      first scan: {first}")
        if first is not None and first.power_dbm is not None and not -40.0 <= first.power_dbm <= 3.0:
            print(f"  !! PAX power {first.power_dbm:.1f} dBm is outside the specified accuracy range "
                  "(-40 .. +3 dBm).")
        if not _safe(lambda: pax.external_power_connected, True):
            print("  !! PAX runs on USB power only: 50-100 Hz sample rate, DS15 recommended.")
        rate = _safe(lambda: float(pax.sample_rate_hz), 0.0)
        if isinstance(rate, float) and 0 < rate < 2.0:
            print(f"  !! PAX scan rate is only {rate:.2f} Hz: a scan takes {1 / rate:.1f} s, so the "
                  "'discard one scan after the move' guard may not be enough.  Use a faster mode "
                  "(--pax-mode H512) or raise --settle.")

        # ---- MPC320 ---------------------------------------------------------------
        pad = None
        start_pos = None
        pool_info, pool, prompted = None, [], False
        if args.mode == "sweep":
            pc.enable()
            pc.velocity = args.velocity
            pc.check_enabled = False           # skip a status round trip before every move
            pc.move_timeout = 3.0
            start_pos = pc.positions()
            def reopen_mpc():
                from mpc320 import PolarizationController
                old = hw.pc
                port = args.port or getattr(getattr(old, "_t", None), "resource_name", None)
                try:
                    old.close()
                except Exception:                                        # noqa: BLE001
                    pass
                time.sleep(1.0)
                new = PolarizationController.connect(port, serial=None if port else args.serial)
                new.enable()
                new.velocity = args.velocity
                new.check_enabled = False
                new.move_timeout = 3.0
                hw.pc = new
                print(f"    MPC320 serial port re-opened ({port})")
                return new

            pad = Paddles(pc, args.range[0], args.range[1], sleep=clock.sleep,
                          reopen=None if args.simulate else reopen_mpc)
            pad.pos = [start_pos[1], start_pos[2], start_pos[3]]
            print(f"  MPC320 paddles start at {start_pos[1]:.1f} {start_pos[2]:.1f} "
                  f"{start_pos[3]:.1f} deg, range {args.range[0]:g}-{args.range[1]:g} deg")
            if args.pool_factor > 1.0:
                if not args.yes and not args.simulate:
                    print("\n  The paddles are about to move (pre-scan, then the sweep).  Hands off the "
                          "paddles, light ON, fibres taped.\n  Ctrl+C at any time stops and analyses what "
                          "was recorded so far.")
                _ask("  Press ENTER to start the pre-scan > ", args)
                pool, anchor_u = prescan(args, clock, pad, pax, args.range[0], args.range[1])
                if len(pool) < 12:
                    raise PrescanFailed(f"pre-scan found only {len(pool)} usable states")
                plan, pool_info, chosen = even_plan(args, pool, anchor_u, args.range[0], args.range[1])
                prompted = True
                cv = pool_info
                print("  sphere coverage predicted from the pre-scan (max empty cap radius / min eigenvalue):")
                print(f"     plain paddle-space sweep (first {pool_info['selected_n']} states): "
                      f"{cv['coverage_first_n_of_pool']['max_gap_deg']:.0f} deg / "
                      f"{cv['coverage_first_n_of_pool']['min_eig']:.2f}")
                print(f"     even-on-sphere selection              : "
                      f"{cv['coverage_selected']['max_gap_deg']:.0f} deg / "
                      f"{cv['coverage_selected']['min_eig']:.2f}")
            else:
                plan = cm.make_sweep(args.steps, args.range[0], args.range[1], args.seed,
                                     args.anchor_every)
            total = len(plan)
            print(f"  {total} states ({sum(p['phase'] == 'anchor' for p in plan)} anchors) in the sweep")
        else:
            plan = None
            total = 0

        # ---- logs + meta --------------------------------------------------------------
        steplog = CsvLog(Path(f"{stem}_steps.csv"), cm.step_columns())
        slog = CsvLog(Path(f"{stem}_pax_scans.csv"),
                      ["step", "revs", "timestamp", "flags", "power_w", "dop", "az_deg", "el_deg",
                       "s1", "s2", "s3", "ok"])
        flog = CsvLog(Path(f"{stem}_fb_frames.csv"),
                      ["step", "block", "t_s"] + [f"V_{k}" for k in KEYS])
        meta = {
            "run_id": run_id, "started": datetime.now().isoformat(timespec="seconds"),
            "mode": args.mode, "args": vars(args), "wavelength_nm": args.wavelength,
            "simulated": args.simulate,
            "pax": {"idn": _safe(lambda: pax.idn), "calibration_date": _safe(lambda: pax.calibration_date),
                    "state": pstate},
            "mpc": {"idn": _safe(lambda: pc.idn), "start_positions": start_pos},
            "scope": {"idn": _safe(lambda: scope.idn), "timebase_s": reader.timebase,
                      "measure_timer_s": reader.timer, "scales_V_per_div": reader.scales,
                      "src_settle_s": reader.src_settle, "flush_s": reader.flush_s},
            "fb_config": cm.fb_config_snapshot(),
            "plan": [{"phase": p["phase"], "p": list(p["p"])} for p in plan] if plan else None,
            "pool": pool_info,
        }
        cm.write_json(Path(f"{stem}_meta.json"), meta)
        if pool:                                   # every pre-scan state and where the PAX saw it
            chosen_p = {tuple(round(x, 3) for x in p["p"]) for p in plan}
            plog = CsvLog(Path(f"{stem}_pool.csv"),
                          ["i", "p1_cmd", "p2_cmd", "p3_cmd", "pax_s1", "pax_s2", "pax_s3", "in_sweep"])
            for i, q in enumerate(pool):
                plog.write({"i": i, "p1_cmd": q["p_cmd"][0], "p2_cmd": q["p_cmd"][1], "p3_cmd": q["p_cmd"][2],
                            "pax_s1": q["u"][0], "pax_s2": q["u"][1], "pax_s3": q["u"][2],
                            "in_sweep": int(tuple(round(x, 3) for x in q["p_cmd"]) in chosen_p)})
            plog.close()

        ctx = SimpleNamespace(args=args, reader=reader, pax=pax, clock=clock, t0=clock.now(),
                              steplog=steplog, slog=slog, flog=flog, rows=rows)

        if not args.yes and not args.simulate and args.mode == "sweep" and not prompted:
            print("\n  The paddles are about to move.  Hands off the paddles, light ON, fibres "
                  "taped.\n  Ctrl+C at any time stops and analyses what was recorded so far.")
        if not prompted:
            _ask("  Press ENTER to start > ", args)
        ctx.t0 = clock.now()

        # ---- the loop ------------------------------------------------------------------
        fails = 0
        if args.mode == "sweep":
            for i, item in enumerate(plan, 1):
                try:
                    act, cmd = pad.goto(item["p"])
                    clock.sleep(reader.flush_s + args.settle)     # VAVG window refills with new light
                    row = measure_state(ctx, i, item["phase"], cmd, act)
                    fails = 0
                except MoveFailed:
                    raise
                except STEP_ERRORS as exc:
                    fails += 1
                    print(f" [{i:>3}/{total}] step failed ({type(exc).__name__}): {exc}")
                    if isinstance(exc, AptError):           # controller went quiet: resync / re-open
                        if pad.recover():
                            print("    MPC320 communication recovered")
                        else:
                            pad.pos = [None, None, None]    # position uncertain: re-send all three next
                    steplog.write({"step": i, "phase": item["phase"], "ok": 0,
                                   "note": f"FAILED: {type(exc).__name__}: {exc}"})
                    if fails >= 5:
                        raise
                    continue
                rows.append(row)
                print(live_line(i, total, row, ctx))
                if i % 10 == 0:
                    msg = live_fit(ctx)
                    if msg:
                        print(msg)
        else:
            i, t_end = 0, clock.now() + 60.0 * args.minutes
            while clock.now() < t_end:
                i += 1
                try:
                    row = measure_state(ctx, i, "hold", None, None)
                    fails = 0
                except STEP_ERRORS as exc:
                    fails += 1
                    print(f" [{i:>3}] reading failed ({type(exc).__name__}): {exc}")
                    steplog.write({"step": i, "phase": "hold", "ok": 0,
                                   "note": f"FAILED: {type(exc).__name__}: {exc}"})
                    if fails >= 5:
                        raise
                    continue
                rows.append(row)
                print(live_line(i, i, row, ctx))

    except KeyboardInterrupt:
        print("\n  interrupted - closing instruments and analysing what was recorded.")
        status = 1
    except (MoveFailed, PrescanFailed) + STEP_ERRORS as exc:
        print(f"\n  STOPPED ({type(exc).__name__}): {exc}")
        status = 3
    finally:
        for c in (steplog, slog, flog):
            if c:
                c.close()
        # Motors first: the scope restore below can take seconds (VISA timeouts), and a second
        # Ctrl+C during it must not leave the PAX waveplate spinning or a paddle moving.
        # Whatever was connected is closed, even if a later connection failed.
        for fn in (getattr(hw.pc, "stop_all", None),
                   getattr(hw.pax, "close", None),
                   getattr(hw.pc, "close", None),
                   getattr(reader, "restore", None),
                   getattr(hw.scope, "close", None)):
            try:
                if fn:
                    fn()
            except Exception:                                    # noqa: BLE001
                pass

    n_ok = sum(1 for r in rows if r["ok"])
    print(f"\n  recorded {len(rows)} states ({n_ok} usable).  Files: {stem}_*.csv / _meta.json")
    if n_ok < 12:
        print("  too few usable states to analyse.")
        return status or 4
    if not args.no_analyze:
        import cmp_analyze
        # simulated runs never go into the real results log
        cmp_analyze.main([f"{stem}_steps.csv"] + (["--no-log"] if args.simulate else []))
    return status


if __name__ == "__main__":
    sys.exit(main())
