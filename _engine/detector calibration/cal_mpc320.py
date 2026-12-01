#!/usr/bin/env python3
"""
cal_mpc320.py -- AUTOMATED detector calibration using the Thorlabs MPC320.

Finds v_max and v_min of all four photodiodes (A_H, A_V, B_H, B_V) by driving
the three MPC320 paddles over the Poincare sphere while the MP720681 scope
reads all four detectors.  No hands on the optics.

    python cal_mpc320.py                 # real hardware, COM port auto-detected
    python cal_mpc320.py --port COM7
    python cal_mpc320.py --simulate      # dry run against the software model

HOW IT IS FAST
--------------
 1. Every state visited is read on ALL FOUR channels, so one visit updates all
    eight extremes at once.
 2. Phase 1  COARSE SCAN  - a snake-ordered grid over the three paddles
    (default 4x4x4 = 64 states, one paddle moves per step).  Gets within a few
    tens of degrees of every extreme.
 3. Phase 2  REFINE       - for each of the 8 extremes, coordinate search with
    parabolic interpolation and shrinking steps (12, 4, 1.5, 0.5 deg).  Maxima
    and minima of the same arm are refined back-to-back so the second one starts
    warm (usually 2x quicker).
 4. Phase 3  CONFIRM      - revisit each extreme, take N slow settled readings
    of the target channel, report the MEAN.  This removes the downward bias
    that "min of a noisy stream" would otherwise put into v_min, and catches any
    stale reading that slipped into the search.
 Typical total: 2-4 minutes.  (Manual sweeping takes 10-20.)

OUTPUT (in --out-dir, default: this folder)
    detector_calibration_results.csv     one row per detector per run (appended)
    raw_<runid>_mpc320.csv               every frame read, with paddle angles

PREREQUISITES
    * Light must pass through the MPC320 fibre paddles BEFORE the polarimeter
      (source -> SMF fibre -> MPC320 -> collimator -> polarimeter).
    * Source power stable for the few minutes of the run.
    * Detector gain switch at config.GAIN (the calibration is gain-specific).
    * Close Kinesis / PC-DSO software - they hold the COM / USB ports.
    * Never turn the paddles by hand.
"""

from __future__ import annotations

import argparse
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import cal_common as cc
from cal_common import (KEYS, ChannelResult, RawLog, RealClock, ReadError,
                        ScopeReader, Tracker, VirtualClock, config)


class ResponseError(RuntimeError):
    """Readings did not respond to the paddles."""


class MoveFailed(RuntimeError):
    """A paddle would not go where it was told, even after a retry."""


class MpcCalibrator:
    def __init__(self, pc, reader: ScopeReader, tracker: Tracker, clock,
                 raw: RawLog, lo: float, hi: float, settle: float,
                 noise: Dict[str, float]):
        self.pc, self.reader, self.tracker, self.clock = pc, reader, tracker, clock
        self.raw, self.lo, self.hi, self.settle = raw, lo, hi, settle
        self.noise = noise
        self.pos: List[Optional[float]] = [None, None, None]
        self.raw_frames: List[Tuple[float, ...]] = []     # coarse-phase readings
        self.evals = 0
        self.lost_completions = 0      # MOVE_COMPLETED not received, paddle had arrived
        self.t0 = clock.now()

    # ---- motion + read ----------------------------------------------------
    def clamp(self, p: Sequence[float]) -> Tuple[float, float, float]:
        """Limit to [lo, hi] and snap to the MPC320's encoder grid.

        The unit positions in whole encoder counts (1370 counts = 170 deg, i.e.
        0.124 deg).  A request smaller than one count would be a zero-length
        move, for which no MOVE_COMPLETED may ever arrive -> a needless timeout.
        Snapping here means 'commanded' == 'actual' and such moves are skipped.
        """
        cpd = getattr(self.pc, "COUNTS_PER_DEG", 1370.0 / 170.0)
        snap = lambda x: round(float(x) * cpd) / cpd                    # noqa: E731
        return tuple(min(self.hi, max(self.lo, snap(x))) for x in p)    # type: ignore

    MIN_MOVE_COUNTS = 2     # smaller requests are not sent (see goto)

    def goto(self, p: Sequence[float]) -> Tuple[float, float, float]:
        """Move to p (snapped to the encoder grid).  Returns the angles ACTUALLY set.

        A change of less than MIN_MOVE_COUNTS encoder counts (0.25 deg) is NOT
        sent: it is inside the motor's positioning dead-band, where the MPC320
        may never answer with MOVE_COMPLETED and the driver then waits out its
        full timeout.  The paddle simply stays where it is and that angle is used.
        """
        cpd = getattr(self.pc, "COUNTS_PER_DEG", 1370.0 / 170.0)
        p = list(self.clamp(p))
        moves = {}
        for i in range(3):
            if self.pos[i] is None:
                moves[i + 1] = p[i]
            else:
                diff = abs(p[i] - self.pos[i])
                if diff * cpd >= self.MIN_MOVE_COUNTS - 1e-9:
                    moves[i + 1] = p[i]
                else:
                    p[i] = self.pos[i]               # too small to move: keep position
        if moves:
            self._move(moves)
            for i in range(3):
                p[i] = self.pos[i]                    # the angle actually reached
            # let the VAVG window refill with the NEW light before reading
            self.clock.sleep(self.reader.flush_s + self.settle)
        return tuple(p)                               # type: ignore

    def _send_moves(self, moves: Dict[int, float]) -> None:
        if len(moves) == 1:
            n, a = next(iter(moves.items()))
            self.pc.paddle[n].move_to(a)
        else:
            self.pc.move_all(moves)

    def _where(self, paddles) -> Dict[int, Optional[float]]:
        out: Dict[int, Optional[float]] = {}
        for n in paddles:
            try:
                out[n] = self.pc.paddle[n].position
            except Exception:
                out[n] = None
        return out

    def _move(self, moves: Dict[int, float]) -> None:
        """Send the move.  If MOVE_COMPLETED never arrives, check where each
        paddle really is and retry once.  A paddle that ends up within a few
        counts of its target (inside the motor's positioning dead-band) is
        accepted at its ACTUAL position; only a paddle that is genuinely not
        moving aborts the run, with a precise message."""
        cpd = getattr(self.pc, "COUNTS_PER_DEG", 1370.0 / 170.0)
        tol, small = 2.0 / cpd, 6.0 / cpd

        def shortfall():
            where = self._where(moves)
            return {n: (a, where[n]) for n, a in moves.items()
                    if where[n] is None or abs(where[n] - a) > tol}

        actual: Dict[int, float] = {}
        try:
            self._send_moves(moves)
        except Exception as exc:
            if type(exc).__name__ != "MoveTimeout":
                raise
            self.lost_completions += 1
            bad = shortfall()
            if bad:
                try:
                    self._send_moves({n: a for n, (a, _) in bad.items()})
                except Exception as exc2:
                    if type(exc2).__name__ != "MoveTimeout":
                        raise
                bad = shortfall()
            hard = {n: v for n, v in bad.items() if v[1] is None or abs(v[1] - v[0]) > small}
            if hard:
                details = []
                for n, (want, got) in hard.items():
                    try:
                        flags = ",".join(self.pc.paddle[n].status().flags)
                    except Exception:
                        flags = "status unavailable"
                    details.append(f"paddle {n}: wanted {want:.2f} deg, at "
                                   f"{'?' if got is None else f'{got:.2f}'} deg [{flags}]")
                raise MoveFailed(
                    "The MPC320 did not reach the commanded position after a retry:\n    "
                    + "\n    ".join(details)
                    + "\n  Check the paddle is enabled and free to move, the USB cable, "
                      "and that Kinesis is closed.") from exc
            actual = {n: got for n, (_, got) in bad.items()}      # dead-band: use real angle
        for n, a in moves.items():
            self.pos[n - 1] = actual.get(n, a)

    def evaluate(self, p: Sequence[float], phase: str) -> Dict[str, float]:
        p = self.goto(p)
        frame = self.reader.read_frame()
        t = self.clock.now() - self.t0
        self.tracker.update(frame, {"p": p, "phase": phase}, t)
        self.raw.write(t, p, phase, frame)
        if phase == "coarse":
            self.raw_frames.append(tuple(frame[k] for k in KEYS))
        self.evals += 1
        return frame

    # ---- phase 1 ----------------------------------------------------------
    @staticmethod
    def snake(n: int):
        """(i, j, k) index triples, boustrophedon so ONE paddle moves per step."""
        for i in range(n):
            jr = range(n) if i % 2 == 0 else range(n - 1, -1, -1)
            for jj, j in enumerate(jr):
                kr = range(n - 1, -1, -1) if (i * n + jj) % 2 else range(n)
                for k in kr:
                    yield i, j, k

    def coarse_scan(self, grid: int) -> None:
        levels = [self.lo + (self.hi - self.lo) * i / (grid - 1) for i in range(grid)]
        total = grid ** 3
        for idx, (i, j, k) in enumerate(self.snake(grid), 1):
            self.evaluate((levels[i], levels[j], levels[k]), "coarse")
            if idx % 16 == 0 or idx == total:
                print(f"    coarse {idx:>3}/{total}   t = {self.clock.now()-self.t0:6.1f} s")

    def require_response(self) -> None:
        """Abort if the readings did not follow the paddles during the coarse scan.

        64 different paddle states must give many different readings.  In a real
        run that failed, only 5 distinct values appeared in 188 frames and the
        SAME paddle angles gave different readings -- the numbers were being
        refreshed (or the light changed) independently of the paddles, so every
        'extreme' was meaningless.  Refining on such data wastes minutes and
        produces a plausible-looking but wrong CSV, so stop here instead.
        """
        rows = self.raw_frames
        distinct = len({tuple(round(v, 4) for v in r) for r in rows})
        spread = max((max(c) - min(c)) for c in zip(*rows)) if rows else 0.0
        frac = distinct / max(1, len(rows))
        print(f"      response check: {distinct} distinct readings in {len(rows)} states "
              f"({100*frac:.0f} %)")
        if frac < 0.5 or spread < 0.05:
            raise ResponseError(
                f"The photodiode readings do NOT follow the paddles ({distinct} distinct "
                f"values in {len(rows)} states).\n"
                "  Refining/confirming on this data would give meaningless extremes.\n"
                "  Run:  python diag_response.py static   and   python diag_response.py move\n"
                "  to find out whether the scope read-out is stale or the light is not being\n"
                "  changed by the paddles.")

    # ---- phase 2 ----------------------------------------------------------
    def refine(self, key: str, sense: int, deltas: Sequence[float],
               max_evals: int = 70, start: Optional[Sequence[float]] = None
               ) -> Tuple[float, float, float]:
        """Coordinate search with parabolic vertex.  sense +1 = maximise V.

        Starts from the tracker's best state for (key, sense), or from `start`
        if given (used by the polish step so it follows drift).  Returns the
        best paddle angles found.
        """
        sgn = -1.0 if sense > 0 else 1.0          # we MINIMISE g = sgn * V
        if start is not None:
            p = list(start)
            ds = list(deltas)
        else:
            st = (self.tracker.smax if sense > 0 else self.tracker.smin)[key]
            p = list(st["p"])
            warm = st["phase"] != "coarse"
            ds = [d for d in deltas if not (warm and d > 4.0)]
        span = max(self.tracker.vmax[key] - self.tracker.vmin[key], 0.1)
        tol = max(3.0 * self.noise.get(key, 0.0), 2e-4 * span)
        e0 = self.evals

        f = sgn * self.evaluate(p, "refine")[key]
        for d in ds:
            f_start = f
            for axis in range(3):
                if self.evals - e0 > max_evals:
                    break
                x = p[axis]
                xm, xp = max(self.lo, x - d), min(self.hi, x + d)
                pts = {x: f}
                for xx in (xm, xp):
                    if abs(xx - x) > 1e-6:
                        q = p.copy()
                        q[axis] = xx
                        pts[xx] = sgn * self.evaluate(q, "refine")[key]
                if len(pts) == 3:                      # parabola through 3 points
                    fm, f0, fp = pts[xm], pts[x], pts[xp]
                    den = fm - 2.0 * f0 + fp
                    if den > 1e-12 and abs((x - xm) - (xp - x)) < 1e-6:
                        xv = min(xp, max(xm, x + 0.5 * d * (fm - fp) / den))
                        if abs(xv - x) > 0.05 * d and all(abs(xv - z) > 1e-6 for z in pts):
                            q = p.copy()
                            q[axis] = xv
                            pts[xv] = sgn * self.evaluate(q, "refine")[key]
                xb = min(pts, key=pts.get)             # best evaluated point
                p[axis], f = xb, pts[xb]
            # Maxima are flat-topped and a 5 mV error on 6 V is irrelevant, so
            # they may stop early.  NULLS are the sensitive quantity (5 mV on a
            # 20 mV null is a 25 % error) -> always run every step size.
            if sense > 0 and f_start - f < tol and d <= 1.5:
                break                                   # converged
            if self.evals - e0 > max_evals:
                break
        return self.clamp(p)

    # ---- phase 3 ----------------------------------------------------------
    def confirm(self, n: int, settle: float,
                polish: Sequence[float] = ()) -> List[ChannelResult]:
        """Re-measure each extreme.

        polish: small step sizes for a short local re-search RIGHT BEFORE each
        reading.  The fibre drifts a few degrees on the sphere per 30 s, so a
        null found a minute ago is no longer exactly at the stored paddle angles;
        re-centring just before averaging follows it.
        """
        out: List[ChannelResult] = []
        for key in KEYS:
            vals: Dict[str, Tuple[float, float, str]] = {}
            overflow = False
            for sense, name in ((+1, "max"), (-1, "min")):
                st = (self.tracker.smax if sense > 0 else self.tracker.smin)[key]
                p = st["p"]
                if polish:
                    p = self.refine(key, sense, polish, max_evals=30, start=p)
                p = self.goto(p)
                mean, sd = self.reader.read_avg(key, n, settle)
                vals[name] = (mean, sd, cc.describe_state(p))
                if sense > 0:                       # scope is still on this channel
                    overflow = bool(self.reader.overflowing())
            out.append(ChannelResult(
                key, v_max=vals["max"][0], v_min=vals["min"][0],
                v_max_seen=self.tracker.vmax[key], v_min_seen=self.tracker.vmin[key],
                v_max_std=vals["max"][1], v_min_std=vals["min"][1],
                v_max_state=vals["max"][2], v_min_state=vals["min"][2],
                overflow_at_max=overflow))
        return out

    def unconfirmed(self) -> List[ChannelResult]:
        return [ChannelResult(
            k, self.tracker.vmax[k], self.tracker.vmin[k],
            self.tracker.vmax[k], self.tracker.vmin[k],
            v_max_state=cc.describe_state((self.tracker.smax[k] or {}).get("p")),
            v_min_state=cc.describe_state((self.tracker.smin[k] or {}).get("p")))
            for k in KEYS]


# Order matters.  In each arm, "port X max" and "partner port Y min" occur at
# (nearly) the same input state, so partners are refined back-to-back and the
# second starts warm.  The NULL is refined FIRST because it is the sensitive
# one; the maximum then starts already at the null's precise state.
TARGETS = [("A_V", -1), ("A_H", +1), ("A_H", -1), ("A_V", +1),
           ("B_H", -1), ("B_V", +1), ("B_V", -1), ("B_H", +1)]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="Automated 4-detector max/min calibration with the MPC320",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    cc.add_common_args(ap)
    ap.add_argument("--port", default=None, help="MPC320 COM port (default: auto-detect)")
    ap.add_argument("--serial", default=None, help="8-digit APT serial to disambiguate")
    ap.add_argument("--grid", type=int, default=4,
                    help="coarse grid points per paddle (4 -> 64 states, 5 -> 125)")
    ap.add_argument("--range", nargs=2, type=float, default=(0.0, 160.0),
                    metavar=("LO", "HI"), help="paddle angle limits, deg")
    ap.add_argument("--velocity", type=int, default=100, help="paddle speed, %% of 400 deg/s")
    ap.add_argument("--deltas", default="12,4,1.5,0.5",
                    help="refinement step sizes, deg, comma separated")
    ap.add_argument("--confirm", type=int, default=6,
                    help="readings averaged per extreme in the confirm phase")
    ap.add_argument("--polish", default="2.0,0.7",
                    help="step sizes (deg) for the drift-following re-search before each "
                         "confirmation; empty string disables")
    ap.add_argument("--settle", type=float, default=0.03,
                    help="extra wait after each paddle move, s")
    ap.add_argument("--yes", action="store_true", help="do not wait for ENTER before moving")
    args = ap.parse_args(argv)

    deltas = [float(x) for x in args.deltas.split(",") if x.strip()]
    run_id = cc.new_run_id()
    out_dir = cc.Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    print("\n" + "=" * 70)
    print("  4-detector calibration  --  MPC320 automated search")
    print("=" * 70)
    print(f"  detector GAIN must be {getattr(config, 'GAIN', '?')} "
          "(calibration is gain-specific)")

    # ---- connect ----------------------------------------------------------
    sim = None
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
    raw = RawLog(out_dir / f"raw_{run_id}_mpc320.csv", ["paddle1", "paddle2", "paddle3"])
    tracker = Tracker(median=1)
    interrupted = False
    results: List[ChannelResult] = []
    noise: Dict[str, float] = {k: 0.0 for k in KEYS}
    t_start = clock.now()
    cal: Optional[MpcCalibrator] = None
    try:
        reader.configure(args.timebase)
        print(f"  timebase {reader.timebase}, flush {reader.flush_s*1e3:.0f} ms after each move")
        if reader.flush_s > 0.5:
            print("  !! flush > 0.5 s: the scope timebase is slow, every move waits for it.\n"
                  "     Re-run with --timebase 5.0ms (DC levels do not care) to go much faster.")

        pc.enable()
        pc.velocity = args.velocity
        pc.check_enabled = False          # skip a status round-trip before every move
        pc.move_timeout = 3.0              # a move takes < 0.5 s; don't wait 8 s on a lost reply
        start = pc.positions()
        print(f"  paddles start at {', '.join(f'{start[n]:.1f}' for n in (1, 2, 3))} deg;"
              f" range {args.range[0]:g}-{args.range[1]:g}, speed {args.velocity}%")

        if not args.no_timing_check:
            print("\n  [0] checking the scope reads fresh values ...")
            noise = cc.timing_check(reader)
            cc.measure_drift(reader)

        if not args.yes and not args.simulate:
            print("\n  The paddles are about to move.  Hands off the paddles, light ON,"
                  "\n  fibre secured.  Ctrl+C at any time stops and saves what was found.")
            input("  Press ENTER to start > ")

        cal = MpcCalibrator(pc, reader, tracker, clock, raw, args.range[0], args.range[1],
                            args.settle, noise)
        cal.pos = [start[1], start[2], start[3]]
        cal.t0 = clock.now()

        print(f"\n  [1] coarse scan: {args.grid**3} states")
        cal.coarse_scan(args.grid)
        t1 = clock.now() - cal.t0
        print("      best so far (V):  " + "  ".join(
            f"{k} {tracker.vmin[k]:.4f}..{tracker.vmax[k]:.3f}" for k in KEYS))
        cal.require_response()

        print(f"\n  [2] refining 8 extremes   (t = {t1:.0f} s)")
        for key, sense in TARGETS:
            e0 = cal.evals
            before = tracker.vmax[key] if sense > 0 else tracker.vmin[key]
            cal.refine(key, sense, deltas)
            after = tracker.vmax[key] if sense > 0 else tracker.vmin[key]
            print(f"    {key} {'max' if sense > 0 else 'min'}: "
                  f"{before:.5f} -> {after:.5f} V   ({cal.evals-e0} evals, "
                  f"t = {clock.now()-cal.t0:.0f} s)")

        print(f"\n  [3] polishing + confirming extremes ({args.confirm} readings each)")
        polish = [float(x) for x in args.polish.split(",") if x.strip()]
        results = cal.confirm(args.confirm, settle=0.1, polish=polish)

    except KeyboardInterrupt:
        interrupted = True
        print("\n  interrupted - stopping paddles and saving what was found so far.")
    except ReadError as exc:
        interrupted = True
        print(f"\n  SCOPE READ FAILED: {exc}")
    except MoveFailed as exc:
        interrupted = True
        print(f"\n  PADDLE MOVE FAILED: {exc}\n  Saving what was found so far.")
    except ResponseError as exc:
        print(f"\n  STOPPED - NO RESULTS SAVED.\n  {exc}\n  (raw frames so far: {raw.path})")
        raw.close()
        reader.restore()
        try:
            pc.stop_all()
        except Exception:
            pass
        return 2
    finally:
        try:
            pc.stop_all()
        except Exception:
            pass

    duration = clock.now() - t_start
    if interrupted:
        if cal is None or tracker.n == 0:
            print("  nothing measured.")
        else:
            results = cal.unconfirmed()
            print("  (values below are UNCONFIRMED search extremes)")

    if results:
        cc.print_summary(results, reader)
        cc.sanity_report(results, reader, noise)
        cc.print_config_patch(results)
        csv_path = out_dir / "detector_calibration_results.csv"
        cc.write_results(csv_path, run_id, "mpc320" + ("_unconfirmed" if interrupted else ""),
                         results, reader, tracker.n, duration)
        if cal and cal.lost_completions:
            print(f"\n  note: {cal.lost_completions} MOVE_COMPLETED message(s) were lost; each time the "
                  "paddle was verified at its target (or retried) before continuing.")
        print(f"\n  evaluations: {cal.evals if cal else 0}, frames: {tracker.n}, "
              f"{'virtual ' if sim else ''}duration: {duration:.0f} s")
        print(f"  results -> {csv_path}")
        print(f"  raw log -> {raw.path}\n")
    raw.close()
    reader.restore()
    for dev in (pc, scope):
        try:
            dev.close()
        except Exception:
            pass
    return 130 if interrupted else 0


if __name__ == "__main__":
    sys.exit(main())
