#!/usr/bin/env python3
"""
cal_manual.py -- detector calibration with the HAND-ROTATED free-space QWP / HWP.

The script streams all four photodiodes from the MP720681 as fast as the scope
allows (~5 frames/s) and keeps a running MIN and MAX for each one while YOU
rotate the waveplates.  Press ENTER when done; results go to CSV.

    python cal_manual.py
    python cal_manual.py --timebase 5.0ms      # faster-settling readings
    python cal_manual.py --simulate            # dry run with a scripted "operator"

WHAT YOU HAVE TO FIND  (four polarisation states; the screen shows your progress)
    +s1 :  A_H (Right) max   and  A_V (Bottom) min      light linear, H  at the arm-A PBS
    -s1 :  A_V (Bottom) max  and  A_H (Right)  min      light linear, V  at the arm-A PBS
    +s3 :  B ports, one at max and the other at min     light circular (one handedness)
    -s3 :  the same two ports, swapped                  light circular (other handedness)
  Which B port lights up for which handedness does not matter for this
  calibration - only that you reach BOTH ends for BOTH B detectors.

SUGGESTED SWEEP  (any order of the two plates works; see README for the why)
  1. Rotate the HWP slowly through a full 180 deg.  A_H / A_V swing between
     their max and min twice.  Note the angles where each is extreme.
  2. Park the HWP at an angle where A_H ~ A_V (s1 ~ 0).  Rotate the QWP through
     a full 180 deg.  B_H / B_V swing between max and min.
  3. TRIM: nulls are the delicate part (a null is ~0.1 - 1 % of full scale).
     Watch ONE channel's "now" value and creep both plates until it bottoms out;
     the partner channel of that arm will be at its max at the same time.
  4. Repeat the trim for each of the 4 nulls.  The line "improved s ago" tells you
     when a limit has stopped moving.  Press ENTER when all eight have settled.

Readings are passed through a 3-frame running median before they can become a
new extreme, so one glitchy frame cannot poison the result.  The RAW stream is
logged untouched.

OUTPUT (in --out-dir, default: this folder)
    detector_calibration_results.csv     one row per detector per run (appended)
    raw_<runid>_manual.csv               every frame read
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import threading
from typing import Dict, List, Optional

import cal_common as cc
from cal_common import (KEYS, ChannelResult, RawLog, RealClock, ReadError,
                        ScopeReader, Tracker, config)


GUIDE = """
  FIND FOUR STATES (the table below shows your progress):
    +s1 : A_H max  & A_V min      linear light, H at the arm-A PBS
    -s1 : A_V max  & A_H min      linear light, V at the arm-A PBS
    +s3 : B ports at their extremes (circular, one handedness)
    -s3 : the same two B ports swapped (other handedness)
  1. Rotate the HWP slowly through 180 deg  (A_H / A_V swing max <-> min).
  2. Park the HWP where A_H ~ A_V, rotate the QWP through 180 deg (B swings).
  3. TRIM each null: creep both plates until that channel's 'now' bottoms out.
  4. 'improved ago' shows when a limit has stopped moving.  ENTER when all
     eight have settled (min improved ago >= ~20 s is a good sign).
"""


class LiveDisplay:
    """Redraws a small status block in place (ANSI) or prints lines if piped."""

    def __init__(self) -> None:
        self.tty = sys.stdout.isatty()
        self.lines = 0
        self.last = -1e9
        if self.tty and os.name == "nt":
            os.system("")                      # switch on ANSI/VT in Windows consoles

    def draw(self, now: float, t: float, frame: Dict[str, float], tr: Tracker,
             nframes: int, fps: float, ago_max: Dict[str, float],
             ago_min: Dict[str, float]) -> None:
        if now - self.last < 0.25:
            return
        self.last = now
        if not self.tty:
            if int(t) % 15 == 0 and int(t) != getattr(self, "_p", -1):
                self._p = int(t)
                print(f"   t={t:6.0f}s frames={nframes}  "
                      + "  ".join(f"{k} {tr.vmin[k]:.4f}..{tr.vmax[k]:.3f}" for k in KEYS))
            return
        w = 14
        head = "".join(f"{k + ' ' + config.CH[k].name:>{w}}" for k in KEYS)
        def row(label, vals):
            return f"   {label:<16}" + "".join(f"{v:>{w}}" for v in vals)
        pct = [f"{tr.vmax[k]:.4f} ({100*tr.vmax[k]/config.CH[k].v_max:3.0f}%)"
               if tr.vmax[k] > -math.inf else "-" for k in KEYS]
        mins = [f"{tr.vmin[k]*1e3:.2f} mV" if tr.vmin[k] < math.inf else "-" for k in KEYS]
        old_min = [f"({config.CH[k].v_min*1e3:.2f})" for k in KEYS]
        block = [
            f"  t = {t:6.1f} s    frames = {nframes}    {fps:4.1f} fps       "
            "[ENTER] = finish",
            f"   {'':<16}{head}",
            row("now (V)", [f"{frame[k]:.5f}" for k in KEYS]),
            row("max seen", pct),
            row("max improved ago", [f"{ago_max[k]:5.0f} s" for k in KEYS]),
            row("min seen", mins),
            row("  old min", old_min),
            row("min improved ago", [f"{ago_min[k]:5.0f} s" for k in KEYS]),
        ]
        if self.lines:
            sys.stdout.write(f"\x1b[{self.lines}A")
        for ln in block:
            sys.stdout.write("\x1b[2K" + ln + "\n")
        sys.stdout.flush()
        self.lines = len(block)


def run_manual(reader: ScopeReader, tr: Tracker, clock, raw: RawLog, stop,
               display: Optional[LiveDisplay], noise: Dict[str, float],
               idle_stop: float = 0.0) -> int:
    """Main acquisition loop.  `stop()` -> True ends it.  Returns frames read."""
    t0 = clock.now()
    best_max = {k: -math.inf for k in KEYS}        # last SIGNIFICANT best
    best_min = {k: math.inf for k in KEYS}
    t_sig = 0.0
    t_max = {k: 0.0 for k in KEYS}
    t_min = {k: 0.0 for k in KEYS}
    frames = 0
    while not stop():
        try:
            frame = reader.read_frame()
        except ReadError as exc:
            print(f"\n  scope read problem: {exc}  (retrying)")
            continue
        t = clock.now() - t0
        frames += 1
        tr.update(frame, None, t)
        raw.write(t, [], "manual", frame)

        for k in KEYS:                              # "significant" = beyond noise
            thr = max(2.0 * noise.get(k, 0.0), 5e-4 * config.CH[k].v_max)
            if tr.vmax[k] > best_max[k] + (thr if best_max[k] > -math.inf else 0):
                best_max[k], t_max[k], t_sig = tr.vmax[k], t, t
            if tr.vmin[k] < best_min[k] - (min(thr, 0.2 * abs(best_min[k]))
                                           if best_min[k] < math.inf else 0):
                best_min[k], t_min[k], t_sig = tr.vmin[k], t, t

        if display is not None and tr.n >= tr.median:
            fps = frames / t if t > 0 else 0.0
            display.draw(clock.now(), t, frame, tr, frames, fps,
                         {k: t - t_max[k] for k in KEYS}, {k: t - t_min[k] for k in KEYS})
        if idle_stop > 0 and t > 30 and t - t_sig > idle_stop:
            print(f"\n  nothing improved for {idle_stop:.0f} s - finishing.")
            break
    return frames


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="Manual-waveplate 4-detector max/min calibration",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    cc.add_common_args(ap)
    ap.add_argument("--duration", type=float, default=0.0,
                    help="stop automatically after this many seconds (0 = until ENTER)")
    ap.add_argument("--idle-stop", type=float, default=0.0,
                    help="stop if no extreme improved for this many seconds (0 = never)")
    ap.add_argument("--median", type=int, default=3,
                    help="running-median length applied before an extreme is accepted")
    args = ap.parse_args(argv)

    run_id = cc.new_run_id()
    out_dir = cc.Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    print("\n" + "=" * 70)
    print("  4-detector calibration  --  manual QWP / HWP sweep")
    print("=" * 70)
    print(f"  detector GAIN must be {getattr(config, 'GAIN', '?')} "
          "(calibration is gain-specific)")

    sim = None
    if args.simulate:
        import sim_hardware
        sim = sim_hardware.make_sim("manual")
        clock, scope = sim.clock, sim.scope
        print("  SIMULATION MODE - a scripted raster stands in for your hands.")
    else:
        clock = RealClock()
        scope = cc.connect_scope_hw()

    reader = ScopeReader(scope, clock, src_settle=args.src_settle, flush=args.flush,
                         timer=args.measure_timer, scale_rule=args.scale_rule)
    raw = RawLog(out_dir / f"raw_{run_id}_manual.csv", [])
    tr = Tracker(median=max(1, args.median))
    noise = {k: 0.0 for k in KEYS}
    t_start = clock.now()
    frames = 0
    try:
        reader.configure(args.timebase)
        if not args.no_timing_check:
            print("\n  checking the scope reads fresh values (leave the waveplates still) ...")
            noise = cc.timing_check(reader)

        stop_evt = threading.Event()
        if args.simulate:
            limit = sim.manual_duration
            stop = lambda: clock.now() - t_start >= limit            # noqa: E731
            display = None
        else:
            print(GUIDE)
            input("  Press ENTER to start streaming > ")
            threading.Thread(target=lambda: (sys.stdin.readline(), stop_evt.set()),
                             daemon=True).start()
            dl = args.duration
            stop = lambda: stop_evt.is_set() or (dl > 0 and clock.now() - t_start >= dl)  # noqa: E731
            display = LiveDisplay()
            print()

        t_start = clock.now()
        if sim is not None:
            sim.start_operator()
        frames = run_manual(reader, tr, clock, raw, stop, display, noise, args.idle_stop)
    except KeyboardInterrupt:
        print("\n  stopped.")
    except ReadError as exc:
        print(f"\n  SCOPE READ FAILED: {exc}")
    finally:
        raw.close()
        reader.restore()
        try:
            scope.close()
        except Exception:
            pass

    duration = clock.now() - t_start
    print("\n")
    if tr.n < max(5, tr.median):
        print("  too few frames to report - nothing saved.")
        return 1

    results: List[ChannelResult] = [ChannelResult(
        k, tr.vmax[k], tr.vmin[k], tr.vmax[k], tr.vmin[k],
        v_max_state=f"t={tr.tmax[k]:.1f}s", v_min_state=f"t={tr.tmin[k]:.1f}s")
        for k in KEYS]
    cc.print_summary(results, reader)
    cc.sanity_report(results, reader, noise)
    cc.print_config_patch(results)
    print("\n  NOTE: a hand-found null is an UPPER bound on the true null - if any v_min "
          "is much\n  above the old one, creep that channel down further and re-run.")
    csv_path = out_dir / "detector_calibration_results.csv"
    cc.write_results(csv_path, run_id, "manual", results, reader, frames, duration)
    print(f"\n  frames: {frames}, {'virtual ' if sim else ''}duration: {duration:.0f} s")
    print(f"  results -> {csv_path}")
    print(f"  raw log -> {raw.path}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
