#!/usr/bin/env python3
"""
diag_response.py -- do the photodiode readings actually follow the MPC320?

Use this when cal_mpc320.py gives results that do not respond to the paddles
(e.g. readings frozen for many frames, v_max == v_min, same paddle angles giving
different readings).

    python diag_response.py static --seconds 60
        Paddles do NOT move.  Reads all four channels ~5x/s and prints a line
        only when something changes.  Tells you whether the readings step by
        themselves (scope refresh / source drift) or sit still.

    python diag_response.py move --paddle 2 --step 25
        Moves ONE paddle through a few angles with a long hold after each and
        samples the readings throughout.  Tells you whether the light responds
        to that paddle, and how long it takes.

Compare what the scope's own screen shows (or the PC-DSO software) during the
same test: if the SCREEN trace moves but these readings do not, the problem is
the :MEASure/VAVG read-out; if the screen does not move either, the light is
not being changed by the paddles (fibre routing / spool / wavelength).
"""

import argparse
import statistics
import sys

import cal_common as cc
from cal_common import KEYS, RealClock, ScopeReader, config

SHORT = {"A_H": "Right", "A_V": "Bottom", "B_H": "Top", "B_V": "Left"}


def fmt(frame):
    return "  ".join(f"{config.CH[k].name[:3]} {frame[k]:7.4f}" for k in KEYS)


def changed(a, b, tol):
    return any(abs(a[k] - b[k]) > tol for k in KEYS)


def static(reader, clock, seconds, tol):
    print(f"\n  STATIC test: paddles idle, {seconds:.0f} s.  A line = readings changed by > {tol*1e3:.0f} mV.\n")
    t0 = clock.now()
    last = reader.read_frame()
    print(f"  t={0:6.1f}s  {fmt(last)}   armA={last['A_H']+last['A_V']:.3f}  armB={last['B_H']+last['B_V']:.3f}")
    n, times = 1, []
    distinct = {tuple(round(last[k], 5) for k in KEYS)}
    while clock.now() - t0 < seconds:
        f = reader.read_frame()
        n += 1
        distinct.add(tuple(round(f[k], 5) for k in KEYS))
        if changed(f, last, tol):
            t = clock.now() - t0
            times.append(t)
            print(f"  t={t:6.1f}s  {fmt(f)}   armA={f['A_H']+f['A_V']:.3f}  armB={f['B_H']+f['B_V']:.3f}")
            last = f
    print(f"\n  {n} frames, {len(distinct)} distinct, {len(times)} changes > {tol*1e3:.0f} mV")
    if len(times) > 1:
        gaps = [b - a for a, b in zip(times, times[1:])]
        print(f"  gap between changes: median {statistics.median(gaps):.1f} s "
              f"(min {min(gaps):.1f}, max {max(gaps):.1f})")
    print("  Reading guide:")
    print("    * regular, widely spaced jumps with identical values between them -> the READ-OUT")
    print("      refreshes slowly (scope acquisition / measurement update), not the light.")
    print("    * continuous small wander -> light/source drift (check fibre, laser).")
    print("    * dead flat -> light stable AND scope fine; then test 'move'.")


def go(pc, paddle, target):
    """Move one paddle and return (final_angle_deg, note).

    Two real-hardware behaviours handled here:
      * A move of less than one encoder count (0.124 deg) is a ZERO-LENGTH move:
        the MPC320 never sends MOVE_COMPLETED for it and the driver times out.
        Such moves are skipped.
      * If MOVE_COMPLETED is lost but the paddle did arrive, carry on and say so.
    """
    cpd = getattr(pc, "COUNTS_PER_DEG", 1370.0 / 170.0)
    tgt = round(target * cpd) / cpd                    # snap to the encoder grid
    cur = pc.paddle[paddle].position
    if abs(tgt - cur) < 1.0 / cpd:
        return cur, "already there (zero-length move skipped)"
    try:
        pc.paddle[paddle].move_to(tgt)
        return pc.paddle[paddle].position, ""
    except Exception as exc:
        if type(exc).__name__ != "MoveTimeout":
            raise
        pos = pc.paddle[paddle].position
        if abs(pos - tgt) < 1.0:
            return pos, "MOVE_COMPLETED not received, but the paddle did arrive"
        raise RuntimeError(
            f"paddle {paddle} did not reach {tgt:.2f} deg (stopped at {pos:.2f}). "
            "Check that the paddle is enabled, not blocked, and that Kinesis is closed."
        ) from exc


def move(reader, clock, pc, paddle, step, hold, tol):
    pc.enable()
    pc.velocity = 100
    pc.check_enabled = False
    pc.move_timeout = 8.0
    start = pc.positions()[paddle]
    targets = []
    for sgn in (+1, -1):
        for m in (1, 2):
            a = start + sgn * step * m
            if 0.0 <= a <= 160.0:
                targets.append(a)
    print(f"\n  MOVE test: paddle {paddle}, start {start:.1f} deg, hold {hold:.0f} s per angle, "
          f"visiting {', '.join(f'{a:.0f}' for a in targets)}, then back.\n  Hands off the paddles.\n")

    # Baseline: NO move.  Any change here is drift / slow read-out, not the paddle.
    base = reader.read_frame()
    t1 = clock.now()
    t_drift = None
    while clock.now() - t1 < hold:
        f = reader.read_frame()
        if t_drift is None and changed(f, base, tol):
            t_drift = clock.now() - t1
    print(f"  baseline, no move ({hold:.0f} s):  " + fmt(base))
    print("       " + (f"readings changed by themselves after {t_drift:.1f} s "
                       "-> drift or slow read-out" if t_drift is not None
                       else "readings stayed put"))

    for a in targets + [start]:
        before = reader.read_frame()
        t_move = clock.now()
        pos, note = go(pc, paddle, a)
        t_done = clock.now() - t_move
        t_resp = None
        last = before
        t1 = clock.now()
        while clock.now() - t1 < hold:
            f = reader.read_frame()
            if t_resp is None and changed(f, before, tol):
                t_resp = clock.now() - t_move
            last = f
        print(f"  -> {a:6.1f} deg requested, now at {pos:.2f}  (move {t_done:.2f} s)"
              + (f"  [{note}]" if note else ""))
        print(f"       before {fmt(before)}")
        print(f"       after  {fmt(last)}")
        print("       " + (f"readings first changed {t_resp:.1f} s after the move command"
                            if t_resp is not None else "readings did NOT change at all"))
    print(f"\n  paddle {paddle} back at {pc.paddle[paddle].position:.1f} deg.")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("static", "move"):
        p = sub.add_parser(name)
        cc.add_common_args(p)
        # move test: the paddle changes readings by volts, while read noise is ~10 mV
        # on the Bottom channel, so a 4 mV threshold gives false 'changed by itself'.
        p.add_argument("--tol", type=float, default=0.004 if name == "static" else 0.05,
                       help="change threshold, V")
        if name == "static":
            p.add_argument("--seconds", type=float, default=60.0)
        else:
            p.add_argument("--port", default=None)
            p.add_argument("--paddle", type=int, default=2, choices=(1, 2, 3))
            p.add_argument("--step", type=float, default=25.0, help="deg per step")
            p.add_argument("--hold", type=float, default=4.0, help="seconds sampled per angle")
    args = ap.parse_args(argv)

    if args.simulate:
        import sim_hardware
        sim = sim_hardware.make_sim("mpc")
        clock, scope, pc = sim.clock, sim.scope, sim.mpc
    else:
        clock = RealClock()
        scope = cc.connect_scope_hw()
        pc = None
    reader = ScopeReader(scope, clock, src_settle=args.src_settle, flush=args.flush,
                         timer=args.measure_timer, scale_rule=args.scale_rule)
    try:
        reader.configure(args.timebase)
        print(f"  timebase = {reader.timebase}   src_settle = {reader.src_settle*1e3:.0f} ms")
        if args.cmd == "static":
            static(reader, clock, args.seconds, args.tol)
        else:
            if pc is None:
                from mpc320 import PolarizationController
                pc = PolarizationController.connect(args.port)
            move(reader, clock, pc, args.paddle, args.step, args.hold, args.tol)
    except KeyboardInterrupt:
        print("\n  stopped.")
    finally:
        reader.restore()
        for dev in (pc, scope):
            try:
                dev.close()
            except Exception:
                pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
