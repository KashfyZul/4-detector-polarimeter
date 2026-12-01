"""
Start-up dark scan: re-measure v_dark_bg once per program run.

    main.py -> cli.run() -> connect scope -> session_dark.run_startup(scope)

The result is held in calibration._SESSION_OFFSET and subtracted from LIVE
readings only (calibration.normalise).  config.CH -- v_max, v_min, v_dark_bg,
v_dark_tr -- is read but never written.

WHY THE DEFAULT IS "delta" AND NOT THE WHOLE DARK
  normalise() computes ((V - d) - (Vmin - d)) / (Vmax - Vmin).  Vmin and Vmax
  were measured with the old dark d_old already inside them.  Subtracting the
  full new dark d_new from V alone would remove it a second time; only the
  CHANGE of zero since calibration, d_new - d_old, is new information.
  (config.SESSION_DARK_MODE = "absolute" gives the literal behaviour.)

HOW THE READING IS DONE
  One channel at a time: switch :MEASure:SOURce, wait for the measurement engine
  to refresh (>= 1.5 x :MEASure:TIMer, so a stale value from the previous channel
  cannot leak in), discard one reading, then take N readings spaced by more than
  the refresh interval so they are independent.  At the scope's default 200 ms
  timer that is about 10 s for four channels at N = 10.
"""

import csv
import math
import os
import statistics
import time
from datetime import datetime

import calibration
import config
from mp720681 import ScopeError, parse_value

NOT_CALCULABLE = 9.9e36


# ---------------------------------------------------------------------------
#  Measurement
# ---------------------------------------------------------------------------

def _timer(scope) -> float:
    """Measurement refresh interval, seconds (default 200 ms if unreadable)."""
    try:
        t = scope.measure.timer
    except Exception:
        t = None
    if t is None or not (0.0 < t <= 5.0):
        return 0.2
    return max(0.02, t)


def measure_dark(scope, n: int = 10, sleep=time.sleep) -> dict:
    """Mean / std / sem of n VAVG readings for every channel in config.ORDER.

    Returns {key: {"mean": V, "std": V, "sem": V, "n": int}}.
    Raises ScopeError if a channel yields too few valid readings.
    """
    timer = _timer(scope)
    settle = max(0.3, 1.5 * timer)
    spacing = 1.2 * timer
    out = {}
    for key in config.ORDER:
        ch = config.CH[key].channel_num
        scope.measure.source = ch
        sleep(settle)
        vals = []
        attempts = 0
        scope.query(":MEASure:VAVG?")                      # discard the first value
        while len(vals) < n and attempts < 3 * n:
            attempts += 1
            sleep(spacing)
            try:
                v = parse_value(scope.query(":MEASure:VAVG?"))
            except Exception:
                v = None
            if v is None or abs(v) >= NOT_CALCULABLE * 0.99:
                continue
            vals.append(v)
        if len(vals) < max(3, n // 2):
            raise ScopeError(f"{key} (CH{ch}): only {len(vals)} valid readings of {n}")
        sd = statistics.stdev(vals) if len(vals) > 1 else 0.0
        out[key] = {"mean": statistics.fmean(vals), "std": sd,
                    "sem": sd / math.sqrt(len(vals)), "n": len(vals)}
    return out


def offsets_from(stats: dict, mode: str) -> dict:
    """{scope channel number: volts to subtract from live readings}."""
    offs = {}
    for key, s in stats.items():
        c = config.CH[key]
        offs[c.channel_num] = (s["mean"] - c.v_dark_bg) if mode == "delta" else s["mean"]
    return offs


# ---------------------------------------------------------------------------
#  Log + display
# ---------------------------------------------------------------------------

def _log(stats: dict, offs: dict, mode: str) -> None:
    path = getattr(config, "SESSION_DARK_LOG", None)
    if not path:
        return
    new = not os.path.exists(path)
    try:
        with open(path, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["timestamp", "mode", "key", "detector", "scope_channel",
                            "config_v_dark_bg_V", "session_dark_V", "sem_V", "samples",
                            "offset_subtracted_V"])
            ts = datetime.now().isoformat(timespec="seconds")
            for key in config.ORDER:
                c, s = config.CH[key], stats[key]
                w.writerow([ts, mode, key, c.name, c.channel_num, c.v_dark_bg,
                            f"{s['mean']:.6f}", f"{s['sem']:.6f}", s["n"],
                            f"{offs[c.channel_num]:.6f}"])
        print(f"  session dark logged to {path}")
    except OSError as exc:
        print(f"  (could not write {path}: {exc})")


def _table(stats: dict, offs: dict) -> None:
    print(f"\n   {'port':<5}{'det':<8}{'config dark_bg':>15}{'session dark':>14}"
          f"{'sem':>9}{'subtract':>11}")
    for key in config.ORDER:
        c, s = config.CH[key], stats[key]
        print(f"   {key:<5}{c.name:<8}{c.v_dark_bg*1e3:>12.2f} mV{s['mean']*1e3:>11.2f} mV"
              f"{s['sem']*1e3:>6.2f} mV{offs[c.channel_num]*1e3:>8.2f} mV")


# ---------------------------------------------------------------------------
#  Entry point
# ---------------------------------------------------------------------------

def run_startup(scope, input_fn=input, sleep=time.sleep) -> bool:
    """Interactive start-up scan.  Returns True if session offsets were applied.

    Never raises for a measurement problem: on any failure or skip the program
    simply continues with no session offset (identical to the old behaviour).
    """
    calibration.clear_session_offsets()
    if not getattr(config, "SESSION_DARK_SCAN", False):
        return False

    mode = str(getattr(config, "SESSION_DARK_MODE", "delta")).lower()
    if mode not in ("delta", "absolute"):
        print(f"\n  !! config.SESSION_DARK_MODE = {mode!r} is not 'delta' or 'absolute'; "
              "dark scan skipped.")
        return False
    n = int(getattr(config, "SESSION_DARK_SAMPLES", 10))
    max_dev = float(getattr(config, "SESSION_DARK_MAX_DEV_V", 0.25))

    print("\n  ----------------------------------------------------------------")
    print("  SESSION DARK SCAN  (once per run; live readings only)")
    print("  Block the beam, detectors UNCAPPED, room as it is during measurements.")
    print("  config.py's v_max / v_min / v_dark_bg are NOT changed.")
    print("  ----------------------------------------------------------------")

    while True:
        try:
            ans = input_fn("  [ENTER] scan now   [s] skip (use config only) > ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            ans = "s"
        if ans in ("s", "skip", "q"):
            print("  dark scan skipped - live readings use config values only.")
            return False

        print(f"  scanning {len(config.ORDER)} channels x {n} readings ...")
        try:
            stats = measure_dark(scope, n, sleep)
        except (ScopeError, OSError, ValueError) as exc:
            print(f"  !! dark scan failed: {exc}")
            try:
                again = input_fn("  [ENTER] retry   [s] skip > ").strip().lower()
            except (EOFError, KeyboardInterrupt):
                again = "s"
            if again in ("s", "skip", "q"):
                print("  dark scan skipped - live readings use config values only.")
                return False
            continue

        offs = offsets_from(stats, mode)
        _table(stats, offs)

        bright = [k for k in config.ORDER
                  if abs(stats[k]["mean"] - config.CH[k].v_dark_bg) > max_dev]
        if bright:
            print("\n  !! " + ", ".join(f"{k} ({config.CH[k].name})" for k in bright)
                  + f" differ from config v_dark_bg by more than {max_dev:g} V: "
                  "light is reaching the detector (beam not blocked?).")
            try:
                a = input_fn("  [ENTER] re-scan   [a] accept anyway   [s] skip > ").strip().lower()
            except (EOFError, KeyboardInterrupt):
                a = "s"
            if a in ("s", "skip", "q"):
                print("  dark scan skipped - live readings use config values only.")
                return False
            if a != "a":
                continue

        calibration.set_session_offsets(offs)
        _log(stats, offs, mode)
        print(f"\n  Applied ({mode}): the values above are subtracted from live readings "
              "this session.\n  config.CH was not modified.\n")
        return True
