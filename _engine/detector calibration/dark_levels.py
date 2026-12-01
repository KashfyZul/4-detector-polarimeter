#!/usr/bin/env python3
"""
dark_levels.py -- measure v_dark_bg and v_dark_tr of the four photodiodes and
print them ready to paste into config.py.

    python dark_levels.py              # both darks, ~30 s of reading
    python dark_levels.py --only bg    # just one of them
    python dark_levels.py --full       # print the whole CH = {...} block
    python dark_levels.py --simulate   # dry run, no hardware

The two conditions (as defined in config.py section 1):
    v_dark_bg : beam BLOCKED, detectors UNCAPPED, room as in normal use
                (includes stray / room light)
    v_dark_tr : beam blocked AND every detector CAPPED (or the polarimeter
                fully enclosed), room dark  (electronics offset only)

SCALE.  By default each channel is read at the SAME vertical scale the live
polarimeter and the v_min/v_max calibration use (--scale live, 2 V/div for all
four).  This matters: the scope's zero offset is a fraction of one ADC step and
one step is (V/div)/25, so the offset in volts changes with V/div.  A dark
measured at 20 mV/div is NOT comparable with a null measured at 2 V/div, and the
extinction diagnostics in calibration.py compare exactly those two.  The price
is coarse resolution (80 mV per ADC step at 2 V/div): a few-mV dark is resolved
only by noise averaging, so look at the 'sem' column.  --scale 0.02 reads at
20 mV/div for a finer, but non-comparable, look at the true electronic floor.
If a channel reads above 80 % of full scale (light is getting in) the scale is
raised automatically.

Each channel is selected once, given 0.3 s to settle (so a stale reading from
the previous channel cannot leak in), then N readings are averaged.

Note: v_dark_* cancel exactly in the s1/s3 maths ((V - Vmin)/(Vmax - Vmin)),
so they do not change the Stokes values; they only feed the extinction and
stray-light diagnostics in calibration.py.

OUTPUT   console block to paste, plus dark_levels_log.csv (appended).
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional

import cal_common as cc
from cal_common import KEYS, RealClock, ReadError, ScopeReader, config
from mp720681 import Channel as ScopeChannel, parse_value

LADDER = [parse_value(t) for t in ScopeChannel.SCALES]     # ascending V/div
LIGHT_LEAK_V = 0.050          # a "dark" above this means light is reaching the detector

PROMPTS = {
    "bg": ("BACKGROUND dark  ->  v_dark_bg",
           "Block the beam (shutter / beam block / source off).\n"
           "    Detectors UNCAPPED.  Room lights as they are when you measure."),
    "tr": ("TRUE dark  ->  v_dark_tr",
           "Beam blocked AND every photodiode capped (or the polarimeter fully\n"
           "    enclosed).  Room dark."),
}


@dataclass
class Stat:
    mean: float
    std: float
    sem: float
    scale: float        # V/div used
    drift: float        # mean(2nd half) - mean(1st half)
    n: int


def set_scale(reader: ScopeReader, key: str, volts_per_div: float) -> None:
    ch = reader.scope.ch[config.CH[key].channel_num]
    ch.scale = volts_per_div
    reader.scales[key] = ch.scale or volts_per_div


def acquire(reader: ScopeReader, key: str, n: int, scale0: Optional[float]) -> Stat:
    """Average n readings of one channel, raising the scale if it is near full scale.
    scale0 None = the live scale for this channel (same rule as cli.py)."""
    if scale0 is None:
        scale0 = reader.pick_scale(config.CH[key].v_max)
    set_scale(reader, key, scale0)
    while True:
        reader.clock.sleep(0.6)                           # let the new scale take effect
        v = reader.read_one(key, settle=0.3)              # discarded after the range check
        if v is None:
            raise ReadError(f"{key}: no valid reading")
        if abs(v) <= 0.8 * reader.clip_level(key):
            break
        nxt = next((s for s in LADDER if s > reader.scales[key] * 1.01), None)
        if nxt is None:
            break
        set_scale(reader, key, nxt)

    vals: List[float] = []
    for _ in range(3 * n):
        if len(vals) >= n:
            break
        x = reader.read_one(key)
        if x is not None:
            vals.append(x)
    if len(vals) < max(5, n // 2):
        raise ReadError(f"{key}: only {len(vals)} valid readings out of {n}")
    sd = statistics.stdev(vals)
    h = len(vals) // 2
    return Stat(statistics.fmean(vals), sd, sd / math.sqrt(len(vals)), reader.scales[key],
                statistics.fmean(vals[h:]) - statistics.fmean(vals[:h]), len(vals))


def run_phase(reader: ScopeReader, which: str, n: int, scale0: Optional[float]) -> Dict[str, Stat]:
    res: Dict[str, Stat] = {}
    for k in KEYS:
        res[k] = acquire(reader, k, n, scale0)
    print(f"\n   {'port':<5}{'det':<8}{'mean mV':>10}{'std mV':>9}{'sem mV':>9}{'scale':>10}")
    for k in KEYS:
        s = res[k]
        print(f"   {k:<5}{config.CH[k].name:<8}{s.mean*1e3:>10.2f}{s.std*1e3:>9.2f}"
              f"{s.sem*1e3:>9.3f}{s.scale*1e3:>8.0f}mV")
    return res


def checks(bg: Optional[Dict[str, Stat]], tr: Optional[Dict[str, Stat]]) -> List[str]:
    w: List[str] = []
    for label, res in (("bg", bg), ("tr", tr)):
        if not res:
            continue
        for k, s in res.items():
            name = f"{k} ({config.CH[k].name}) v_dark_{label}"
            if abs(s.mean) > LIGHT_LEAK_V:
                w.append(f"{name} = {s.mean*1e3:.0f} mV is large: light is reaching the detector "
                         "(beam not fully blocked / cap off / room light).")
            if abs(s.drift) > max(3 * s.sem * math.sqrt(2), 0.5e-3):
                w.append(f"{name}: readings drifted {s.drift*1e3:+.2f} mV between the first and "
                         "second half of the run (detector warming, or light changing). "
                         "Wait a minute and re-run that phase.")
    if bg and tr:
        for k in KEYS:
            d = bg[k].mean - tr[k].mean
            err = math.sqrt(bg[k].sem ** 2 + tr[k].sem ** 2)
            if d < -max(3 * err, 1e-3):
                w.append(f"{k} ({config.CH[k].name}): uncapped dark is {-d*1e3:.2f} mV BELOW the "
                         "capped dark - not physical; the conditions were probably swapped or the "
                         "zero drifted between the two runs.")
    return w


def snippet(vals: Dict[str, Dict[str, Optional[float]]]) -> List[str]:
    """The v_dark line of each entry, exactly as it appears in config.py."""
    out = []
    for k in KEYS:
        c = config.CH[k]
        bg = vals[k]["bg"] if vals[k]["bg"] is not None else c.v_dark_bg
        tr = vals[k]["tr"] if vals[k]["tr"] is not None else c.v_dark_tr
        note = ""
        if vals[k]["bg"] is None:
            note = "   # bg unchanged"
        if vals[k]["tr"] is None:
            note = "   # tr unchanged"
        out.append(f"                   v_dark_bg={bg:.5g}, v_dark_tr={tr:.5g}, "
                   f"channel_num={c.channel_num}),   # {k} {c.name}{note}")
    return out


def full_block(vals: Dict[str, Dict[str, Optional[float]]]) -> List[str]:
    """Whole CH = {...} dict in config.py's layout.  v_max / v_min are copied from
    the config.py currently on disk."""
    out = ["CH = {"]
    for k in KEYS:
        c = config.CH[k]
        if k == "A_H":
            out.append("    #  arm A  --  no QWP  ---------------------------------------------------")
        if k == "B_H":
            out.append("    #  arm B  --  QWP in beam  ----------------------------------------------")
        bg = vals[k]["bg"] if vals[k]["bg"] is not None else c.v_dark_bg
        tr = vals[k]["tr"] if vals[k]["tr"] is not None else c.v_dark_tr
        out.append(f'    "{k}": Channel({(chr(34) + c.name + chr(34) + ",").ljust(10)}'
                   f'{(chr(34) + c.port + chr(34) + ",").ljust(15)}'
                   f'v_max={c.v_max!r}, v_min={c.v_min!r},')
        out.append(f"                   v_dark_bg={bg:.5g}, v_dark_tr={tr:.5g}, "
                   f"channel_num={c.channel_num}),")
    out.append("}")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Measure v_dark_bg / v_dark_tr for config.py",
                                 formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--simulate", action="store_true", help="dry run against the software bench")
    ap.add_argument("--only", choices=("bg", "tr"), help="measure just one of the two darks")
    ap.add_argument("--samples", type=int, default=40, help="readings averaged per channel")
    ap.add_argument("--scale", default="live", metavar="live|V_PER_DIV",
                    help="'live' = the scale cli.py uses (comparable with v_min/v_max); or a "
                         "number such as 0.02 for a fine, NON-comparable look at the floor")
    ap.add_argument("--timebase", default=None, metavar="TOKEN", help="e.g. 1.0ms")
    ap.add_argument("--full", action="store_true",
                    help="print the whole CH = {...} block (v_max/v_min copied from config.py)")
    ap.add_argument("--out-dir", default=str(cc.HERE), help="where dark_levels_log.csv goes")
    args = ap.parse_args(argv)

    scale0 = None if str(args.scale).lower() == "live" else float(args.scale)
    phases = [args.only] if args.only else ["bg", "tr"]
    print("\n" + "=" * 70)
    print("  Photodiode dark levels  ->  v_dark_bg / v_dark_tr")
    print("=" * 70)
    print(f"  detector GAIN must be {getattr(config, 'GAIN', '?')} (darks are gain-specific)")
    print("  vertical scale: " + ("LIVE (same as cli.py and the v_min/v_max calibration)"
                                  if scale0 is None else
                                  f"{scale0:g} V/div - NOT comparable with v_min/v_max"))

    sim = None
    if args.simulate:
        import sim_hardware
        sim = sim_hardware.make_sim("mpc")
        clock, scope = sim.clock, sim.scope
        print("  SIMULATION MODE")
    else:
        clock = RealClock()
        scope = cc.connect_scope_hw()

    reader = ScopeReader(scope, clock)
    results: Dict[str, Dict[str, Stat]] = {}
    try:
        reader.configure(args.timebase)
        for ph in phases:
            title, how = PROMPTS[ph]
            print(f"\n  [{ph}]  {title}\n    {how}")
            if sim is not None:
                sim.bench.dark_mode = ph
            else:
                input("  Press ENTER when ready > ")
            results[ph] = run_phase(reader, ph, args.samples, scale0)
    except KeyboardInterrupt:
        print("\n  stopped.")
    except ReadError as exc:
        print(f"\n  SCOPE READ FAILED: {exc}")
    finally:
        reader.restore()
        try:
            scope.close()
        except Exception:
            pass

    if not results:
        print("  nothing measured.")
        return 1

    bg, tr = results.get("bg"), results.get("tr")
    warns = checks(bg, tr)
    if bg and tr:
        print("\n   stray light (bg - tr):  " + "   ".join(
            f"{k} {1e3*(bg[k].mean-tr[k].mean):+.2f} mV" for k in KEYS))
    if warns:
        print("\n  CHECKS")
        for x in warns:
            print(f"   !! {x}")
    else:
        print("\n  CHECKS: all passed.")

    vals = {k: {"bg": bg[k].mean if bg else None, "tr": tr[k].mean if tr else None} for k in KEYS}
    print("\n  " + "-" * 66)
    if args.full:
        print("  Paste over the CH = {...} block in config.py (section 1).")
        print("  v_max / v_min below are the values CURRENTLY in config.py:\n")
        print("\n".join(full_block(vals)))
    else:
        print("  Paste over the v_dark line of each entry in CH (config.py section 1):\n")
        print("\n".join(snippet(vals)))
    print("  " + "-" * 66 + "\n")

    path = Path(args.out_dir) / "dark_levels_log.csv"
    path.parent.mkdir(parents=True, exist_ok=True)
    new = not path.exists()
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["timestamp", "key", "detector", "condition", "v_dark", "std_v", "sem_v",
                        "samples", "scale_v_per_div", "gain"])
        ts = datetime.now().isoformat(timespec="seconds")
        for ph, res in results.items():
            for k in KEYS:
                s = res[k]
                w.writerow([ts, k, config.CH[k].name, ph, f"{s.mean:.6f}", f"{s.std:.6f}",
                            f"{s.sem:.6f}", s.n, s.scale, getattr(config, "GAIN", "")])
    print(f"  log -> {path}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
