"""
cal_common.py -- shared helpers for the detector-calibration scripts.

Everything here is hardware-agnostic or talks to the scope through the
existing mp720681 driver, and reads channel numbers / old calibration from the
polarimeter's own config.py (parent folder), so there is ONE source of truth.

What the calibration measures
-----------------------------
For each of the four photodiodes (A_H, A_V, B_H, B_V) the largest and smallest
VAVG reading seen while the input polarisation is swept over the whole
Poincare sphere.  The READING METHOD is deliberately identical to cli.py
(:MEASure:SOURce CHn, :MEASure:VAVG?, DC coupling, same vertical scale), so the
new v_max / v_min are valid for the live polarimeter.
"""

from __future__ import annotations

import csv
import math
import statistics
import sys
import time
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

HERE = Path(__file__).resolve().parent          # ...\detector calibration
PARENT = HERE.parent                            # ...\simulated_test
if str(PARENT) not in sys.path:
    sys.path.insert(0, str(PARENT))

import config                                    # noqa: E402
from mp720681 import Oscilloscope, ScopeError, parse_value, snap_token   # noqa: E402
from mp720681 import Channel as ScopeChannel                              # noqa: E402

KEYS: List[str] = list(config.ORDER)             # ["A_H", "A_V", "B_H", "B_V"]
NOT_CALCULABLE = 9.9e36

# Measured on the real scope: a channel saturates at 127 ADC codes and one code
# is (V/div)/25, i.e. at +5.08 divisions.  (1 V/div clips at 5.08 V, 2 V/div at
# 10.16 V; seen as Left pinned at exactly 5.0800 V with the OVERFLOW flag set.)
ADC_POS_DIVS = 127.0 / 25.0


# ===========================================================================
#  Clocks (real, or virtual for --simulate so a dry run finishes instantly)
# ===========================================================================

class RealClock:
    def now(self) -> float:
        return time.perf_counter()

    def sleep(self, s: float) -> None:
        if s > 0:
            time.sleep(s)


class VirtualClock:
    """Time that only advances when somebody sleeps or a device charges it."""

    def __init__(self) -> None:
        self.t = 0.0

    def now(self) -> float:
        return self.t

    def sleep(self, s: float) -> None:
        if s > 0:
            self.t += s


# ===========================================================================
#  Scope reader
# ===========================================================================

class ReadError(RuntimeError):
    pass


class ScopeReader:
    """Fast 4-channel VAVG reader.

    Why this is faster than cli.get_voltage():
      * Oscilloscope.write() sleeps `settle` = 0.25 s after EVERY write.  The
        reading loop sets scope.settle = 0 and instead waits only as long as the
        :MEASure engine needs (`src_settle`, default 40 ms = 2 x the 20 ms
        measurement refresh).  A 4-channel frame drops from >1.3 s to ~0.2 s.
      * :MEASure:TIMer is set to its 20 ms minimum (default is 200 ms).
      * One frame reads all four channels, so every state visited updates
        all eight extremes at once.
    """

    def __init__(self, scope, clock, *, src_settle: float = 0.04,
                 flush: Optional[float] = None, timer: float = 0.02,
                 scale_rule: str = "headroom"):
        self.scale_rule = scale_rule
        self.scope = scope
        self.clock = clock
        self.chmap: Dict[str, int] = {k: config.CH[k].channel_num for k in KEYS}
        self.src_settle = src_settle
        self.flush_s = flush            # None -> derived from the timebase
        self.timer_req = timer          # requested :MEASure:TIMer (0 = leave alone)
        self.timer = timer if timer > 0 else 0.2   # replaced by the read-back value
        self.scales: Dict[str, float] = {}
        self.timebase: Optional[float] = None
        self._orig_timebase: Optional[str] = None
        self._src: Optional[int] = None
        self._orig_settle = getattr(scope, "settle", 0.0)
        self.frames_read = 0

    # ---- one-time setup (mirrors cli._configure_once) -----------------------
    def configure(self, timebase: Optional[str] = None) -> None:
        sc = self.scope
        for key in KEYS:
            c = config.CH[key]
            want = self.pick_scale(c.v_max)
            try:
                ch = sc.ch[c.channel_num]
                ch.display = True
                ch.coupling = "DC"                  # AC would strip the DC level
                ch.scale = want
                ch.offset = 0.0
                self.scales[key] = ch.scale or want
            except Exception as exc:
                print(f"  !! could not configure CH{c.channel_num} ({key}): {exc}")
                self.scales[key] = want
        try:
            sc.measure.display = True               # required for :MEASure
        except Exception as exc:
            print(f"  !! could not enable :MEASure:DISPlay: {exc}")
        self._set_measure_timer()

        if timebase:
            try:
                self._orig_timebase = sc.horizontal._get(":HORIzontal:SCALe")
                sc.horizontal.scale = timebase
            except Exception as exc:
                print(f"  !! could not set timebase {timebase}: {exc}")
        try:
            self.timebase = sc.horizontal.scale
        except Exception:
            self.timebase = None
        try:
            sc.run()
        except Exception:
            pass

        if self.flush_s is None:
            # VAVG averages over the whole screen; after the light changes the
            # window must refill before the reading is valid.
            tb = self.timebase if self.timebase else 1e-3
            self.flush_s = min(2.0, max(0.05, 12.0 * tb + 2.0 * self.timer))
        sc.settle = 0.0                              # fast mode from here on

    def _set_measure_timer(self) -> None:
        """Set :MEASure:TIMer, READ IT BACK, and fail loudly if it is slow.

        Lesson from a real run: the driver's Measure.timer setter sends
        ':MEASure:TIMer 20.0ms'.  This firmware evidently does not honour the
        unit suffix -- the readings then refreshed only every ~20 s (20.4 s
        measured), so the whole search ran on frozen numbers.  The plain-seconds
        form '0.02' (as in scope_control/basic_session.py) is used instead, and
        the value is verified by reading it back.
        """
        sc = self.scope
        want = self.timer_req
        if want and want > 0:
            got = None
            for token in (f"{want:g}", f"{want*1e3:g}ms", f"{want*1e3:.1f}ms"):
                try:
                    sc.write(f":MEASure:TIMer {token}")
                    got = sc.measure.timer
                except Exception:
                    got = None
                if got is not None and abs(got - want) <= max(0.01, 0.5 * want):
                    print(f"  :MEASure:TIMer = {got*1e3:.0f} ms  (sent '{token}')")
                    self.timer = got
                    break
            else:
                self.timer = got if got is not None else 0.2
                print(f"  !! could not set :MEASure:TIMer to {want*1e3:.0f} ms "
                      f"(scope reports {self.timer:g} s)")
        else:
            try:
                got = sc.measure.timer
            except Exception:
                got = None
            self.timer = got if got is not None else 0.2
            print(f"  :MEASure:TIMer left at the scope's setting: {self.timer*1e3:.0f} ms")

        if self.timer > 1.0:
            raise ScopeError(
                f"The scope's measurement refresh interval is {self.timer:g} s.  VAVG would only "
                "update that rarely, so every reading would be stale.\n"
                "  Set it with the PC-DSO software, or run with --measure-timer 0.2 and a longer "
                "--src-settle (>= 0.3).")
        # a channel switch is only valid after the engine has refreshed
        need = 1.5 * self.timer
        if self.src_settle < need:
            print(f"  src_settle raised {self.src_settle*1e3:.0f} -> {need*1e3:.0f} ms "
                  "(must exceed the measurement refresh)")
            self.src_settle = need

    def restore(self) -> None:
        """Put back the pre-run write settle and timebase."""
        try:
            self.scope.settle = self._orig_settle
            if self._orig_timebase:
                self.scope.horizontal.scale = self._orig_timebase
        except Exception:
            pass

    def pick_scale(self, v_expected: float) -> float:
        """V/div for a channel expected to reach v_expected.

        'headroom' (default): the SMALLEST scale whose clipping level is >= 1.2 x
        v_expected, so the maximum is never clipped.
        'cli': cli.py's rule, max(0.2, v_max/4) snapped to the NEAREST token --
        which clips the B channels (see ADC_POS_DIVS).
        """
        if self.scale_rule == "cli":
            return parse_value(snap_token(max(0.2, v_expected / 4.0), ScopeChannel.SCALES))
        need = 1.2 * v_expected / ADC_POS_DIVS
        for tok in ScopeChannel.SCALES:
            if parse_value(tok) >= need:
                return parse_value(tok)
        return parse_value(ScopeChannel.SCALES[-1])

    def clip_level(self, key: str) -> float:
        """Voltage at which this channel's ADC saturates (127 codes = 5.08 div)."""
        return ADC_POS_DIVS * self.scales.get(key, 1.0)

    def overflowing(self) -> Optional[bool]:
        """Scope's own :MEASure:OVERflow flag for the CURRENT source channel
        (same test cli.get_voltage uses).  None if the firmware won't say."""
        try:
            return bool(self.scope.measure.is_overflowing)
        except Exception:
            return None

    # ---- reading -------------------------------------------------------------
    def _select(self, ch: int, settle: float) -> None:
        if self._src != ch:
            self.scope.measure.source = ch
            self._src = ch
            self.clock.sleep(settle)
        else:                       # same source again: let the value refresh
            self.clock.sleep(self.timer * 1.5)

    def read_one(self, key: str, settle: Optional[float] = None) -> Optional[float]:
        ch = self.chmap[key]
        self._select(ch, self.src_settle if settle is None else settle)
        try:
            val = parse_value(self.scope.query(":MEASure:VAVG?"))
        except Exception:
            val = None
        if val is None or abs(val) >= NOT_CALCULABLE * 0.99:
            return None
        return val

    def read_frame(self, retries: int = 3) -> Dict[str, float]:
        """All four channels, one VAVG each.  Raises ReadError on repeated failure."""
        for _ in range(retries):
            out: Dict[str, float] = {}
            for key in KEYS:
                v = self.read_one(key)
                if v is None:
                    break
                out[key] = v
            else:
                self.frames_read += 1
                return out
            try:
                self.scope.clear()
            except Exception:
                pass
            self._src = None
            self.clock.sleep(0.1)
        raise ReadError("no valid VAVG reading from the scope after retries")

    def read_avg(self, key: str, n: int, settle: float = 0.1
                 ) -> Tuple[float, float]:
        """Mean and sample std of n readings of one channel (slow, careful)."""
        vals: List[float] = []
        guard = 0
        while len(vals) < n and guard < n * 4:
            guard += 1
            v = self.read_one(key, settle=settle)
            if v is not None:
                vals.append(v)
            self.clock.sleep(self.timer * 1.5)
        if not vals:
            raise ReadError(f"{key}: no valid readings")
        sd = statistics.stdev(vals) if len(vals) > 1 else 0.0
        return statistics.fmean(vals), sd


SRC_SETTLE_CAP = 0.32      # 1.5 x the scope's default 200 ms refresh: always safe


def timing_check(reader: ScopeReader, *, rounds: int = 3,
                 verbose: bool = True) -> Dict[str, float]:
    """Guard against STALE (previous-channel) readings, robust to light drift.

    Asking too soon after a :MEASure:SOURce switch returns the PREVIOUS
    channel's number, which would silently poison the max/min.  For every
    channel: switch to it, take a FAST read (after src_settle), wait 0.4 s,
    take a SLOW read of the same channel.

    A stale read is wrong by the GAP between this channel and the previous
    one (volts).  Slow drift is wrong by tens of millivolts.  So the test is a
    classification, not a tight tolerance: fail only if the fast read is off by
    more than half the gap to the previous channel (and the gap is >= 0.1 V),
    or by more than 0.25 V outright.  (An earlier tight 5 mV tolerance failed
    on a bench with ~10 mV/s of fibre drift, then doubled src_settle to 1.28 s
    and made the run 25x slower for no reason.)

    On failure src_settle is doubled, but never beyond SRC_SETTLE_CAP.
    Returns per-channel noise (1 sigma, volts) from a drift-rejecting
    first-difference estimate.
    """
    while True:
        bad: Dict[str, float] = {}
        prev_slow: Optional[float] = None
        for _ in range(rounds):
            for k in KEYS:
                fast = reader.read_one(k)                    # switches the source
                reader.clock.sleep(0.4)
                slow = reader.read_one(k)                    # same source, settled
                if fast is None or slow is None:
                    raise ReadError(f"{k}: scope returned no reading during timing check")
                dev = abs(fast - slow)
                gap = abs(slow - prev_slow) if prev_slow is not None else 0.0
                if dev > 0.25 or (gap >= 0.1 and dev > 0.5 * gap):
                    bad[k] = max(bad.get(k, 0.0), dev)
                prev_slow = slow
        if not bad:
            break
        if verbose:
            print("  timing check: fast reads look STALE on "
                  + ", ".join(f"{k} (off by {d*1e3:.0f} mV)" for k, d in bad.items())
                  + f" -> src_settle {reader.src_settle*1e3:.0f} ms is too short")
        if reader.src_settle >= SRC_SETTLE_CAP:
            print(f"  !! still stale at src_settle {reader.src_settle*1e3:.0f} ms.  Not increasing "
                  "further (it would only slow the run).\n     Check :MEASure:TIMer and the "
                  "scope; results are suspect.")
            break
        reader.src_settle = min(SRC_SETTLE_CAP, reader.src_settle * 2)

    # noise: first differences of consecutive fast frames cancel slow drift
    frames = [reader.read_frame() for _ in range(10)]
    noise: Dict[str, float] = {}
    for k in KEYS:
        d = [b[k] - a[k] for a, b in zip(frames, frames[1:])]
        noise[k] = statistics.pstdev(d) / math.sqrt(2.0) if d else 0.0
    if verbose:
        if not bad:
            print(f"  timing check OK  (src_settle = {reader.src_settle*1e3:.0f} ms, "
                  f"flush = {reader.flush_s*1e3:.0f} ms)")
        print("  noise (1 sigma): " + "  ".join(f"{k} {noise[k]*1e3:.1f} mV" for k in KEYS))
    return noise


def measure_drift(reader: ScopeReader, seconds: float = 8.0,
                  verbose: bool = True) -> float:
    """Estimate how fast the input polarisation wanders on its own, deg/s on the sphere.

    The search compares readings taken seconds apart and later returns to
    paddle angles found earlier; if the fibre/source creeps, those states move.
    Simulation (true sphere rate): null error ~3 mV up to ~0.2 deg/s, ~30 mV at
    0.4, useless above ~0.6.  This probe only sees the s1/s3 part of the motion
    and read 3-4x low in simulation, so treat it as a floor, not a verdict.
    Uses the OLD calibration only to turn volts into approximate (s1, s3);
    s2 is invisible, so this is a LOWER bound.  Paddles must be idle.
    """
    def stokes_xy(f):
        n = {k: (f[k] - config.CH[k].v_min) / (config.CH[k].v_max - config.CH[k].v_min)
             for k in KEYS}
        a = n["A_H"] + n["A_V"]
        b = n["B_H"] + n["B_V"]
        return ((n["A_H"] - n["A_V"]) / a if a > 0.1 else 0.0,
                (n["B_V"] - n["B_H"]) / b if b > 0.1 else 0.0)

    t0 = reader.clock.now()
    pts = []
    while reader.clock.now() - t0 < seconds:
        f = reader.read_frame()
        pts.append((reader.clock.now() - t0,) + stokes_xy(f))
    k = max(3, len(pts) // 4)
    head, tail = pts[:k], pts[-k:]
    mean = lambda rows, i: sum(r[i] for r in rows) / len(rows)       # noqa: E731
    dt = mean(tail, 0) - mean(head, 0)
    d = math.hypot(mean(tail, 1) - mean(head, 1), mean(tail, 2) - mean(head, 2))
    rate = math.degrees(d) / dt if dt > 0 else 0.0
    if verbose:
        print(f"  polarisation drift >= {rate:.2f} deg/s on the sphere over {seconds:.0f} s "
              "(a LOWER bound: s2 is invisible to this instrument,\n"
              "     so the real drift can be several times larger).  Tape the fibre after the "
              "MPC320 and keep the table still.")
        if rate > 0.3:
            print("     !! HIGH drift - the search compares points seconds apart and returns to "
                  "earlier paddle angles; expect poor nulls.  Fix the drift first.")
    return rate


# ===========================================================================
#  Running min / max
# ===========================================================================

@dataclass
class Tracker:
    """Running extremes per channel.

    median > 1 applies a short running median first (manual mode: the state
    changes continuously, so a median rejects single-frame glitches).
    Leave at 1 for MPC mode, where consecutive frames are different states.
    """
    keys: Sequence[str] = field(default_factory=lambda: list(KEYS))
    median: int = 1

    def __post_init__(self) -> None:
        self.vmax = {k: -math.inf for k in self.keys}
        self.vmin = {k: math.inf for k in self.keys}
        self.smax: Dict[str, object] = {k: None for k in self.keys}
        self.smin: Dict[str, object] = {k: None for k in self.keys}
        self.tmax = {k: 0.0 for k in self.keys}
        self.tmin = {k: 0.0 for k in self.keys}
        self._hist = {k: deque(maxlen=max(1, self.median)) for k in self.keys}
        self.n = 0

    def update(self, frame: Dict[str, float], state: object = None,
               t: float = 0.0) -> List[Tuple[str, str]]:
        """Feed one frame; returns [(key, 'max'|'min'), ...] that improved."""
        self.n += 1
        improved: List[Tuple[str, str]] = []
        for k in self.keys:
            h = self._hist[k]
            h.append(frame[k])
            if len(h) < h.maxlen:
                continue
            v = statistics.median(h) if h.maxlen > 1 else frame[k]
            if v > self.vmax[k]:
                self.vmax[k], self.smax[k], self.tmax[k] = v, state, t
                improved.append((k, "max"))
            if v < self.vmin[k]:
                self.vmin[k], self.smin[k], self.tmin[k] = v, state, t
                improved.append((k, "min"))
        return improved


# ===========================================================================
#  CSV logging
# ===========================================================================

class RawLog:
    """Every frame, as it was read.  Column 'state' labels the SOP source."""

    def __init__(self, path: Path, state_cols: Sequence[str]):
        self.path = path
        self.f = open(path, "w", newline="", encoding="utf-8")
        self.w = csv.writer(self.f)
        self.state_cols = list(state_cols)
        self.w.writerow(["t_s"] + self.state_cols + ["phase"]
                        + [f"V_{config.CH[k].name}" for k in KEYS])

    def write(self, t: float, state: Sequence[float], phase: str,
              frame: Dict[str, float]) -> None:
        st = list(state) if state else [""] * len(self.state_cols)
        self.w.writerow([f"{t:.3f}"] + [f"{x:.3f}" if x != "" else "" for x in st]
                        + [phase] + [f"{frame[k]:.6f}" for k in KEYS])

    def close(self) -> None:
        try:
            self.f.close()
        except Exception:
            pass


RESULT_COLS = [
    "run_id", "timestamp", "mode", "gain", "key", "detector", "scope_channel",
    "v_max", "v_min", "span", "v_max_seen", "v_min_seen",
    "v_max_std", "v_min_std", "v_max_state", "v_min_state",
    "prev_v_max", "prev_v_min", "d_v_max_pct", "d_v_min_pct",
    "scope_v_per_div", "frames", "duration_s",
]


@dataclass
class ChannelResult:
    key: str
    v_max: float                 # reported (confirmed) value
    v_min: float
    v_max_seen: float            # best single/filtered reading during the run
    v_min_seen: float
    v_max_std: float = float("nan")
    v_min_std: float = float("nan")
    v_max_state: str = ""
    v_min_state: str = ""
    overflow_at_max: Optional[bool] = None   # scope's clipping flag at the max state


def write_results(path: Path, run_id: str, mode: str,
                  results: Sequence[ChannelResult], reader: ScopeReader,
                  frames: int, duration_s: float) -> None:
    new = not path.exists()
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        if new:
            w.writerow(RESULT_COLS)
        ts = datetime.now().isoformat(timespec="seconds")
        for r in results:
            c = config.CH[r.key]
            def pct(new_v, old_v):
                return f"{100.0*(new_v-old_v)/old_v:.2f}" if old_v else ""
            w.writerow([
                run_id, ts, mode, getattr(config, "GAIN", ""), r.key, c.name,
                c.channel_num, f"{r.v_max:.6f}", f"{r.v_min:.6f}",
                f"{r.v_max - r.v_min:.6f}", f"{r.v_max_seen:.6f}",
                f"{r.v_min_seen:.6f}", f"{r.v_max_std:.6f}", f"{r.v_min_std:.6f}",
                r.v_max_state, r.v_min_state, c.v_max, c.v_min,
                pct(r.v_max, c.v_max), pct(r.v_min, c.v_min),
                reader.scales.get(r.key, ""), frames, f"{duration_s:.1f}",
            ])


def print_summary(results: Sequence[ChannelResult], reader: ScopeReader) -> None:
    print("\n  CALIBRATION RESULT  (raw volts, DC-coupled VAVG, "
          f"GAIN = {getattr(config, 'GAIN', '?')})")
    print("  " + "-" * 88)
    print(f"   {'port':<5}{'det':<8}{'v_max':>10}{'(old)':>9}{'chg':>8}"
          f"{'v_min':>11}{'(old)':>10}{'chg':>9}{'span':>9}{'max/min':>10}")
    for r in results:
        c = config.CH[r.key]
        dmax = 100 * (r.v_max - c.v_max) / c.v_max
        dmin = 100 * (r.v_min - c.v_min) / c.v_min if c.v_min else float("nan")
        ratio = r.v_max / r.v_min if r.v_min > 0 else float("inf")
        print(f"   {r.key:<5}{c.name:<8}{r.v_max:>10.4f}{c.v_max:>9.3f}{dmax:>+7.1f}%"
              f"{r.v_min:>11.5f}{c.v_min:>10.5f}{dmin:>+8.0f}%"
              f"{r.v_max - r.v_min:>9.4f}{ratio:>9.0f}:1")
    print("  " + "-" * 88)


def print_config_patch(results: Sequence[ChannelResult]) -> None:
    print("\n  Paste into config.py (CH = {...}); darks and channel_num unchanged:")
    for r in results:
        c = config.CH[r.key]
        print(f"    {r.key}: v_max={r.v_max:.5g}, v_min={r.v_min:.6g}   # {c.name}")
    print("\n  Remember: the old v_dark_bg / v_dark_tr were measured with the old "
          "alignment.\n  They do not affect s1/s3, but the extinction diagnostics "
          "in calibration.py use them.")


def sanity_report(results: Sequence[ChannelResult], reader: ScopeReader,
                  noise: Optional[Dict[str, float]] = None) -> List[str]:
    """Plain-language warnings.  Returns the list (also printed)."""
    warns: List[str] = []
    for r in results:
        c = config.CH[r.key]
        if r.overflow_at_max or r.v_max >= 0.98 * reader.clip_level(r.key):
            warns.append(f"{r.key}: the scope reports OVERFLOW at the max state "
                         f"or v_max is at the ADC limit "
                         f"({reader.clip_level(r.key):.2f} V at {reader.scales.get(r.key, '?')} V/div) -> v_max is "
                         "clipped/under-estimated.  Raise that channel's vertical scale "
                         "(and use the same scale in cli.py, or the live readings clip too).")
        if r.v_max < 0.8 * c.v_max:
            warns.append(f"{r.key}: v_max is {100*(1-r.v_max/c.v_max):.0f}% BELOW the old "
                         "value.  Either the optical power/alignment dropped, or the "
                         "search did not reach this port's full-scale state.")
        if r.v_max > 1.3 * c.v_max:
            warns.append(f"{r.key}: v_max is {100*(r.v_max/c.v_max-1):.0f}% ABOVE the old "
                         "value - check gain setting and input power.")
        if noise and r.v_min < 3 * noise.get(r.key, 0.0):
            warns.append(f"{r.key}: v_min ({r.v_min*1e3:.1f} mV) is within 3 sigma of the "
                         f"measurement noise ({noise[r.key]*1e3:.2f} mV) - it is a noise "
                         "floor, not a clean null.")
        if r.v_min > 0.05 * r.v_max:
            warns.append(f"{r.key}: v_min is {100*r.v_min/r.v_max:.1f}% of v_max - the null "
                         "was probably not reached (poor extinction, or search stopped early).")
        gap = r.v_min - r.v_min_seen
        if not math.isnan(r.v_min_std) and gap > max(0.010, 6.0 * (noise or {}).get(r.key, 0.0)):
            warns.append(f"{r.key}: confirmed v_min ({r.v_min*1e3:.1f} mV) is {gap*1e3:.0f} mV above the "
                         f"best reading seen during the search ({r.v_min_seen*1e3:.1f} mV).  The null "
                         "moved (fibre/source drift) and could not be fully re-found; the confirmed "
                         "value is what the polarimeter will see, but it is an upper bound.")
        if not math.isnan(r.v_max_std) and r.v_max_std > 0.005 * r.v_max:
            warns.append(f"{r.key}: v_max readings fluctuated by {100*r.v_max_std/r.v_max:.2f}% "
                         "while confirming - source power unstable?")
    if warns:
        print("\n  CHECKS")
        for w in warns:
            print(f"   !! {w}")
    else:
        print("\n  CHECKS: all passed (no clipping, values within +-30% of the old "
              "calibration, nulls above noise).")
    return warns


# ===========================================================================
#  Connection (hardware or simulator)
# ===========================================================================

def connect_scope_hw():
    """Open the real scope exactly as cli.connect_scope() does."""
    mode = getattr(config, "SCOPE_CONNECTION", "visa").lower()
    timeout_s = getattr(config, "SCOPE_TIMEOUT_S", 10.0)
    try:
        if mode == "socket":
            scope = Oscilloscope.connect_socket(config.SCOPE_HOST, config.SCOPE_PORT,
                                                timeout_s=timeout_s)
        else:
            scope = Oscilloscope.connect(getattr(config, "SCOPE_RESOURCE", None),
                                         timeout_ms=int(timeout_s * 1000))
    except Exception as exc:
        raise ScopeError(f"Could not open the scope ({mode}): {exc}\n"
                         "  Close the vendor PC-DSO software / other python sessions "
                         "that may hold the USB port.") from exc
    idn = scope.idn or ""
    expect = getattr(config, "SCOPE_IDN_CONTAINS", "")
    if expect and expect.lower() not in idn.lower():
        scope.close()
        raise ScopeError(f"Connected to the WRONG instrument: *IDN? = {idn!r}, "
                         f"expected it to contain {expect!r}")
    print(f"  scope connected: {idn}")
    return scope


def add_common_args(ap) -> None:
    ap.add_argument("--simulate", action="store_true",
                    help="run against a software model of the bench (no hardware)")
    ap.add_argument("--out-dir", default=str(HERE),
                    help="where the CSV files go (default: this folder)")
    ap.add_argument("--timebase", default=None, metavar="TOKEN",
                    help="set scope timebase for the run, e.g. 5.0ms (restored at exit). "
                         "DC levels don't care; a fast timebase makes VAVG settle faster.")
    ap.add_argument("--src-settle", type=float, default=0.04,
                    help="seconds to wait after switching :MEASure:SOURce (default 0.04)")
    ap.add_argument("--flush", type=float, default=None,
                    help="seconds to wait after the light changes before reading "
                         "(default: derived from timebase)")
    ap.add_argument("--measure-timer", type=float, default=0.02, metavar="SECONDS",
                    help=":MEASure:TIMer refresh interval; 0.02 is the fastest (0 = leave the "
                         "scope's setting).  Written as plain seconds and read back.")
    ap.add_argument("--scale-rule", choices=("headroom", "cli"), default="headroom",
                    help="vertical scale: 'headroom' = smallest scale that cannot clip v_max "
                         "(default); 'cli' = cli.py's rule (clips the B channels)")
    ap.add_argument("--no-timing-check", action="store_true",
                    help="skip the stale-reading self test at start-up (saves ~10 s)")


def new_run_id() -> str:
    return datetime.now().strftime("%Y%m%d_%H%M%S")


def describe_state(state) -> str:
    if state is None:
        return ""
    if isinstance(state, dict):
        return " ".join(f"{k}={v}" for k, v in state.items())
    try:
        return "/".join(f"{x:.1f}" for x in state)
    except Exception:
        return str(state)
