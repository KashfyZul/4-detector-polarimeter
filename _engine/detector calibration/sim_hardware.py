"""
sim_hardware.py -- software model of the bench, for `--simulate` dry runs.

Models, in pure Python (no numpy):
  * a fixed input SOP -> waveplates / MPC320 paddles (Jones calculus)
  * the NPBS + two PBS arms + four photodiodes (leakage, dark, gain, slightly
    skewed analyser axes -- so extremes do NOT sit at textbook H/V/R/L)
  * the MP720681 behaviour that matters for speed and correctness:
      - :MEASure:VAVG? returns the PREVIOUS channel's value if asked sooner than
        the measurement refresh after switching :MEASure:SOURce (stale read)
      - VAVG averages over the screen window, so it lags a change in light
      - per-read noise
  * MPC320 move times (400 deg/s max, small fixed overhead)

Everything runs on a VirtualClock, so a "10 minute" bench run takes a second
and the final virtual time is a fair estimate of the real duration.

The numbers below are NOT measurements -- they are plausible values near the
old calibration, with a known ground truth so the algorithms can be checked.
"""

from __future__ import annotations

import bisect
import cmath
import math
import random
from typing import Callable, Dict, List, Optional, Tuple

from cal_common import KEYS, VirtualClock, config
from mp720681 import Channel as _ScopeChannel, Horizontal as _Horizontal
from mp720681 import parse_value, snap_token


# ----------------------------------------------------------------- optics ----

def _wp(theta: float, gamma: float):
    c, s = math.cos(theta), math.sin(theta)
    a, b = cmath.exp(-0.5j * gamma), cmath.exp(0.5j * gamma)
    return ((c * c * a + s * s * b, c * s * (a - b)),
            (c * s * (a - b), s * s * a + c * c * b))


def _apply(m, e):
    return (m[0][0] * e[0] + m[0][1] * e[1], m[1][0] * e[0] + m[1][1] * e[1])


def _stokes(e) -> Tuple[float, float, float]:
    ex, ey = e
    p = abs(ex) ** 2 + abs(ey) ** 2
    s1 = (abs(ex) ** 2 - abs(ey) ** 2) / p
    s2 = 2 * (ex * ey.conjugate()).real / p
    s3 = 2 * (ex.conjugate() * ey).imag / p
    return s1, s2, s3


def _unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return tuple(x / n for x in v)


class SimBench:
    """Physics + the time history of the polarisation state."""

    DARK = {"A_H": 0.006, "A_V": 0.0087, "B_H": 0.0107, "B_V": 0.0073}
    VMAX = {"A_H": 6.30, "A_V": 6.02, "B_H": 5.48, "B_V": 5.71}   # TRUE new values
    EPS = {"A_H": 0.0012, "A_V": 0.0100, "B_H": 0.0024, "B_V": 0.0097}
    BG = {"A_H": 0.0010, "A_V": 0.0006, "B_H": 0.0021, "B_V": 0.0013}   # stray light (V)
    A_AXIS = _unit((1.0, 0.03, 0.02))    # arm A analyser axis on the sphere
    B_AXIS = _unit((0.06, 0.04, 1.0))    # arm B (QWP not exactly at 45 deg)

    def __init__(self, clock: VirtualClock, mode: str, seed: int = 1,
                 noise_v: float = 0.0008, drift_deg_s: float = 0.05):
        # drift: the INPUT linear polarisation angle wanders (fibre creep).  0.05 deg/s
        # of polarisation angle = 0.1 deg/s on the sphere, about what the real
        # static test showed (Bottom +0.14 V in 30 s).
        self.drift = drift_deg_s
        self.clock = clock
        self.mode = mode
        self.rng = random.Random(seed)
        self.noise_v = noise_v
        self.gain = {k: (self.VMAX[k] - self.DARK[k]) / (1 - self.EPS[k]) for k in KEYS}
        a = math.radians(25.0)                       # input: linear 25 deg
        self.e_in = (complex(math.cos(a)), complex(math.sin(a)))
        # MPC320 paddle model: QWP-HWP-QWP with imperfect retardance + offsets
        self.mpc_gamma = (0.5 * math.pi * 1.05, math.pi * 0.97, 0.5 * math.pi * 0.95)
        self.mpc_off = (13.0, 40.0, 77.0)
        # free-space plates
        self.man_off = (9.0, 31.0)                   # (hwp, qwp) zero offsets
        self.mpc_hist: List[Tuple[float, tuple]] = [(0.0, (80.0, 80.0, 80.0))]
        self.operator: Optional[Callable[[float], tuple]] = None
        self.dark_mode: Optional[str] = None     # None = beam on; "bg" / "tr" = blocked
        self.t_op0 = float("inf")          # operator starts moving at this time
        self.window_s = 0.012

    # ---- ground truth ------------------------------------------------------
    def truth(self) -> Dict[str, Tuple[float, float]]:
        return {k: (self.gain[k] * (1 - self.EPS[k]) + self.DARK[k],
                    self.gain[k] * self.EPS[k] + self.DARK[k]) for k in KEYS}

    # ---- state -------------------------------------------------------------
    def params_at(self, t: float) -> tuple:
        if self.mode == "manual":
            assert self.operator is not None
            return self.operator(max(0.0, t - self.t_op0))   # still until started
        times = [h[0] for h in self.mpc_hist]
        i = bisect.bisect_right(times, t) - 1
        return self.mpc_hist[max(0, i)][1]

    def set_mpc(self, t: float, params: tuple) -> None:
        self.mpc_hist.append((t, tuple(params)))

    def stokes(self, params: tuple, t: float = 0.0):
        a = math.radians(25.0 + self.drift * t)
        e = (complex(math.cos(a)), complex(math.sin(a)))
        if self.mode == "manual":
            h, q = params
            e = _apply(_wp(math.radians(h + self.man_off[0]), math.pi), e)
            e = _apply(_wp(math.radians(q + self.man_off[1]), 0.5 * math.pi), e)
        else:
            for p, off, g in zip(params, self.mpc_off, self.mpc_gamma):
                e = _apply(_wp(math.radians(p + off), g), e)
        return _stokes(e)

    def volts_inst(self, params: tuple, t: float = 0.0) -> Dict[str, float]:
        if self.dark_mode is not None:           # beam blocked: electronics (+ stray light)
            return {k: self.DARK[k] + (self.BG[k] if self.dark_mode == "bg" else 0.0)
                    for k in KEYS}
        s = self.stokes(params, t)
        fa = 0.5 * (1 + sum(x * y for x, y in zip(self.A_AXIS, s)))
        fb = 0.5 * (1 + sum(x * y for x, y in zip(self.B_AXIS, s)))
        frac = {"A_H": fa, "A_V": 1 - fa, "B_V": fb, "B_H": 1 - fb}
        out = {}
        for k in KEYS:
            e = self.EPS[k]
            port = frac[k] * (1 - e) + (1 - frac[k]) * e
            out[k] = self.gain[k] * port + self.DARK[k]
        return out

    def vavg(self, key: str, t: float) -> float:
        """Window-averaged reading at time t, plus noise."""
        n = 4
        acc = 0.0
        for i in range(n):
            tt = t - self.window_s * i / (n - 1)
            acc += self.volts_inst(self.params_at(max(0.0, tt)), max(0.0, tt))[key]
        return acc / n + self.rng.gauss(0.0, self.noise_v)


# ------------------------------------------------------------------ scope ----

class _SimChan:
    def __init__(self, n):
        self.n = n
        self.display = False
        self.coupling = "AC"
        self._scale = 1.0
        self.offset = 0.0
        self.probe_rate = 1.0

    @property
    def scale(self):
        return self._scale

    @scale.setter
    def scale(self, v):
        self._scale = parse_value(snap_token(v, _ScopeChannel.SCALES))


class _SimMeasure:
    def __init__(self, scope):
        self._s = scope
        self.display = False

    @property
    def timer(self):
        return self._s._timer

    @timer.setter
    def timer(self, seconds):
        # exactly what the real driver does: Measure.timer -> format_value(...,'s')
        from mp720681 import format_value
        self._s.write(f":MEASure:TIMer {format_value(seconds, 's')}")

    @property
    def source(self):
        return f"CH{self._s._src}"

    @source.setter
    def source(self, ch):
        self._s.clock.sleep(0.003 + self._s.settle)
        self._s._src = int(str(ch).upper().lstrip("CH"))
        self._s._t_src = self._s.clock.now()


class _SimHorizontal:
    def __init__(self, scope):
        self._s = scope
        self._tb = "1.0ms"

    @property
    def scale(self):
        return parse_value(self._tb)

    @scale.setter
    def scale(self, v):
        self._tb = snap_token(v, _Horizontal.TIMEBASES)
        self._s.bench.window_s = 12 * parse_value(self._tb)

    def _get(self, cmd):
        return self._tb


class SimScope:
    """Just enough of mp720681.Oscilloscope for the calibration scripts."""

    def __init__(self, bench: SimBench, clock: VirtualClock):
        self.bench, self.clock = bench, clock
        self.settle = 0.25
        self.idn = "multicomp MP720681 SIMULATED"
        self.ch = {n: _SimChan(n) for n in range(1, 5)}
        self.measure = _SimMeasure(self)
        self.horizontal = _SimHorizontal(self)
        self._src = 1
        self._t_src = -1.0
        self._last = "0.000000e+00"
        self.queries = 0
        self._timer = 0.2                 # firmware default refresh
        self._snap: Dict[str, float] = {}
        self._snap_t = -1e9
        bench.window_s = 12 * 1e-3

    def write(self, cmd: str):
        """Only :MEASure:TIMer matters.  Models the behaviour seen on the real
        unit: a unit suffix is IGNORED, so '20.0ms' is taken as 20 (seconds)
        while the plain '0.02' is taken as 0.02 s."""
        self.clock.sleep(0.003 + self.settle)
        if cmd.upper().startswith(":MEASURE:TIMER"):
            import re
            m = re.search(r"([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)", cmd.split(None, 1)[1])
            if m:
                self._timer = float(m.group(1))
        return len(cmd)

    def run(self):
        return self

    def clear(self):
        return self

    def close(self):
        pass

    def query(self, cmd: str, retries=None):
        self.clock.sleep(0.012)                       # USB round trip
        self.queries += 1
        if cmd.upper().startswith("*IDN"):
            return self.idn
        if cmd.upper().startswith(":MEASURE:VAVG"):
            now = self.clock.now()
            if now - self._t_src < self._timer * 1.2:
                return self._last                     # STALE: previous channel
            if now - self._snap_t >= self._timer:     # engine refreshes ALL channels at once,
                self._snap = {k: self.bench.vavg(k, now) for k in KEYS}   # once per timer
                self._snap_t = now
            key = KEYS[[config.CH[k].channel_num for k in KEYS].index(self._src)]
            self._last = f"{self._snap[key]:.6e}"
            return self._last
        return None


# -------------------------------------------------------------------- MPC ----

class MoveTimeout(Exception):
    """Same NAME as mpc320.MoveTimeout (the scripts match on the class name)."""


class _SimPaddle:
    def __init__(self, mpc, n):
        self._m, self.number = mpc, n

    def move_to(self, deg, **kw):
        return self._m.move_all({self.number: deg})

    @property
    def position(self):
        return self._m.pos[self.number - 1]


class SimMPC:
    MAX_ANGLE_DEG = 160.0
    COUNTS_PER_DEG = 1370.0 / 170.0      # same encoder grid as the real driver
    n_paddles = 3

    def __init__(self, bench: SimBench, clock: VirtualClock, lost_prob: float = 0.0,
                 deadband_counts: float = 0.0, stuck: Optional[int] = None):
        # lost_prob: chance MOVE_COMPLETED is never delivered (paddle still moves)
        # deadband_counts: moves smaller than this many counts never complete (nothing moves)
        # stuck: paddle number that never moves (e.g. disabled / blocked)
        self.lost_prob, self.deadband, self.stuck = lost_prob, deadband_counts, stuck
        self.bench, self.clock = bench, clock
        self.pos = list(bench.mpc_hist[0][1])
        self.paddle = {n: _SimPaddle(self, n) for n in (1, 2, 3)}
        self.velocity = 50
        self.check_enabled = True
        self.move_timeout = 20.0
        self.idn = "MPC320 SIMULATED"
        self.moves = 0

    def enable(self, *a):
        return self

    def positions(self):
        return {i + 1: p for i, p in enumerate(self.pos)}

    def stop_all(self, **kw):
        pass

    def close(self):
        pass

    def move_all(self, angles: Dict[int, float], **kw):
        for a in angles.values():
            if not 0.0 <= a <= self.MAX_ANGLE_DEG:
                raise ValueError(f"angle out of range: {a}")
        dist = max((abs(a - self.pos[n - 1]) for n, a in angles.items()), default=0.0)
        if dist * self.COUNTS_PER_DEG < self.deadband or dist == 0.0:
            self.clock.sleep(self.move_timeout)        # no MOVE_COMPLETED ever arrives
            raise MoveTimeout("did not finish")
        dt = 0.06 + dist / (4.0 * self.velocity)       # 400 deg/s at 100 %
        self.clock.sleep(dt)
        for n, a in angles.items():
            if n != self.stuck:
                self.pos[n - 1] = a
        self.bench.set_mpc(self.clock.now(), tuple(self.pos))
        self.moves += 1
        if self.stuck in angles or self.bench.rng.random() < self.lost_prob:
            self.clock.sleep(self.move_timeout)
            raise MoveTimeout("did not finish")
        return {}


# ------------------------------------------------------------ the operator ---

def raster_operator(q_step: float = 2.0, h_speed: float = 4.0):
    """A very patient human: sweeps the HWP slowly through 180 deg for each QWP
    angle in turn (boustrophedon).  Returns (operator(t), total_seconds)."""
    row_t = 180.0 / h_speed
    n_rows = int(180.0 / q_step)

    def op(t: float):
        row = min(n_rows - 1, int(t // row_t))
        x = (t - row * row_t) * h_speed
        h = x if row % 2 == 0 else 180.0 - x
        return (max(0.0, min(180.0, h)), row * q_step)

    return op, n_rows * row_t


class Sim:
    def __init__(self, mode: str, seed: int = 1, drift_deg_s: float = 0.05):
        self.clock = VirtualClock()
        self.bench = SimBench(self.clock, mode, seed, drift_deg_s=drift_deg_s)
        self.scope = SimScope(self.bench, self.clock)
        self.mpc = SimMPC(self.bench, self.clock) if mode == "mpc" else None
        self.manual_duration = 0.0
        if mode == "manual":
            op, total = raster_operator()
            self.bench.operator = op
            self.manual_duration = total

    def start_operator(self) -> None:
        """Hands start moving NOW (call after the still-light timing check)."""
        self.bench.t_op0 = self.clock.now()


def make_sim(mode: str, seed: int = 1, drift_deg_s: float = 0.05) -> Sim:
    return Sim(mode, seed, drift_deg_s)
