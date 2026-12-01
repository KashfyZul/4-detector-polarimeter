"""
cmp_common.py -- shared pieces of the PAX1000-vs-fiberbench comparison.

THE MODEL BEING TESTED
----------------------
Both polarimeters see the same MPC320 output, but each through its own fibre
run (50:50 splitter -> fibre -> instrument).  A lossless, non-depolarising
fibre run is, on the Poincare sphere, a ROTATION.  So

        u_pax  =  R_pax  s            (u: PAX unit Stokes vector, 3 components)
        v_fb   =  R_fb   s            (v: the same light in the fiberbench frame)
        v_fb   =  R  u_pax            R = R_fb R_pax^T   (fixed rotation)

The relation is therefore a constant ROTATION, not a constant additive offset
(a constant offset in azimuth/ellipticity or in s1/s3 only arises for special R).

The fiberbench measures only TWO components of v_fb (s1 and s3; s2 is not
measurable with this architecture, see config.py):

        s1_fb = a . v_fb = (R^T a) . u_pax  =  alpha . u_pax
        s3_fb = b . v_fb = (R^T b) . u_pax  =  beta  . u_pax

where a, b are the unit analyser axes of arm A and arm B.  alpha and beta are
two FIXED vectors in the PAX frame.  If the fiberbench is correct and the
fibres are stable then
        |alpha| = |beta| = 1      (gain)
        intercept = 0             (no zero offset)
        residual ~ noise          (no non-linearity / drift)
These are exactly the numbers cmp_analyze.py reports.

Nothing here touches hardware.
"""

from __future__ import annotations

import csv
import json
import math
import sys
from dataclasses import asdict
from datetime import datetime
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence

import numpy as np

HERE = Path(__file__).resolve().parent            # ...\pax comparison
ROOT = HERE.parent                                # ...\pax vs fiberbench calib
CALDIR = ROOT / "detector calibration"            # cal_common.py, sim_hardware.py
RUNS = HERE / "runs"                              # default output folder

for _p in (CALDIR, ROOT):                         # ROOT ends up first on sys.path
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import config                                      # noqa: E402  (the polarimeter's own config)

# main.py appends to a RELATIVE session_dark_log.csv (wherever it is started from); keep the one
# log next to the polarimeter code no matter which folder these scripts are run from.
_sd = getattr(config, "SESSION_DARK_LOG", None)
if _sd and not Path(_sd).is_absolute():
    config.SESSION_DARK_LOG = str(ROOT / _sd)

KEYS: List[str] = list(config.ORDER)               # ["A_H", "A_V", "B_H", "B_V"]
RESULTS_CSV = HERE / "pax_vs_fb_results.csv"       # one row per analysed run, appended


# ===========================================================================
#  Run bookkeeping
# ===========================================================================

def new_run_id() -> str:
    return datetime.now().strftime("%Y%m%d_%H%M%S")


def step_columns() -> List[str]:
    """Column layout of cmp_<run>_steps.csv (one row per SOP step)."""
    cols = ["step", "phase", "t_s", "timestamp", "ok", "note",
            "p1_cmd", "p2_cmd", "p3_cmd", "p1", "p2", "p3",
            # PAX1000 (Stokes-averaged over pax_n scans)
            "pax_n", "pax_s1", "pax_s2", "pax_s3", "pax_dop", "pax_dop_mean",
            "pax_power_dbm", "pax_power_rel_std", "pax_az_deg", "pax_el_deg",
            "pax_sop_std_deg", "pax_bad_scans"]
    # fiberbench raw volts: block A (before the PAX read), block B (after), pooled std
    cols += [f"VA_{k}" for k in KEYS] + [f"VB_{k}" for k in KEYS] + [f"Vsd_{k}" for k in KEYS]
    # fiberbench as computed live by stokes.py (analysis recomputes from the volts)
    cols += ["fb_frames", "fb_S0", "fb_s1", "fb_s3", "fb_rho", "fb_sumA", "fb_sumB"]
    return cols


class CsvLog:
    """Append-only CSV that is flushed after every row (a crash loses nothing)."""

    def __init__(self, path: Path, columns: Sequence[str]):
        self.path = Path(path)
        self.columns = list(columns)
        self._f = open(self.path, "w", newline="", encoding="utf-8")
        self._w = csv.writer(self._f)
        self._w.writerow(self.columns)
        self._f.flush()

    def write(self, row: Dict[str, object]) -> None:
        out = []
        for c in self.columns:
            v = row.get(c, "")
            if isinstance(v, float):
                v = "" if math.isnan(v) else f"{v:.7g}"
            out.append(v)
        self._w.writerow(out)
        self._f.flush()

    def close(self) -> None:
        try:
            self._f.close()
        except Exception:
            pass


def read_csv_columns(path: Path) -> Dict[str, np.ndarray]:
    """CSV -> {column: array}.  Numeric columns become float arrays (blank -> nan)."""
    with open(path, newline="", encoding="utf-8") as f:
        rd = csv.DictReader(f)
        cols: Dict[str, list] = {k: [] for k in rd.fieldnames or []}
        for row in rd:
            for k in cols:
                cols[k].append(row.get(k, ""))
    out: Dict[str, np.ndarray] = {}
    for k, vals in cols.items():
        try:
            out[k] = np.array([float(v) if v != "" else math.nan for v in vals], dtype=float)
        except ValueError:
            out[k] = np.array(vals, dtype=object)
    return out


def json_default(o):
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    return str(o)


def write_json(path: Path, obj) -> None:
    with open(path, "w", encoding="utf-8") as f:
        json.dump(obj, f, indent=2, default=json_default)


def fb_config_snapshot() -> dict:
    """Everything about the fiberbench calibration that the Stokes numbers depend on."""
    import calibration
    return {
        "GAIN": getattr(config, "GAIN", None),
        "S3_SIGN": config.S3_SIGN,
        "DARK_MODE": config.DARK_MODE,
        "SESSION_DARK_MODE": getattr(config, "SESSION_DARK_MODE", None),
        "ORDER": list(config.ORDER),
        "CH": {k: asdict(config.CH[k]) for k in config.ORDER},
        "session_offsets": {str(k): v for k, v in calibration._SESSION_OFFSET.items()},
    }


def apply_fb_config(snap: dict) -> None:
    """Re-create the calibration that was in force during an acquisition."""
    import calibration
    from channel import Channel
    for k, d in snap["CH"].items():
        config.CH[k] = Channel(**d)
    config.S3_SIGN = snap["S3_SIGN"]
    config.DARK_MODE = snap["DARK_MODE"]
    calibration.set_session_offsets({int(k): v for k, v in snap.get("session_offsets", {}).items()})


# ===========================================================================
#  Sphere maths
# ===========================================================================

def unit_rows(U: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(U, axis=1, keepdims=True)
    return U / np.where(n > 0, n, 1.0)


def angle_deg(a: Sequence[float], b: Sequence[float]) -> float:
    """Angle between two 3-vectors, degrees (robust near 0 and 180)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    return math.degrees(math.atan2(np.linalg.norm(np.cross(a, b)), float(np.dot(a, b))))


def fibonacci_sphere(n: int) -> np.ndarray:
    i = np.arange(n) + 0.5
    phi = math.pi * (3.0 - math.sqrt(5.0)) * i
    z = 1.0 - 2.0 * i / n
    r = np.sqrt(1.0 - z * z)
    return np.c_[r * np.cos(phi), r * np.sin(phi), z]


def coverage(U: np.ndarray) -> Dict[str, float]:
    """How well the measured SOPs fill the sphere.

    min_eig   smallest eigenvalue of (U^T U)/N; 1/3 for a perfectly uniform spread,
              -> 0 when the points lie near a plane or a line (fit ill-conditioned).
    max_gap   radius (deg) of the biggest cap containing no measured SOP.
    """
    U = unit_rows(np.asarray(U, float))
    ev = np.linalg.eigvalsh(U.T @ U / max(1, len(U)))
    g = fibonacci_sphere(3000)
    maxdot = (g @ U.T).max(axis=1)
    gap = float(np.degrees(np.arccos(np.clip(maxdot, -1, 1))).max())
    return {"min_eig": float(ev[0]), "max_gap_deg": gap}


# ===========================================================================
#  The regression  y = c . u  (+ intercept)
# ===========================================================================

def fit_axis(U: np.ndarray, y: np.ndarray, intercept: bool = False) -> Dict[str, object]:
    """Ordinary least squares of a fiberbench Stokes component on the PAX unit vectors.

        y_i = c . u_i  [+ c0]

    Returns dict: coef (3,), c0, gain=|c|, gain_se, c0_se, resid (n,), rms, n.
    gain is the fiberbench scale error (1 = exactly normalised); c0 a zero offset.
    """
    U = np.asarray(U, float)
    y = np.asarray(y, float)
    n = len(y)
    X = np.c_[U, np.ones(n)] if intercept else U
    p = X.shape[1]
    if n <= p:
        raise ValueError(f"need more than {p} points for the fit, have {n}")
    beta, *_ = np.linalg.lstsq(X, y, rcond=None)
    pred = X @ beta
    resid = y - pred
    dof = n - p
    s2 = float(resid @ resid) / dof
    cov = s2 * np.linalg.pinv(X.T @ X)
    c = beta[:3]
    gain = float(np.linalg.norm(c))
    gain_se = float(math.sqrt(max(0.0, (c @ cov[:3, :3] @ c))) / gain) if gain > 0 else math.nan
    return {"coef": c, "cov_coef": cov[:3, :3], "c0": float(beta[3]) if intercept else 0.0,
            "c0_se": float(math.sqrt(cov[3, 3])) if intercept else 0.0,
            "gain": gain, "gain_se": gain_se, "resid": resid, "pred": pred,
            "rms": float(math.sqrt(float(resid @ resid) / n)), "n": n}


# ===========================================================================
#  Sweep design
# ===========================================================================

def _halton(i: int, base: int) -> float:
    f, r = 1.0, 0.0
    while i > 0:
        f /= base
        r += f * (i % base)
        i //= base
    return r


def halton_points(n: int, lo: float, hi: float) -> List[tuple]:
    """n quasi-random (Halton) paddle triples in [lo, hi]^3: even in PADDLE space."""
    return [(lo + (hi - lo) * _halton(i + 1, 2),
             lo + (hi - lo) * _halton(i + 1, 3),
             lo + (hi - lo) * _halton(i + 1, 5)) for i in range(n)]


def plan_from_points(pts: Sequence[Sequence[float]], lo: float, hi: float, seed: int,
                     anchor_every: int) -> List[Dict[str, object]]:
    """Order `pts` into a run plan: shuffled with `seed` (so slow fibre drift is not correlated
    with position on the sphere), the ANCHOR state (mid-range paddles) first, re-visited every
    `anchor_every` steps and at the end to measure drift and repeatability inside the run."""
    import random
    pts = [tuple(p) for p in pts]
    random.Random(seed).shuffle(pts)
    anchor = (0.5 * (lo + hi),) * 3
    plan: List[Dict[str, object]] = [{"phase": "anchor", "p": anchor}]
    for k, p in enumerate(pts, 1):
        plan.append({"phase": "sweep", "p": p})
        if anchor_every and k % anchor_every == 0:
            plan.append({"phase": "anchor", "p": anchor})
    if plan[-1]["phase"] != "anchor":
        plan.append({"phase": "anchor", "p": anchor})
    return plan


def make_sweep(n: int, lo: float, hi: float, seed: int, anchor_every: int
               ) -> List[Dict[str, object]]:
    """Paddle-space sweep (the original design; --pool-factor 1): n Halton paddle triples."""
    return plan_from_points(halton_points(n, lo, hi), lo, hi, seed, anchor_every)


def select_even(U: np.ndarray, n: int, visited: Optional[np.ndarray] = None) -> List[int]:
    """Farthest-point (maximin) selection on the sphere.

    U        (m, 3) SOPs that the paddles can reach (e.g. measured by the PAX in a pre-scan)
    visited  (k, 3) SOPs that are already in the run (the anchor); counted as chosen
    Returns n indices into U (fewer if U is smaller) such that each new pick is the SOP farthest
    (in angle) from everything picked so far: an even spread over the sphere, whatever the
    paddle-angle -> SOP map looks like.
    """
    U = unit_rows(np.asarray(U, float))
    m = len(U)
    n = min(n, m)
    if visited is not None and len(visited):
        V = unit_rows(np.asarray(visited, float))
        dmax = (U @ V.T).max(axis=1)                  # cosine to the nearest chosen SOP
    else:
        dmax = np.full(m, -1.0)
    picked: List[int] = []
    if visited is None or not len(visited):
        picked.append(0)                              # nothing chosen yet: start from point 0
        dmax = np.maximum(dmax, U @ U[0])
    while len(picked) < n:
        dmax_masked = dmax.copy()
        dmax_masked[picked] = 2.0                     # never pick twice
        k = int(np.argmin(dmax_masked))
        picked.append(k)
        dmax = np.maximum(dmax, U @ U[k])
    return picked[:n]


def fmt_hms(seconds: float) -> str:
    s = int(round(seconds))
    return f"{s // 60}:{s % 60:02d}"
