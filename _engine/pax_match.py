"""
pax_match.py -- show main.py's SOP in the PAX1000's frame, with the zero offsets of s1 and s3 removed.

WHY NOT JUST SUBTRACT THE OFFSETS?
    The run cmp_20261116_174056 found, for the fiberbench against the PAX1000
        s1_fb = alpha . u_pax + c1        alpha = (+0.82, +0.59, +0.12)   c1 = -0.0187
        s3_fb = beta  . u_pax + c3        beta  = (+0.42, -0.56, -0.72)   c3 = +0.0077
    The two instruments sit behind different fibres, so their axes differ by a FIXED ROTATION on the
    Poincare sphere.  Subtracting c1 and c3 removes the offsets but leaves that rotation, so
    s1_fb - c1 is still not the PAX's S1 (it is ~0.4 rms away); likewise s3.  To make the numbers
    equal the PAX GUI the rotation has to be undone as well.  This file does both.

HOW
    The fiberbench measures two numbers (s1, s3); the PAX frame has three (u1, u2, u3).  With the light
    fully polarised (|u| = 1; true for a DFB) the two measurements pin u down to two candidates:

        u0 = A^T (A A^T)^-1 [s1 - c1, s3 - c3]          (A = rows alpha, beta : the shortest solution)
        u  = u0 +/- sqrt(1 - |u0|^2) * g                (g = unit vector along alpha x beta)

    The two candidates are mirror images through the plane of alpha and beta -- exactly the sign of s2
    that the fiberbench cannot measure ("s2 is NOT measurable", config.py).  So the result matches the
    PAX GUI ONLY IF THE RIGHT CANDIDATE IS SHOWN.  Policy (--branch):
        nearest (default) the candidate closest to the one shown for the previous reading; the first
               reading uses --pax-now (else '+').  main.py takes one reading per ENTER with arbitrary SOP
               changes in between, so no motion model applies; this is right as long as the SOP did not
               cross the alpha-beta plane since the last reading.  When it did, the display jumps to the
               mirror image: type  f  at the ENTER prompt to flip to the other candidate, or  s  to
               re-seed from the PAX's current S1,S2,S3.  Each report also prints the mirror candidate.
        track  a velocity-following filter for a CONTINUOUS, closely spaced stream of readings (a few deg
               per reading).  Do not use it with main.py's one-reading-per-ENTER use: it extrapolates
               a velocity that does not exist and picks the wrong side.
        +      always the candidate on the +alpha x beta side.
        -      always the other.
    The sphere in main.py's GUI draws (s1, +y, s3) and (s1, -y, s3), so the ambiguity stays visible.

    Not corrected: handedness (the fit cannot see a sign flip of s3 -- use validate.py), and any change of the
    fibres after the splitter (the rotation is only valid while they are untouched: redo the comparison
    run and 'fit' again).  Measured accuracy of this mapping on its own calibration run: see 'check'.

USE  (main.py, cli.py, stokes.py, report.py, sphere.py are NOT modified)
    python pax_match.py fit                       fit from the newest pax comparison/runs/*_steps.csv and
                                                  save pax_match_cal.json  (or:  fit path\\to\\run_steps.csv)
    python pax_match.py check                     how well does it reproduce the PAX on that run's data?
    python pax_match.py run                       main.py, with the corrected SOP in report, GUI and log
    python pax_match.py run --pax-now=0.31,-0.52,0.79   start on the candidate matching the PAX's reading now
    python pax_match.py run --model quad          second-order model (needs a re-fit with this version)
    python pax_match.py run --branch +            fixed branch;  --mode offset : literal offset-only version
                                                  (stays in the fiberbench frame, does NOT match the PAX)
    python pax_match.py --selftest                offline test of the maths

Corrected values replace s1, s3, y_max, rho, arc_deg, chi, psi in everything main.py shows and in the
log CSV (raw volts are logged too, so nothing is lost).  Extra keys on the result dict: u1 u2 u3, alt
(the mirror candidate), raw_s1, raw_s3, branch.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from datetime import datetime
from pathlib import Path
from typing import Optional, Tuple

import numpy as np

HERE = Path(__file__).resolve().parent
CMP_DIR = HERE / "pax comparison"
RUNS = CMP_DIR / "runs"
CAL_FILE = HERE / "pax_match_cal.json"

sys.path.insert(0, str(HERE))


# ===========================================================================
#  Maths (no hardware, no config needed)
# ===========================================================================

def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def angle_deg(a, b) -> float:
    a, b = _unit(a), _unit(b)
    return math.degrees(math.acos(max(-1.0, min(1.0, float(a @ b)))))


class Mapper:
    """s1_fb = alpha.u + c1,  s3_fb = beta.u + c3   ->   u in the PAX frame."""

    def __init__(self, alpha, beta, c1: float, c3: float):
        self.alpha = np.asarray(alpha, float)
        self.beta = np.asarray(beta, float)
        self.c1, self.c3 = float(c1), float(c3)
        self.A = np.vstack([self.alpha, self.beta])
        self.AAt = self.A @ self.A.T
        g = np.cross(self.alpha, self.beta)
        if np.linalg.norm(g) < 1e-6:
            raise ValueError("alpha and beta are parallel: the calibration is degenerate")
        self.g = g / np.linalg.norm(g)

    def candidates(self, s1: float, s3: float) -> Tuple[np.ndarray, np.ndarray, bool]:
        """(u_plus, u_minus, clamped).  clamped: the measurement is inconsistent with |u| = 1
        (noise / partly polarised light); the in-plane part is then scaled onto the sphere."""
        d = np.array([s1 - self.c1, s3 - self.c3])
        u0 = self.A.T @ np.linalg.solve(self.AAt, d)
        t2 = 1.0 - float(u0 @ u0)
        clamped = t2 < 0.0
        if clamped:
            u0 = u0 / np.linalg.norm(u0)
            t2 = 0.0
        t = math.sqrt(t2)
        return u0 + t * self.g, u0 - t * self.g, clamped

    def to_json(self) -> dict:
        return dict(alpha=self.alpha.tolist(), beta=self.beta.tolist(), c1=self.c1, c3=self.c3)

    @classmethod
    def from_json(cls, d: dict) -> "Mapper":
        return cls(d["alpha"], d["beta"], d["c1"], d["c3"])


def _quad_features(U: np.ndarray) -> np.ndarray:
    """[u1 u2 u3 1  u1^2 u2^2 u1u2 u1u3 u2u3]   (u3^2 is not independent on the unit sphere)."""
    U = np.atleast_2d(np.asarray(U, float))
    return np.hstack([U, np.ones((len(U), 1)),
                      np.c_[U[:, 0] ** 2, U[:, 1] ** 2, U[:, 0] * U[:, 1], U[:, 0] * U[:, 2], U[:, 1] * U[:, 2]]])


class QuadMapper:
    """Second-order model  [s1_fb, s3_fb] = Phi(u) . C   (Phi: _quad_features, C: 9 x 2).

    The straight-line model leaves a small systematic residual because s1, s3 are RATIOS of detector
    signals: a leftover span / zero mismatch bends the response.  This model absorbs that.  It is inverted
    numerically: grid search on the sphere, then Gauss-Newton, once for each side of the alpha-beta plane
    (the same two-way ambiguity as the linear model).  Same interface as Mapper.
    """

    _GRID = 30000

    def __init__(self, coef, lin: Mapper):
        self.coef = np.asarray(coef, float)                  # (9, 2)
        self.lin = lin                                       # supplies g (the plane normal) and c1, c3
        self.g, self.c1, self.c3 = lin.g, lin.c1, lin.c3
        self._G = self._GF = self._side = None

    def forward(self, U) -> np.ndarray:
        return _quad_features(U) @ self.coef

    def _grid(self):
        if self._G is None:
            i = np.arange(self._GRID) + 0.5
            phi = math.pi * (3.0 - math.sqrt(5.0)) * i
            z = 1.0 - 2.0 * i / self._GRID
            r = np.sqrt(1.0 - z * z)
            self._G = np.c_[r * np.cos(phi), r * np.sin(phi), z]
            self._GF = self.forward(self._G)
            self._side = self._G @ self.g
        return self._G, self._GF, self._side

    def _refine(self, x, s) -> np.ndarray:
        x = x / np.linalg.norm(x)
        for _ in range(25):
            r = self.forward(x)[0] - s
            J = np.zeros((2, 3))
            h = 1e-5
            for j in range(3):
                d = np.zeros(3)
                d[j] = h
                J[:, j] = (self.forward(x + d)[0] - self.forward(x - d)[0]) / (2 * h)
            a = np.array([1.0, 0, 0]) if abs(x[0]) < 0.9 else np.array([0, 1.0, 0])
            e1 = np.cross(x, a)
            e1 /= np.linalg.norm(e1)
            e2 = np.cross(x, e1)
            step = np.clip(-np.linalg.lstsq(J @ np.c_[e1, e2], r, rcond=1e-3)[0], -0.1, 0.1)
            x = x + step[0] * e1 + step[1] * e2
            x /= np.linalg.norm(x)
            if abs(step).max() < 1e-9:
                break
        return x

    def candidates(self, s1: float, s3: float) -> Tuple[np.ndarray, np.ndarray, bool]:
        s = np.array([s1, s3], float)
        G, GF, side = self._grid()
        d = ((GF - s) ** 2).sum(axis=1)
        out, worst = [], 0.0
        for mask in (side >= 0.0, side < 0.0):
            i = np.where(mask)[0][np.argmin(d[mask])]
            u = self._refine(G[i], s)
            worst = max(worst, float(np.linalg.norm(self.forward(u)[0] - s)))
            out.append(u)
        return out[0], out[1], worst > 0.05                   # inconsistent with |u| = 1 (noise / DOP < 1)

    def to_json(self) -> dict:
        return {"coef": self.coef.tolist()}

    @classmethod
    def from_json(cls, d: dict, lin: Mapper) -> "QuadMapper":
        return cls(d["coef"], lin)


class Corrector:
    """Turns stokes.stokes() output into the corrected dict that report/sphere/logger use."""

    def __init__(self, mapper: Mapper, branch: str = "nearest", mode: str = "frame"):
        if branch not in ("+", "-", "track", "nearest"):
            raise ValueError("branch must be '+', '-', 'track' or 'nearest'")
        if mode not in ("frame", "offset"):
            raise ValueError("mode must be 'frame' or 'offset'")
        self.m, self.branch, self.mode = mapper, branch, mode
        self.reset()
        self.clamped_count = 0

    def reset(self):
        self._x: Optional[np.ndarray] = None       # filtered SOP (PAX frame) of the followed branch
        self._v = np.zeros(3)                      # its velocity per reading
        self._seed_u: Optional[np.ndarray] = None
        self._ref: Optional[np.ndarray] = None     # last displayed SOP ('nearest' mode reference)
        self._last = None                          # (raw dict, up, um, k) of the latest reading
        self._flipped = False                      # '+'/'-' modes: user flipped the side

    def seed(self, u) -> None:
        """Tell the tracker which side the SOP is on: the PAX's current S1,S2,S3 (any scale)."""
        self._seed_u = _unit(u)
        self._ref = self._seed_u
        self._x, self._v = None, np.zeros(3)       # 'track' filter restarts from the seed

    # alpha-beta filter gains: position / velocity
    _GA, _GB = 0.4, 0.08

    def _track(self, up, um) -> int:
        """Follow one branch with an alpha-beta filter.  Returns 0 for '+', 1 for '-'.

        The two candidates differ only by the side of the alpha-beta plane the SOP is on, and the real SOP
        passes THROUGH that plane.  Picking the candidate nearest the previous reading bounces off the plane
        and locks onto the mirror path; picking the one nearest a velocity-extrapolated prediction carries the
        path through, because the velocity is smoothed over many readings and is not upset by the few noisy
        readings next to the plane (where the two candidates nearly coincide anyway).
        """
        C = (up, um)
        if self._x is None:                        # first reading: start side from --pax-now, else '+'
            if self._seed_u is not None:
                k = 0 if angle_deg(up, self._seed_u) <= angle_deg(um, self._seed_u) else 1
            else:
                k = 0
            self._x = C[k].copy()
            return k
        xp = self._x + self._v
        k = 0 if np.sum((up - xp) ** 2) <= np.sum((um - xp) ** 2) else 1
        e = C[k] - xp
        self._x = xp + self._GA * e
        self._x = self._x / np.linalg.norm(self._x)
        self._v = self._v + self._GB * e
        return k

    def __call__(self, r: dict) -> dict:
        out = dict(r)
        out["raw_s1"], out["raw_s3"] = r["s1"], r["s3"]
        if self.mode == "offset":                                  # literal: subtract zero offsets only
            s1, s3 = r["s1"] - self.m.c1, r["s3"] - self.m.c3
            rho = math.hypot(s1, s3)
            y = math.sqrt(max(0.0, 1.0 - rho * rho))
            out.update(s1=s1, s3=s3, rho=rho, y_max=y,
                       arc_deg=math.degrees(math.acos(max(-1.0, min(1.0, rho)))),
                       chi=0.5 * math.degrees(math.asin(max(-1.0, min(1.0, s3)))),
                       psi=0.5 * math.degrees(math.atan2(y, s1)), branch="offset")
            return out

        up, um, clamped = self.m.candidates(r["s1"], r["s3"])
        self.clamped_count += int(clamped)
        if self.branch == "+":
            k, name = 0, "+"
        elif self.branch == "-":
            k, name = 1, "-"
        elif self.branch == "nearest":
            # Readings in main.py are taken one ENTER at a time, with arbitrary SOP changes in between, so
            # no motion model can be trusted: take the candidate closest to what was shown last time
            # (or to --pax-now at the start).  Wrong only if the SOP crossed the alpha-beta plane: 'f' flips.
            ref = self._ref
            k = 0 if (ref is None or angle_deg(up, ref) <= angle_deg(um, ref)) else 1
            name = "nearest"
        else:
            k, name = self._track(up, um), "track"
        if self._flipped and self.branch in ("+", "-"):
            k = 1 - k
        return self._build(out, r, up, um, k, name)

    def _build(self, out: dict, r: dict, up, um, k: int, name: str) -> dict:
        u, alt = (up, um) if k == 0 else (um, up)
        self._ref = u
        self._last = (r, up, um, k, name)
        u1, u2, u3 = (float(x) for x in u)
        rho = math.hypot(u1, u3)
        out.update(
            s1=u1, s3=u3, y_max=abs(u2), rho=rho,
            arc_deg=math.degrees(math.acos(max(-1.0, min(1.0, rho)))),
            chi=0.5 * math.degrees(math.asin(max(-1.0, min(1.0, u3)))),
            psi=0.5 * math.degrees(math.atan2(u2, u1)),            # signed: the branch is now chosen
            u1=u1, u2=u2, u3=u3, alt=tuple(float(x) for x in alt), branch=name)
        return out

    def flip(self) -> Optional[dict]:
        """Show the OTHER candidate of the latest reading and make it the reference for the next ones."""
        if self._last is None:
            return None
        r, up, um, k, name = self._last
        out = dict(r)
        out["raw_s1"], out["raw_s3"] = r["s1"], r["s3"]
        if self.branch in ("+", "-"):
            self._flipped = not self._flipped
        res = self._build(out, r, up, um, 1 - k, name + " (flipped)")
        if self.branch == "track":
            self._x, self._v = np.array([res["u1"], res["u2"], res["u3"]], float), np.zeros(3)
        return res

    def reseed_current(self, u) -> Optional[dict]:
        """Pick the candidate of the latest reading closest to the PAX values `u`."""
        if self._last is None:
            self.seed(u)
            return None
        r, up, um, k, name = self._last
        self.seed(u)
        out = dict(r)
        out["raw_s1"], out["raw_s3"] = r["s1"], r["s3"]
        kk = 0 if angle_deg(up, self._seed_u) <= angle_deg(um, self._seed_u) else 1
        res = self._build(out, r, up, um, kk, name + " (reseeded)")
        if self.branch == "track":
            self._x = np.array([res["u1"], res["u2"], res["u3"]], float)
        return res


# ===========================================================================
#  Fit from a comparison run
# ===========================================================================

def newest_steps() -> Path:
    runs = sorted(RUNS.glob("cmp_*_steps.csv"))
    runs = [p for p in runs if "sim" not in p.name.lower()]
    if not runs:
        raise SystemExit(f"no *_steps.csv found in {RUNS}")
    return runs[-1]


def _load_run(steps: Path):
    sys.path.insert(0, str(CMP_DIR))
    sys.path.insert(0, str(HERE / "detector calibration"))
    import cmp_common as cm
    import cmp_analyze as ca
    cols, meta, idx = ca.load(steps, "acquisition")            # re-applies the acquisition-time calibration
    fb = ca.fb_from_volts(cols, idx)
    idx = fb["idx"]
    U = cm.unit_rows(np.c_[cols["pax_s1"][idx], cols["pax_s2"][idx], cols["pax_s3"][idx]])
    return cm, meta, U, np.asarray(fb["s1"], float), np.asarray(fb["s3"], float)


def fit(steps: Path) -> dict:
    cm, meta, U, s1, s3 = _load_run(steps)
    f1 = cm.fit_axis(U, s1, True)
    f3 = cm.fit_axis(U, s3, True)
    cfg = meta.get("fb_config") or {}
    Y = np.c_[s1, s3]
    qc, *_ = np.linalg.lstsq(_quad_features(U), Y, rcond=None)
    qres = Y - _quad_features(U) @ qc
    cal = dict(
        created=datetime.now().isoformat(timespec="seconds"),
        source_steps=steps.name,
        n_states=int(len(U)),
        wavelength_nm=meta.get("wavelength_nm"),
        mapper=Mapper(f1["coef"], f3["coef"], f1["c0"], f3["c0"]).to_json(),
        fit=dict(gain_s1=float(f1["gain"]), gain_s3=float(f3["gain"]),
                 rms_s1=float(f1["rms"]), rms_s3=float(f3["rms"]),
                 c1_se=float(f1["c0_se"]), c3_se=float(f3["c0_se"]),
                 angle_alpha_beta_deg=angle_deg(f1["coef"], f3["coef"])),
        fb_config={"CH": cfg.get("CH"), "S3_SIGN": cfg.get("S3_SIGN")},
        quad=dict(QuadMapper(qc, Mapper(f1["coef"], f3["coef"], f1["c0"], f3["c0"])).to_json(),
                  rms_s1=float(qres[:, 0].std()), rms_s3=float(qres[:, 1].std())),
    )
    return cal


def _errors(mapper, U, s1, s3) -> np.ndarray:
    """Angle to the PAX SOP using the better of the two candidates (branch known)."""
    e = []
    for i in range(len(U)):
        up, um, _ = mapper.candidates(float(s1[i]), float(s3[i]))
        e.append(min(angle_deg(up, U[i]), angle_deg(um, U[i])))
    return np.array(e)


def _cv_errors(U, s1, s3, quad: bool, K: int = 5) -> np.ndarray:
    """K-fold cross-validation: fit on (K-1)/K of the states, reconstruct the held-out ones."""
    n = len(U)
    perm = np.random.default_rng(0).permutation(n)
    err = np.zeros(n)
    for k in range(K):
        te = perm[k::K]
        tr = np.setdiff1d(perm, te)
        f = []
        for y in (s1, s3):
            A = np.c_[U[tr], np.ones(len(tr))]
            f.append(np.linalg.lstsq(A, y[tr], rcond=None)[0])
        lin = Mapper(f[0][:3], f[1][:3], f[0][3], f[1][3])
        m = lin
        if quad:
            qc, *_ = np.linalg.lstsq(_quad_features(U[tr]), np.c_[s1[tr], s3[tr]], rcond=None)
            m = QuadMapper(qc, lin)
        err[te] = _errors(m, U[te], s1[te], s3[te])
    return err


def check(steps: Path, cal: dict, cv: bool = True) -> None:
    """How well does the mapping reproduce the PAX?  In-sample, and (cv=True) cross-validated."""
    cm, meta, U, s1, s3 = _load_run(steps)
    lin = Mapper.from_json(cal["mapper"])
    quad = QuadMapper.from_json(cal["quad"], lin) if cal.get("quad") else None
    n = len(U)

    raw, off = [], []
    for i in range(n):
        for tag, (a, b) in (("raw", (s1[i], s3[i])), ("off", (s1[i] - lin.c1, s3[i] - lin.c3))):
            rho = math.hypot(a, b)
            y = math.sqrt(max(0.0, 1.0 - rho * rho))
            e = min(angle_deg((a, y, b), U[i]), angle_deg((a, -y, b), U[i]))
            (raw if tag == "raw" else off).append(e)

    def row(name, e):
        e = np.asarray(e)
        print(f"  {name:<56} median {np.median(e):6.2f}   95% {np.percentile(e, 95):6.2f}   max {e.max():6.2f}")
    print(f"\n  angle between the corrected SOP and the PAX1000 SOP [deg], {n} states of {steps.name}")
    print("  (branch known = the better of the two mirror candidates is taken)\n")
    row("raw main.py s1,s3 read as if PAX", raw)
    row("offsets removed only", off)
    row("frame mapping, linear model       (in-sample)", _errors(lin, U, s1, s3))
    if quad:
        row("frame mapping, quadratic model    (in-sample)", _errors(quad, U, s1, s3))
    if cv:
        row("frame mapping, linear model       (5-fold CV)", _cv_errors(U, s1, s3, False))
        row("frame mapping, quadratic model    (5-fold CV)", _cv_errors(U, s1, s3, True))
    if cal.get("quad"):
        q = cal["quad"]
        print(f"\n  fit residual rms:  linear s1 {cal['fit']['rms_s1']:.4f} s3 {cal['fit']['rms_s3']:.4f}   "
              f"quadratic s1 {q['rms_s1']:.4f} s3 {q['rms_s3']:.4f}")
    print("\n  5-fold CV = fitted on 80 % of the states, scored on the other 20 %: the honest figure.")
    print("  Which branch main.py shows is a separate matter (see --branch / --pax-now).")


# ===========================================================================
#  Launch main.py with the corrected SOP
# ===========================================================================

def _cfg_mismatch(cal: dict) -> list:
    import config
    ref = (cal.get("fb_config") or {}).get("CH")
    out = []
    if not ref:
        return ["calibration file has no record of the fiberbench calibration it was fitted with"]
    for k, d in ref.items():
        c = config.CH.get(k)
        if c is None:
            out.append(f"channel {k} missing in config.py")
            continue
        for fld in ("v_max", "v_min", "v_dark_bg", "v_dark_tr"):
            a, b = float(d[fld]), float(getattr(c, fld))
            if abs(a - b) > 1e-6 * max(1.0, abs(a)):
                out.append(f"{k}.{fld}: config.py {b:g} vs fit {a:g}")
    s3 = (cal.get("fb_config") or {}).get("S3_SIGN")
    if s3 is not None and s3 != config.S3_SIGN:
        out.append(f"S3_SIGN: config.py {config.S3_SIGN} vs fit {s3}")
    return out


def run(args) -> None:
    cal_path = Path(args.cal)
    if not cal_path.exists():
        raise SystemExit(f"{cal_path.name} not found: run  python pax_match.py fit  first")
    cal = json.loads(cal_path.read_text(encoding="utf-8"))
    m = Mapper.from_json(cal["mapper"])
    if args.model == "quad":
        if not cal.get("quad"):
            raise SystemExit(f"{cal_path.name} has no quadratic model: run  python pax_match.py fit  again")
        m = QuadMapper.from_json(cal["quad"], m)
    corr = Corrector(m, args.branch, args.mode)
    if args.pax_now:
        try:
            v = [float(x) for x in args.pax_now.replace(";", ",").split(",")]
            assert len(v) == 3
            corr.seed(v)
        except Exception:
            raise SystemExit("--pax-now needs three numbers, e.g. --pax-now=0.31,-0.52,0.79 (PAX S1,S2,S3)")

    bad = _cfg_mismatch(cal)
    print("=" * 66)
    print(f"  pax_match: {'SOP in the PAX1000 frame' if args.mode == 'frame' else 'zero offsets only (fiberbench frame)'}")
    print(f"  calibration {cal_path.name}: {cal['source_steps']}  ({cal['n_states']} states)")
    print(f"  s1 offset {m.c1:+.4f}   s3 offset {m.c3:+.4f}   gains {cal['fit']['gain_s1']:.4f} / {cal['fit']['gain_s3']:.4f}")
    if args.mode == "frame":
        print(f"  model: {'quadratic' if args.model == 'quad' else 'linear'}")
        print(f"  branch: {args.branch}   (the sign of s2 is not measurable: 2 candidates, see docstring)")
        if args.branch in ("track", "nearest") and not args.pax_now:
            print(f"  '{args.branch}' starts on the '+' side: if the first reading does not match the PAX GUI, restart with")
            print("  --pax-now=S1,S2,S3 (the PAX's current normalised values) so it starts on the right side.")
    else:
        print("  NOTE: offset-only does NOT make the numbers equal the PAX GUI (fibre rotation remains).")
    if bad:
        print("  WARNING: config.py differs from the calibration the fit used -- the fit is then invalid:")
        for b in bad:
            print("     -", b)
    print("=" * 66)

    import cli
    import stokes as stokes_mod
    raw_stokes = stokes_mod.stokes

    def patched(readings):
        return corr(raw_stokes(readings))

    raw_report = cli.report

    def patched_report(r):
        raw_report(r)
        if "u1" in r:
            az, el = r["psi"], r["chi"]
            print("  --- pax_match: SOP in the PAX1000 frame (branch %s) ---" % r["branch"])
            print("   S1 = %+.4f   S2 = %+.4f   S3 = %+.4f      azimuth %+.2f deg   ellipticity %+.2f deg"
                  % (r["u1"], r["u2"], r["u3"], az, el))
            a = r["alt"]
            print("   mirror candidate (if S2 sign is wrong): %+.4f  %+.4f  %+.4f" % a)
            print("   raw fiberbench: s1 = %+.4f  s3 = %+.4f" % (r["raw_s1"], r["raw_s3"]))
        elif r.get("branch") == "offset":
            print("  --- pax_match: zero offsets removed (fiberbench frame; raw s1 %+.4f  s3 %+.4f) ---"
                  % (r["raw_s1"], r["raw_s3"]))

    import builtins

    def patched_input(prompt=""):
        """cli's ENTER prompt, plus two commands of ours:  f = flip the S2 side of the last reading,
        s = re-seed from the PAX's current S1,S2,S3.  Everything else goes to main.py unchanged."""
        if args.mode != "frame":
            return builtins.input(prompt)
        while True:
            ans = builtins.input(prompt)
            a = ans.strip().lower()
            if a == "f":
                res = corr.flip()
                if res is None:
                    print("  nothing to flip yet.")
                else:
                    patched_report(res)
                    print("  (flipped: the sphere and the log keep the first choice; the next readings follow "
                          "this side)")
                continue
            if a == "s":
                try:
                    v = [float(x) for x in builtins.input("   PAX S1,S2,S3 > ").replace(";", ",").split(",")]
                    assert len(v) == 3
                except (ValueError, AssertionError):
                    print("  need three numbers, e.g. 0.31,-0.52,0.79")
                    continue
                res = corr.reseed_current(v)
                if res is not None:
                    patched_report(res)
                continue
            return ans

    print("  extra commands at the ENTER prompt:  f = flip to the other S2 side,  s = re-seed from the PAX values")
    cli.input = patched_input                  # shadows the builtin inside cli only
    cli.stokes = patched                       # the loop, report(), log_row() and the GUI all use cli's result
    cli.report = patched_report
    cli.run()


# ===========================================================================
#  Self test
# ===========================================================================

def selftest() -> None:
    rng = np.random.default_rng(3)
    alpha = _unit([0.8, 0.6, 0.12]) * 1.02
    beta = _unit([0.42, -0.56, -0.72]) * 1.0
    m = Mapper(alpha, beta, -0.0187, 0.0077)
    worst = 0.0
    for _ in range(2000):
        u = _unit(rng.normal(size=3))
        s1, s3 = float(alpha @ u) + m.c1, float(beta @ u) + m.c3
        up, um, _ = m.candidates(s1, s3)
        worst = max(worst, min(angle_deg(up, u), angle_deg(um, u)))
        assert abs(np.linalg.norm(up) - 1) < 1e-9
    assert worst < 1e-6, worst
    # quadratic model: exact round trip on a synthetic second-order forward model
    qc = np.zeros((9, 2))
    qc[:3, 0], qc[:3, 1], qc[3] = alpha, beta, (m.c1, m.c3)
    qc[4:, 0] = (0.01, -0.02, 0.015, 0.0, 0.01)
    qc[4:, 1] = (-0.015, 0.01, 0.0, 0.02, -0.01)
    qm = QuadMapper(qc, m)
    qworst = 0.0
    for _ in range(60):
        u = _unit(rng.normal(size=3))
        s1, s3 = qm.forward(u)[0]
        up, um, _ = qm.candidates(float(s1), float(s3))
        qworst = max(qworst, min(angle_deg(up, u), angle_deg(um, u)))
    assert qworst < 0.5, f"quadratic inversion off by {qworst:.2f} deg"
    print(f"selftest: quadratic inversion worst {qworst:.3f} deg")
    c = Corrector(m, "track")                                  # smooth path: must stay on the true branch
    th = np.linspace(0, 6.0, 600)
    errs = []
    c.seed(_unit([1.0, 0.2, 0.3]))                             # start side, as --pax-now would give it
    for t in th:
        u = _unit([math.cos(t), math.sin(t) * 0.7 + 0.2, math.sin(2 * t) * 0.5 + 0.3])
        r = c({"s1": float(alpha @ u) + m.c1, "s3": float(beta @ u) + m.c3})
        errs.append(angle_deg((r["u1"], r["u2"], r["u3"]), u))
    print(f"selftest: exact inversion (worst {worst:.1e} deg); tracked smooth path worst {max(errs):.2f} deg, "
          f"{np.mean(np.array(errs) < 1e-4) * 100:.0f}% exact")
    assert max(errs) < 1.0, "track lost the branch"
    # 'nearest' + flip, on discrete readings: small steps keep the side, f switches to the mirror
    cn = Corrector(m, "nearest")
    u0 = _unit([0.6, 0.5, 0.4])
    cn.seed(u0)
    r0 = cn({"s1": float(alpha @ u0) + m.c1, "s3": float(beta @ u0) + m.c3})
    assert angle_deg((r0["u1"], r0["u2"], r0["u3"]), u0) < 1e-4
    fl = cn.flip()
    assert angle_deg((fl["u1"], fl["u2"], fl["u3"]), r0["alt"]) < 1e-6
    ck = Corrector(m, "nearest")
    ck.reseed_current(u0)                                        # no reading yet: must not fail
    print("selftest OK")


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--selftest", action="store_true")
    sub = ap.add_subparsers(dest="cmd")
    f = sub.add_parser("fit", help="fit the mapping from a comparison run")
    f.add_argument("steps", nargs="?", default=None, help="cmp_*_steps.csv (default: newest real run)")
    f.add_argument("--cal", default=str(CAL_FILE))
    k = sub.add_parser("check", help="reproduce the PAX on the calibration run's data")
    k.add_argument("steps", nargs="?", default=None)
    k.add_argument("--no-cv", action="store_true", help="skip the 5-fold cross-validation rows (faster)")
    k.add_argument("--cal", default=str(CAL_FILE))
    r = sub.add_parser("run", help="start main.py with the corrected SOP")
    r.add_argument("--branch", choices=["nearest", "track", "+", "-"], default="nearest",
                   help="which S2 side to show: nearest = candidate closest to the previous reading (default, "
                        "right for main.py's one-reading-per-ENTER use); track = velocity-following filter, only "
                        "for a continuous, closely spaced stream; + / - = fixed side")
    r.add_argument("--mode", choices=["frame", "offset"], default="frame")
    r.add_argument("--model", choices=["linear", "quad"], default="linear",
                   help="linear = straight-line model per component (default); quad = adds second-order terms "
                        "(lower error in cross-validation, slower per reading)")
    r.add_argument("--pax-now", default=None, metavar="S1,S2,S3",
                   help="PAX1000 normalised S1,S2,S3 at start-up; picks the starting branch (use with --pax-now=...)")
    r.add_argument("--cal", default=str(CAL_FILE))
    a = ap.parse_args(argv)

    if a.selftest:
        return selftest()
    if a.cmd == "fit":
        steps = Path(a.steps) if a.steps else newest_steps()
        if not steps.exists():
            raise SystemExit(f"not found: {steps}")
        cal = fit(steps)
        Path(a.cal).write_text(json.dumps(cal, indent=2), encoding="utf-8")
        m, ft = cal["mapper"], cal["fit"]
        print(f"fitted from {steps.name}  ({cal['n_states']} states)")
        print(f"  s1 offset c1 = {m['c1']:+.4f} +- {ft['c1_se']:.4f}    gain {ft['gain_s1']:.4f}    rms {ft['rms_s1']:.4f}")
        print(f"  s3 offset c3 = {m['c3']:+.4f} +- {ft['c3_se']:.4f}    gain {ft['gain_s3']:.4f}    rms {ft['rms_s3']:.4f}")
        print(f"  alpha = {np.round(m['alpha'], 4).tolist()}   beta = {np.round(m['beta'], 4).tolist()}")
        print(f"  angle(alpha, beta) = {ft['angle_alpha_beta_deg']:.2f} deg")
        print(f"  quadratic model residual rms: s1 {cal['quad']['rms_s1']:.4f}   s3 {cal['quad']['rms_s3']:.4f}   "
              f"(linear: {ft['rms_s1']:.4f} / {ft['rms_s3']:.4f})")
        print(f"saved {Path(a.cal).name}")
    elif a.cmd == "check":
        cal = json.loads(Path(a.cal).read_text(encoding="utf-8"))
        steps = Path(a.steps) if a.steps else RUNS / cal["source_steps"]
        check(steps, cal, cv=not a.no_cv)
    elif a.cmd == "run":
        run(a)
    else:
        ap.print_help()


if __name__ == "__main__":
    main()
