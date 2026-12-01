#!/usr/bin/env python3
"""
cmp_analyze.py -- does the fiberbench polarimeter agree with the PAX1000 up to a
fixed fibre-induced rotation?

    python cmp_analyze.py runs\\cmp_20261116_101500_steps.csv
    python cmp_analyze.py latest
    python cmp_analyze.py <run> --calib current        # re-score old data with today's config.py
    python cmp_analyze.py <hold_run> --fit-from runs\\cmp_<sweep>_summary.json

SWEEP RUNS
    The fiberbench measures s1 and s3 only.  For each of them the script fits

            s_fb(i) = c . u_pax(i)            (u_pax: unit Stokes vector from the PAX)

    and reports, for s1 (c = alpha) and for s3 (c = beta):

      gain      |c|               1.000 = the fiberbench is exactly normalised
      offset    c0  (separate fit with intercept)   0 = no zero error
      rms       residual of the physical model (gain/offset errors included)
      floor     what rms should be from measurement noise alone (A-B block difference
                for the fiberbench, scatter of the PAX scans)  -> rms/floor ~ 1 = noise-limited
      CV rms    5-fold cross-validated residual (guards against over-fitting)
      stability the fit repeated on 4 time blocks: if the "constant" rotation drifts the
                block estimates disagree (angle in degrees)
    plus: angle between alpha and beta (analyser-axis geometry), sphere coverage,
    anchor repeatability, per-detector normalised range, and the NAIVE test of the
    original idea (is s_fb - s_pax a constant?) next to the rotation model.

HOLD RUNS (MPC320 idle) give the noise floors and, with --fit-from, how fast the
"constant" relation drifts.

Outputs next to the steps file:  <stem>_summary.json  <stem>_report.md  <stem>_fit.png
and one appended row in pax_vs_fb_results.csv.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

import cmp_common as cm
from cmp_common import KEYS, config

R2D = 180.0 / math.pi

DEFAULT_THR = {
    "gain_tol": 0.03,        # | |c| - 1 |   (3 % scale error)
    "offset_tol": 0.02,      # |c0|          (0.02 in s1/s3 ~ 1.1 deg on the sphere)
    "rms_tol": 0.02,         # residual rms  (0.02 ~ 1.1 deg); half of it = "excellent"
    "stability_deg": 2.0,    # block-to-block movement of the fitted axis, BEYOND what noise explains
    "ortho_tol": 0.10,       # |cos(angle(alpha,beta))| = |a.b|; 0.10 ~ 5.7 deg off 90.  Not testable
                             # any other way: alpha and beta are free vectors in the fit
    "drop_frac": 0.10,       # fraction of recorded steps that may be unusable (clipped, DOP, errors)
    "range_frac": 0.05,      # fraction of steps a detector may sit outside its calibrated 0..1 range
    "min_eig": 0.10,         # coverage: 1/3 would be a perfectly uniform sphere
    "max_gap_deg": 50.0,
    "min_dop": 0.95,
}


# ===========================================================================
#  Loading
# ===========================================================================

def locate(arg: str) -> Path:
    p = Path(arg)
    if p.suffix == ".csv" and p.exists():
        return p
    if arg == "latest":
        files = sorted(cm.RUNS.glob("cmp_*_steps.csv"))
        if not files:
            raise SystemExit(f"no cmp_*_steps.csv in {cm.RUNS}")
        return files[-1]
    for cand in (cm.RUNS / f"cmp_{arg}_steps.csv", Path(arg) / "steps.csv"):
        if cand.exists():
            return cand
    raise SystemExit(f"cannot find a steps file for {arg!r}")


def stem_of(steps: Path) -> Path:
    return steps.with_name(steps.name[:-len("_steps.csv")])


def fb_from_volts(cols: Dict[str, np.ndarray], idx: np.ndarray) -> Dict[str, np.ndarray]:
    """Recompute the fiberbench numbers from the logged raw volts with the CURRENT
    state of config / calibration (so recalibrating later re-scores old data)."""
    from stokes import stokes
    keep, rows, noise = [], [], []
    for i in idx:
        VA = {k: cols[f"VA_{k}"][i] for k in KEYS}
        VB = {k: cols[f"VB_{k}"][i] for k in KEYS}
        VM = {k: 0.5 * (VA[k] + VB[k]) for k in KEYS}
        try:
            r, rA, rB = stokes(VM), stokes(VA), stokes(VB)
        except ValueError:
            continue
        keep.append(i)
        rows.append((r, rA, rB, VM))
        # Noise of this step's mean from the FRAME-to-frame scatter (Vsd), propagated through the
        # Stokes formulas by finite differences, one detector at a time.  Independent of the A/B estimate.
        nfr = max(1.0, float(cols["fb_frames"][i])) if "fb_frames" in cols else 1.0
        d1 = d3 = 0.0
        for k in KEYS:
            sig = float(cols[f"Vsd_{k}"][i]) / math.sqrt(nfr) if f"Vsd_{k}" in cols else 0.0
            if not sig > 0:
                continue
            Vp = dict(VM)
            Vp[k] += sig
            try:
                rp = stokes(Vp)
            except ValueError:
                continue
            d1 += (rp["s1"] - r["s1"]) ** 2
            d3 += (rp["s3"] - r["s3"]) ** 2
        noise.append((math.sqrt(d1), math.sqrt(d3)))
    out = {"idx": np.array(keep, dtype=int)}
    out["s1_sd"] = np.array([a for a, _ in noise])
    out["s3_sd"] = np.array([b for _, b in noise])
    out["s1"] = np.array([r["s1"] for r, *_ in rows])
    out["s3"] = np.array([r["s3"] for r, *_ in rows])
    out["S0"] = np.array([r["S0"] for r, *_ in rows])
    out["rho"] = np.array([r["rho"] for r, *_ in rows])
    out["sumA"] = np.array([r["sumA"] for r, *_ in rows])
    out["sumB"] = np.array([r["sumB"] for r, *_ in rows])
    out["s1A"] = np.array([a["s1"] for _, a, _, _ in rows])
    out["s1B"] = np.array([b["s1"] for _, _, b, _ in rows])
    out["s3A"] = np.array([a["s3"] for _, a, _, _ in rows])
    out["s3B"] = np.array([b["s3"] for _, _, b, _ in rows])
    out["n"] = {k: np.array([r["n"][k] for r, *_ in rows]) for k in KEYS}
    out["V"] = {k: np.array([vm[k] for *_, vm in rows]) for k in KEYS}
    return out


def load(steps: Path, calib: str):
    cols = cm.read_csv_columns(steps)
    meta_path = stem_of(steps).with_name(stem_of(steps).name + "_meta.json")
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}
    if meta.get("fb_config"):
        if calib == "acquisition":
            cm.apply_fb_config(meta["fb_config"])
        else:                                    # current config.py, but keep the session zero offsets
            import calibration
            calibration.set_session_offsets({int(k): v for k, v in
                                             meta["fb_config"].get("session_offsets", {}).items()})
    ok = np.nan_to_num(cols["ok"], nan=0.0) == 1
    fin = np.isfinite(cols["pax_s1"]) & np.isfinite(cols["pax_s2"]) & np.isfinite(cols["pax_s3"])
    for k in KEYS:
        fin &= np.isfinite(cols[f"VA_{k}"]) & np.isfinite(cols[f"VB_{k}"])
    idx = np.where(ok & fin)[0]
    return cols, meta, idx


# ===========================================================================
#  Sweep analysis
# ===========================================================================

def _kfold_rms(U, y, k=5) -> float:
    n = len(y)
    perm = np.random.default_rng(0).permutation(n)
    err = np.empty(n)
    for f in range(k):
        te = perm[f::k]
        tr = np.setdiff1d(perm, te)
        c = cm.fit_axis(U[tr], y[tr])["coef"]
        err[te] = y[te] - U[te] @ c
    return float(math.sqrt(np.mean(err ** 2)))


def _axis_sigma_deg(fit) -> float:
    """1-sigma angular uncertainty (deg) of a fitted axis direction, from the OLS covariance:
    only the part of the coefficient error perpendicular to the axis rotates it."""
    c = fit["coef"]
    g = np.linalg.norm(c)
    P = np.eye(3) - np.outer(c, c) / (g * g)
    return float(math.sqrt(max(0.0, np.trace(P @ fit["cov_coef"] @ P))) / g * R2D)


def _axis_metrics(name: str, U, y, yA, yB, y_sd, t_min, sop_std_deg, n_pax, phase) -> Dict[str, object]:
    f0 = cm.fit_axis(U, y, False)
    f1 = cm.fit_axis(U, y, True)
    c = f0["coef"]
    chat = c / np.linalg.norm(c)
    res_unit = y - U @ chat
    # ---- noise floor.  Fiberbench: the larger of (a) block A vs block B (includes any in-step drift)
    # and (b) the frame-to-frame scatter; either alone can collapse toward 0 (quantised VAVG, or
    # identical blocks).  PAX: scan scatter projected on the axis.
    fb_floor_ab = float(math.sqrt(np.mean((yA - yB) ** 2)) / 2.0)
    fb_floor_fr = float(math.sqrt(np.mean(np.square(y_sd))))
    fb_floor = max(fb_floor_ab, fb_floor_fr)
    tang = np.sqrt(np.clip(1.0 - (U @ chat) ** 2, 0.0, 1.0))
    pax_floor = np.radians(sop_std_deg) / np.sqrt(np.maximum(n_pax, 1)) / math.sqrt(2.0) * tang
    floor = float(math.sqrt(fb_floor ** 2 + float(np.mean(pax_floor ** 2))))
    rms = f0["rms"]
    # ---- stability: refit on time blocks
    order = np.argsort(t_min)
    K = min(4, len(y) // 20)
    # Blocks are fitted with gain AND offset free: a plain linear error (zero offset) is the same in every
    # block and would otherwise masquerade as drift, because blocks sample the sphere differently.
    blocks, coefs, sigs = [], [], []
    if K >= 2:
        for part in np.array_split(order, K):
            fb = cm.fit_axis(U[part], y[part], intercept=True)
            coefs.append(fb["coef"])
            sigs.append(_axis_sigma_deg(fb))
            blocks.append({"n": int(len(part)), "gain": fb["gain"], "sigma_deg": sigs[-1],
                           "angle_to_all_deg": cm.angle_deg(fb["coef"], c)})
    # Largest disagreement between ANY two time blocks = how far the "constant" actually moved.
    # `spread` is the raw number; `spread_excess` subtracts 3 sigma of the fit noise of that pair,
    # so a noisy bench is not mistaken for a drifting one.  The verdict uses spread_excess.
    pairs = [(cm.angle_deg(coefs[i], coefs[j]), math.hypot(sigs[i], sigs[j]))
             for i in range(len(coefs)) for j in range(i + 1, len(coefs))]
    spread = max((a for a, _ in pairs), default=math.nan)
    spread_excess = max((max(0.0, a - 3.0 * s) for a, s in pairs), default=math.nan)
    # ---- residual trend with time
    slope = (np.polyfit(t_min, f0["resid"], 1)[0] if len(y) > 5 and np.ptp(t_min) > 0 else 0.0)
    anch = phase == "anchor"
    return {
        "axis": name, "coef": c, "gain": f0["gain"], "gain_se": f0["gain_se"],
        "offset": f1["c0"], "offset_se": f1["c0_se"], "gain_with_offset": f1["gain"],
        "rms": rms, "rms_deg": rms * R2D, "max_abs_resid": float(np.max(np.abs(f0["resid"]))),
        "rms_unit_gain": float(math.sqrt(np.mean(res_unit ** 2))),
        "rms_with_offset": f1["rms"], "cv_rms": _kfold_rms(U, y),
        "floor": floor, "floor_fb": fb_floor, "floor_fb_blocks": fb_floor_ab, "floor_fb_frames": fb_floor_fr,
        "floor_pax": float(math.sqrt(np.mean(pax_floor ** 2))),
        "rms_over_floor": rms / floor if floor > 0 else math.nan,
        "excess_rms": float(math.sqrt(max(0.0, rms ** 2 - floor ** 2))),
        "blocks": blocks, "block_spread_deg": spread, "block_spread_excess_deg": spread_excess,
        "resid_slope_per_min": float(slope), "resid_slope_deg_per_min": float(slope * R2D),
        "anchor_resid_rms": float(math.sqrt(np.mean(f0["resid"][anch] ** 2))) if anch.any() else math.nan,
        "_resid": f0["resid"], "_pred_unit": U @ chat,
    }


def analyze_sweep(cols, meta, idx, thr) -> Dict[str, object]:
    fb = fb_from_volts(cols, idx)
    idx = fb["idx"]
    U = cm.unit_rows(np.c_[cols["pax_s1"][idx], cols["pax_s2"][idx], cols["pax_s3"][idx]])
    t_min = cols["t_s"][idx] / 60.0
    phase = np.array([str(p) for p in cols["phase"][idx]])
    sop_std = cols["pax_sop_std_deg"][idx]
    npax = cols["pax_n"][idx]
    n = len(idx)

    # ---- how much of what was recorded is NOT in this analysis (silent exclusion would flatter the result)
    n_rows = len(cols["step"])
    lost = np.setdiff1d(np.arange(n_rows), idx)
    reasons: Dict[str, int] = {}
    for i in lost:
        note = str(cols["note"][i]) if "note" in cols else ""
        key = ("clipped detector" if note.startswith("CLIPPED") else "low PAX DOP" if "DOP" in note
               else "read/move error" if note.startswith("FAILED") else "stokes error" if "stokes" in note
               else "other")
        reasons[key] = reasons.get(key, 0) + 1
    rows_info = {"recorded": n_rows, "used": n, "dropped": int(n_rows - n),
                 "dropped_frac": (n_rows - n) / n_rows if n_rows else 0.0, "reasons": reasons}

    A = {"s1": _axis_metrics("s1", U, fb["s1"], fb["s1A"], fb["s1B"], fb["s1_sd"], t_min, sop_std, npax, phase),
         "s3": _axis_metrics("s3", U, fb["s3"], fb["s3A"], fb["s3B"], fb["s3_sd"], t_min, sop_std, npax, phase)}
    alpha, beta = A["s1"]["coef"], A["s3"]["coef"]
    ab_cos = float(np.dot(alpha, beta) / (np.linalg.norm(alpha) * np.linalg.norm(beta)))
    ab_angle = cm.angle_deg(alpha, beta)

    # ---- implied |s2|: informational cross-check of the axis main.py reports as y_max
    s2info = {"available": False}
    if abs(ab_cos) < 0.35:
        ah, bh = alpha / np.linalg.norm(alpha), beta / np.linalg.norm(beta)
        gam = np.cross(ah, bh)
        gam /= np.linalg.norm(gam)
        pred = np.abs(U @ gam)
        meas = np.sqrt(np.clip(1.0 - fb["s1"] ** 2 - fb["s3"] ** 2, 0.0, None))
        s2info = {"available": True, "rms": float(math.sqrt(np.mean((pred - meas) ** 2))),
                  "corr": float(np.corrcoef(pred, meas)[0, 1]) if n > 2 else math.nan}

    # ---- the original idea: is s_fb - s_pax a constant?
    d1, d3 = fb["s1"] - U[:, 0], fb["s3"] - U[:, 2]
    chi_fb = 0.5 * np.degrees(np.arcsin(np.clip(fb["s3"], -1, 1)))
    naive = {"s1_diff_mean": float(d1.mean()), "s1_diff_std": float(d1.std(ddof=1)),
             "s3_diff_mean": float(d3.mean()), "s3_diff_std": float(d3.std(ddof=1)),
             "ellipticity_diff_mean_deg": float((chi_fb - cols["pax_el_deg"][idx]).mean()),
             "ellipticity_diff_std_deg": float((chi_fb - cols["pax_el_deg"][idx]).std(ddof=1))}

    # ---- invariants that must not depend on the SOP: powers and arm sums
    inv = {}
    for name, y in (("sumA", fb["sumA"]), ("sumB", fb["sumB"]), ("S0", fb["S0"])):
        f = cm.fit_axis(U, y, intercept=True)
        var = float(np.var(y))
        inv[name] = {"mean": float(y.mean()), "cv_pct": float(100 * y.std(ddof=1) / y.mean()),
                     "sop_dependent_r2": float(1 - f["rms"] ** 2 / var) if var > 0 else 0.0}
    p_lin = 10 ** (cols["pax_power_dbm"][idx] / 10.0)
    inv["pax_power"] = {"mean_dbm": float(np.mean(cols["pax_power_dbm"][idx])),
                        "cv_pct": float(100 * p_lin.std(ddof=1) / p_lin.mean()),
                        "corr_with_fb_S0": float(np.corrcoef(p_lin, fb["S0"])[0, 1]) if n > 2 else math.nan}
    dop = {"mean": float(np.mean(cols["pax_dop"][idx])), "min": float(np.min(cols["pax_dop"][idx]))}

    # ---- per-detector normalised range (did the sweep fit inside the calibration?)
    nrange = {k: {"min": float(fb["n"][k].min()), "max": float(fb["n"][k].max()),
                  "frac_outside": float(np.mean((fb["n"][k] < -0.02) | (fb["n"][k] > 1.02)))}
              for k in KEYS}

    # ---- anchors: repeatability of one fixed paddle state
    am = phase == "anchor"
    anchors = {"n": int(am.sum())}
    if am.sum() >= 3:
        m = U[am].mean(axis=0)
        ang = [cm.angle_deg(u, m) for u in U[am]]
        anchors.update({"pax_std_deg": float(math.sqrt(np.mean(np.square(ang)))),
                        "fb_s1_std": float(fb["s1"][am].std(ddof=1)),
                        "fb_s3_std": float(fb["s3"][am].std(ddof=1))})

    cov = cm.coverage(U)
    res = {"rows": rows_info, "n_used": n, "n_sweep": int((phase == "sweep").sum()), "n_anchor": int(am.sum()),
           "duration_min": float(np.ptp(t_min)), "axes": A, "alpha": alpha, "beta": beta,
           "ab_angle_deg": ab_angle, "ab_cos": ab_cos,
           "rho_max_measured": float(fb["rho"].max()),
           "rho_max_predicted": math.sqrt(1.0 + abs(ab_cos)),
           "s2_check": s2info, "naive": naive, "invariants": inv, "dop": dop,
           "n_range": nrange, "anchors": anchors, "coverage": cov,
           "_data": {"U": U, "t_min": t_min, "phase": phase, "fb": fb, "idx": idx}}
    res["checks"], res["verdict"] = judge(res, thr)
    return res


# ===========================================================================
#  Verdict
# ===========================================================================

def _grade(value: float, ok: float, warn: float) -> str:
    return "PASS" if value <= ok else ("WARN" if value <= warn else "FAIL")


def judge(res, thr):
    checks = []

    def add(name, value, limit, status, note=""):
        checks.append({"name": name, "value": value, "limit": limit, "status": status, "note": note})

    for ax, sym in (("s1", "alpha"), ("s3", "beta")):
        a = res["axes"][ax]
        add(f"{ax}: gain |{sym}|", f"{a['gain']:.4f} +- {a['gain_se']:.4f}",
            f"1 +- {thr['gain_tol']}", _grade(abs(a["gain"] - 1), thr["gain_tol"], 2 * thr["gain_tol"]))
        add(f"{ax}: zero offset", f"{a['offset']:+.4f} +- {a['offset_se']:.4f}",
            f"|c0| <= {thr['offset_tol']}", _grade(abs(a["offset"]), thr["offset_tol"], 2 * thr["offset_tol"]))
        rms_status = "PASS" if a["rms"] <= thr["rms_tol"] else _grade(a["rms"], thr["rms_tol"], 2 * thr["rms_tol"])
        add(f"{ax}: residual rms", f"{a['rms']:.4f} ({a['rms_deg']:.2f} deg), floor {a['floor']:.4f}",
            f"<= {thr['rms_tol']}", rms_status)
        if not math.isnan(a["block_spread_excess_deg"]):
            add(f"{ax}: stability (time blocks)",
                f"axis moved {a['block_spread_deg']:.2f} deg, {a['block_spread_excess_deg']:.2f} beyond noise",
                f"excess <= {thr['stability_deg']} deg",
                _grade(a["block_spread_excess_deg"], thr["stability_deg"], 2 * thr["stability_deg"]))
    ab = abs(res["ab_cos"])
    add("analyser axes orthogonal",
        f"angle(alpha,beta) = {res['ab_angle_deg']:.1f} deg, a.b = {res['ab_cos']:+.3f}",
        f"|a.b| <= {thr['ortho_tol']}", "PASS" if ab <= thr["ortho_tol"] else "WARN",
        "s3 picks up s1 content and the orthogonality assumed by stokes.py is violated by this much; "
        "compare with linear_input.py's a.b")
    rw = res["rows"]
    add("usable steps", f"{rw['used']} of {rw['recorded']}"
        + (f" (dropped: {', '.join(f'{v} {k}' for k, v in rw['reasons'].items())})" if rw["dropped"] else ""),
        f"dropped <= {100 * thr['drop_frac']:.0f} %",
        "PASS" if rw["dropped_frac"] <= thr["drop_frac"] else "WARN",
        "dropping clipped/failed steps can make the data look cleaner than the instrument is")
    worst = max(res["n_range"].items(), key=lambda kv: kv[1]["frac_outside"])
    add("detectors inside calibrated range",
        f"worst {worst[0]}: {100 * worst[1]['frac_outside']:.0f} % of steps outside n = -0.02..1.02",
        f"<= {100 * thr['range_frac']:.0f} %", "PASS" if worst[1]["frac_outside"] <= thr["range_frac"] else "WARN",
        "the stored v_max/v_min do not cover the signal")
    c = res["coverage"]
    add("sphere coverage", f"min eig {c['min_eig']:.3f}, biggest gap {c['max_gap_deg']:.0f} deg",
        f"eig >= {thr['min_eig']}, gap <= {thr['max_gap_deg']} deg",
        "PASS" if c["min_eig"] >= thr["min_eig"] and c["max_gap_deg"] <= thr["max_gap_deg"] else "WARN",
        "fit is poorly conditioned: use more --steps" if c["min_eig"] < thr["min_eig"] else "")
    add("PAX DOP", f"mean {res['dop']['mean']:.3f}, min {res['dop']['min']:.3f}",
        f">= {thr['min_dop']}", "PASS" if res["dop"]["mean"] >= thr["min_dop"] else "WARN",
        "light not fully polarised: the rotation model needs DOP ~ 1")
    verdict = ("FAIL" if any(k["status"] == "FAIL" for k in checks)
               else "MARGINAL" if any(k["status"] == "WARN" for k in checks) else "PASS")
    return checks, verdict


def hints(res, thr) -> List[str]:
    """Plain-language diagnosis.  The key question per axis: after allowing a FREE gain and
    offset, is the residual gone (a LINEAR error) or does curvature remain (NON-LINEAR)?"""
    out = []
    A = res["axes"]
    linear, nonlinear, at_floor = [], [], []
    for ax, a in A.items():
        scale_off = abs(a["gain"] - 1) > thr["gain_tol"] or abs(a["offset"]) > thr["offset_tol"]
        rms_bad = a["rms"] > thr["rms_tol"]
        if not (scale_off or rms_bad):
            continue
        if not scale_off and a["rms"] <= 1.5 * a["floor"]:      # fails only because the limit is tiny
            at_floor.append(a)
            continue
        if a["rms_with_offset"] <= max(2.5 * a["floor"], 0.15 * a["rms"]):
            linear.append(a)
        else:
            nonlinear.append(a)
    if at_floor:
        out.append("The residual of " + ", ".join(a["axis"] for a in at_floor) + " is already at the "
                   f"measurement noise floor (rms {at_floor[0]['rms']:.4f} vs floor {at_floor[0]['floor']:.4f}) "
                   f"but exceeds --rms-tol {thr['rms_tol']}: the tolerance is finer than this setup can "
                   "resolve. Average more (--n-pax, --n-fb) or relax the tolerance.")
    if linear:
        d = "; ".join(f"{a['axis']}: gain {a['gain']:.3f}, offset {a['offset']:+.3f}, rms {a['rms']:.4f} -> "
                      f"{a['rms_with_offset']:.4f} with gain+offset free" for a in linear)
        out.append(f"LINEAR error ({d}). A ZERO OFFSET on one detector has a fingerprint: gain = 1 - "
                   "offset. Redo the session dark scan with the beam blocked and check stray light / "
                   "the stored v_dark. An offset near 0 with only a low gain means reduced contrast: "
                   "DOP < 1 at the fiberbench, or stored v_max/v_min that do not span the real range.")
    if nonlinear:
        d = "; ".join(f"{a['axis']}: rms {a['rms']:.4f}, still {a['rms_with_offset']:.4f} with gain+offset "
                      "free" for a in nonlinear)
        out.append(f"NON-LINEAR distortion ({d}). Typical causes: inconsistent v_max/v_min between the two "
                   "detectors of an arm (see the normalised-range table; re-run cal_mpc320.py), PBS "
                   "leakage or a QWP retardance error at this wavelength, polarisation-dependent loss in "
                   "the splitter/connectors (0.1 dB ~ up to 0.7 deg), or a wrong detector-to-port mapping.")
    if any(not math.isnan(a["block_spread_excess_deg"]) and a["block_spread_excess_deg"] > thr["stability_deg"]
           for a in A.values()):
        out.append("NOT CONSTANT: the fitted axis moves with time, i.e. the fibre rotation between the "
                   "instruments drifted during the run (fibre/temperature/handling after the splitter). "
                   "Tape the fibres down and repeat; run --mode hold and use --fit-from to measure the drift.")
    if abs(res["ab_cos"]) > thr["ortho_tol"]:
        out.append(f"ANALYSER AXES NOT ORTHOGONAL (angle {res['ab_angle_deg']:.1f} deg, a.b = "
                   f"{res['ab_cos']:+.3f}): this is a property of the optics, invisible to the residual. "
                   "Likely a QWP retardance/orientation error at this wavelength or a PBS axis rotation; "
                   "s3 then contains s1 content. Compare with linear_input.py's a.b.")
    if res["rows"]["dropped_frac"] > thr["drop_frac"]:
        out.append(f"{res['rows']['dropped']} of {res['rows']['recorded']} steps were unusable "
                   f"({res['rows']['reasons']}): the result describes only the steps that survived. "
                   "Clipped detectors mean a wrong vertical scale; check the notes column of the steps file.")
    if res["coverage"]["min_eig"] < thr["min_eig"]:
        out.append("The sweep did not cover the sphere well; increase --steps.")
    if not out and res["verdict"] == "PASS":
        out.append("Fiberbench s1 and s3 are linear in the PAX Stokes vector with unit gain and no offset "
                   "to within the stated tolerance: the 'constant rotation' model holds.")
    return out


# ===========================================================================
#  Hold analysis
# ===========================================================================

def analyze_hold(cols, meta, idx, fit_json: Optional[Path]) -> Dict[str, object]:
    fb = fb_from_volts(cols, idx)
    idx = fb["idx"]
    U = cm.unit_rows(np.c_[cols["pax_s1"][idx], cols["pax_s2"][idx], cols["pax_s3"][idx]])
    t = cols["t_s"][idx] / 60.0
    n = len(idx)
    m = cm.unit_rows(U.mean(axis=0, keepdims=True))[0]
    ang = np.array([cm.angle_deg(u, m) for u in U])
    first = cm.unit_rows(U[: max(3, n // 10)].mean(axis=0, keepdims=True))[0]
    away = np.array([cm.angle_deg(u, first) for u in U])
    dur = float(np.ptp(t)) or 1e-9
    res = {"n_used": n, "duration_min": dur,
           "pax": {"sop_rms_deg": float(math.sqrt(np.mean(ang ** 2))),
                   "drift_deg_per_min": float(np.polyfit(t, away, 1)[0]),
                   "in_step_scatter_deg": float(np.mean(cols["pax_sop_std_deg"][idx]))},
           "fb": {"s1_std": float(fb["s1"].std(ddof=1)), "s3_std": float(fb["s3"].std(ddof=1)),
                  "s1_drift_per_min": float(np.polyfit(t, fb["s1"], 1)[0]),
                  "s3_drift_per_min": float(np.polyfit(t, fb["s3"], 1)[0]),
                  "block_noise_s1": float(np.std(fb["s1A"] - fb["s1B"]) / 2),
                  "block_noise_s3": float(np.std(fb["s3A"] - fb["s3B"]) / 2)}}
    if fit_json and Path(fit_json).exists():
        fit = json.loads(Path(fit_json).read_text(encoding="utf-8"))["fit"]
        out = {}
        for ax, key in (("s1", "alpha"), ("s3", "beta")):
            r = fb[ax] - U @ np.array(fit[key])
            r0 = r - r[: max(3, n // 10)].mean()                 # change relative to the start
            sl = float(np.polyfit(t, r0, 1)[0])
            out[ax] = {"resid_std": float(r.std(ddof=1)), "relative_drift_per_min": sl,
                       "relative_drift_deg_per_min": sl * R2D,
                       "projected_over_10_min_deg": sl * R2D * 10}
        res["relation_drift"] = out
    return res


# ===========================================================================
#  Reports
# ===========================================================================

def sweep_report(res, meta, thr, calib, steps: Path) -> List[str]:
    A, L = res["axes"], []
    p = L.append
    p(f"# PAX1000 vs fiberbench -- {steps.name}")
    p("")
    p(f"**Verdict: {res['verdict']}**   (calibration used: {calib}; "
      f"{res['n_used']} usable states = {res['n_sweep']} sweep + {res['n_anchor']} anchors, "
      f"{res['duration_min']:.1f} min, wavelength {meta.get('wavelength_nm', '?')} nm"
      f"{', SIMULATED' if meta.get('simulated') else ''})")
    p("")
    p("## Checks")
    p("")
    p("| check | value | limit | |")
    p("|---|---|---|---|")
    for c in res["checks"]:
        p(f"| {c['name']} | {c['value']} | {c['limit']} | {c['status']} |")
    p("")
    p("## Fitted analyser axes in the PAX frame  (s1_fb = alpha.u, s3_fb = beta.u)")
    p("")
    p(f"- alpha = ({A['s1']['coef'][0]:+.4f}, {A['s1']['coef'][1]:+.4f}, {A['s1']['coef'][2]:+.4f}),  "
      f"|alpha| = {A['s1']['gain']:.4f}")
    p(f"- beta  = ({A['s3']['coef'][0]:+.4f}, {A['s3']['coef'][1]:+.4f}, {A['s3']['coef'][2]:+.4f}),  "
      f"|beta| = {A['s3']['gain']:.4f}")
    p(f"- angle(alpha, beta) = {res['ab_angle_deg']:.2f} deg (ideal 90; a.b = {res['ab_cos']:+.4f}). "
      "Rotation-invariant, so comparable with linear_input.py's a.b.")
    p(f"- max rho (= sqrt(s1^2+s3^2)) seen {res['rho_max_measured']:.3f}; predicted by a.b: "
      f"{res['rho_max_predicted']:.3f}")
    p("")
    p("## Noise floor vs residual")
    p("")
    p("| axis | rms | floor (total) | fiberbench part (A/B blocks, frames) | PAX part | rms/floor | excess rms | rms if gain forced to 1 | rms with gain+offset free |")
    p("|---|---|---|---|---|---|---|---|---|")
    for ax in ("s1", "s3"):
        a = A[ax]
        p(f"| {ax} | {a['rms']:.4f} | {a['floor']:.4f} | {a['floor_fb_blocks']:.4f} / {a['floor_fb_frames']:.4f} "
          f"| {a['floor_pax']:.4f} | "
          f"{a['rms_over_floor']:.1f} | {a['excess_rms']:.4f} | {a['rms_unit_gain']:.4f} | "
          f"{a['rms_with_offset']:.4f} |")
    p("")
    p("rms/floor near 1 means the residual is measurement noise. 1 Stokes unit of s1/s3 ~ 57 deg on the "
      "sphere, so 0.01 ~ 0.57 deg. The floor does NOT include the PAX1000's own accuracy "
      "(order 0.25 deg per the datasheet; verify the figure for your unit) or splitter PDL.")
    p("")
    p("## The original idea: is s_fb - s_pax a constant?")
    p("")
    nv = res["naive"]
    p(f"- s1_fb - s1_pax : mean {nv['s1_diff_mean']:+.3f}, std {nv['s1_diff_std']:.3f}  "
      f"(rotation-model rms {A['s1']['rms']:.4f})")
    p(f"- s3_fb - s3_pax : mean {nv['s3_diff_mean']:+.3f}, std {nv['s3_diff_std']:.3f}  "
      f"(rotation-model rms {A['s3']['rms']:.4f})")
    p(f"- ellipticity_fb - ellipticity_pax : mean {nv['ellipticity_diff_mean_deg']:+.2f} deg, "
      f"std {nv['ellipticity_diff_std_deg']:.2f} deg")
    p("")
    p("If those stds are much larger than the noise floor, a constant additive offset is NOT the right "
      "description (the relation is a rotation); the rotation-model rms is the number to judge by.")
    p("")
    p("## Instrument sanity (should not depend on the SOP)")
    p("")
    iv = res["invariants"]
    for k in ("sumA", "sumB", "S0"):
        p(f"- fiberbench {k}: mean {iv[k]['mean']:.4f}, CV {iv[k]['cv_pct']:.2f} %, "
          f"SOP-dependent part R^2 = {iv[k]['sop_dependent_r2']:.2f}")
    p(f"- PAX power: mean {iv['pax_power']['mean_dbm']:.2f} dBm, CV {iv['pax_power']['cv_pct']:.2f} %; "
      f"correlation with fiberbench S0: {iv['pax_power']['corr_with_fb_S0']:+.2f}")
    p("")
    p("Per-detector normalised range n = (V-Vmin)/(Vmax-Vmin) over the sweep "
      "(should sit inside 0..1; outside means the stored calibration does not cover the signal):")
    p("")
    p("| detector | n min | n max | fraction outside -0.02..1.02 |")
    p("|---|---|---|---|")
    for k in KEYS:
        r = res["n_range"][k]
        p(f"| {k} ({config.CH[k].name}) | {r['min']:+.3f} | {r['max']:.3f} | {100 * r['frac_outside']:.0f} % |")
    p("")
    an = res["anchors"]
    if an.get("pax_std_deg") is not None:
        p(f"## Anchors ({an['n']} visits of one paddle state)")
        p("")
        p(f"- PAX SOP scatter {an['pax_std_deg']:.2f} deg (MPC320 repeatability + pre-splitter drift); "
          f"fiberbench s1 std {an['fb_s1_std']:.4f}, s3 std {an['fb_s3_std']:.4f}; fit residual at anchors: "
          f"s1 {A['s1']['anchor_resid_rms']:.4f}, s3 {A['s3']['anchor_resid_rms']:.4f}")
        p("")
    p("## Stability of the fitted axis (time blocks, each fitted with gain+offset free)")
    p("")
    for ax in ("s1", "s3"):
        b = A[ax]["blocks"]
        if b:
            p(f"- {ax}: axis moved up to {A[ax]['block_spread_deg']:.2f} deg between blocks; "
              f"{A[ax]['block_spread_excess_deg']:.2f} deg beyond 3 sigma of the fit noise "
              f"(per-block sigma " + ", ".join(f"{x['sigma_deg']:.2f}" for x in b) + " deg); "
              f"residual trend {A[ax]['resid_slope_deg_per_min']:+.3f} deg/min")
    if res["s2_check"]["available"]:
        p("")
        p(f"- informational: |s2| predicted from the PAX vs the y_max main.py derives: rms "
          f"{res['s2_check']['rms']:.3f}, correlation {res['s2_check']['corr']:+.3f}")
    p("")
    p("## Reading the result")
    p("")
    for h in hints(res, thr):
        p(f"- {h}")
    p("")
    p("Limits of this test: it cannot detect a global handedness flip (sign of s3 or of s1) between the "
      "instruments, because the unknown fibre rotation absorbs it; use validate.py with a known "
      "circular state for that. It validates the fiberbench against the PAX1000, which is itself a "
      "calibrated instrument with its own accuracy, not ground truth.")
    return L


def hold_report(res, steps: Path) -> List[str]:
    L, p = [], None
    L.append(f"# Hold run -- {steps.name}")
    L.append("")
    L.append(f"{res['n_used']} states over {res['duration_min']:.1f} min, MPC320 not moved.")
    L.append("")
    px, fb = res["pax"], res["fb"]
    L.append(f"- PAX SOP: rms scatter {px['sop_rms_deg']:.3f} deg, drift {px['drift_deg_per_min']:+.3f} deg/min, "
             f"in-step scan scatter {px['in_step_scatter_deg']:.3f} deg")
    L.append(f"- fiberbench: s1 std {fb['s1_std']:.4f}, s3 std {fb['s3_std']:.4f}; "
             f"drift s1 {fb['s1_drift_per_min']:+.5f}/min, s3 {fb['s3_drift_per_min']:+.5f}/min; "
             f"block-to-block noise s1 {fb['block_noise_s1']:.4f}, s3 {fb['block_noise_s3']:.4f}")
    if "relation_drift" in res:
        L.append("")
        L.append("Drift of the PAX-to-fiberbench relation (fit taken from the sweep):")
        for ax, v in res["relation_drift"].items():
            L.append(f"- {ax}: residual std {v['resid_std']:.4f}, relative drift {v['relative_drift_deg_per_min']:+.3f} "
                     f"deg/min -> {v['projected_over_10_min_deg']:+.2f} deg over 10 min")
        L.append("")
        L.append("This is how 'constant' the offset really is: a sweep of T minutes cannot agree better "
                 "than about drift x T / 2.")
    return L


# ===========================================================================
#  Plots
# ===========================================================================

def make_plots(res, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    D = res["_data"]
    A = res["axes"]
    U, t, phase, fb = D["U"], D["t_min"], D["phase"], D["fb"]
    anch = phase == "anchor"
    fig = plt.figure(figsize=(16, 9))
    for j, (ax_name, y, col) in enumerate((("s1", fb["s1"], "tab:blue"), ("s3", fb["s3"], "tab:orange"))):
        ax = fig.add_subplot(2, 3, j + 1)
        x = A[ax_name]["_pred_unit"]
        ax.scatter(x[~anch], y[~anch], s=12, c=col, alpha=0.7, label="sweep")
        ax.scatter(x[anch], y[anch], s=40, c="k", marker="x", label="anchor")
        ax.plot([-1.05, 1.05], [-1.05, 1.05], "k--", lw=0.8)
        ax.set_xlabel(f"rotation-model prediction of {ax_name} (unit axis . u_PAX)")
        ax.set_ylabel(f"measured {ax_name} (fiberbench)")
        ax.set_title(f"{ax_name}: gain {A[ax_name]['gain']:.3f}, offset {A[ax_name]['offset']:+.3f}, "
                     f"rms {A[ax_name]['rms']:.4f} ({A[ax_name]['rms_deg']:.2f} deg)")
        ax.set_aspect("equal")
        ax.legend(loc="upper left", fontsize=8)
        ax.grid(alpha=0.3)
    ax = fig.add_subplot(2, 3, 3)
    for name, col in (("s1", "tab:blue"), ("s3", "tab:orange")):
        r = A[name]["_resid"]
        ax.plot(t, r, ".", c=col, label=f"{name} residual")
        ax.plot(t[anch], r[anch], "kx")
        ax.axhspan(-A[name]["floor"], A[name]["floor"], color=col, alpha=0.08)
    ax.axhline(0, c="k", lw=0.6)
    ax.set_xlabel("time (min)")
    ax.set_ylabel("residual (Stokes units)")
    ax.set_title("residual vs time  (x = anchors, band = noise floor)")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    ax = fig.add_subplot(2, 3, 4)
    for name, col in (("s1", "tab:blue"), ("s3", "tab:orange")):
        ax.plot(A[name]["_pred_unit"], A[name]["_resid"], ".", c=col, label=name)
    ax.axhline(0, c="k", lw=0.6)
    ax.set_xlabel("predicted value")
    ax.set_ylabel("residual")
    ax.set_title("residual vs predicted (curvature = non-linearity)")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    ax = fig.add_subplot(2, 3, 5, projection="3d")
    uu, vv = np.mgrid[0:2 * np.pi:30j, 0:np.pi:15j]
    ax.plot_wireframe(np.cos(uu) * np.sin(vv), np.sin(uu) * np.sin(vv), np.cos(vv), color="0.85", lw=0.3)
    ax.scatter(U[~anch, 0], U[~anch, 1], U[~anch, 2], s=8, c="tab:green")
    ax.scatter(U[anch, 0], U[anch, 1], U[anch, 2], s=30, c="k", marker="x")
    ax.set_xlabel("s1")
    ax.set_ylabel("s2")
    ax.set_zlabel("s3")
    ax.set_title(f"PAX SOPs visited (biggest gap {res['coverage']['max_gap_deg']:.0f} deg)")
    ax = fig.add_subplot(2, 3, 6)
    nv = res["naive"]
    ax.plot(t, fb["s1"] - U[:, 0], ".", c="tab:blue", label=f"s1_fb - s1_pax (std {nv['s1_diff_std']:.3f})")
    ax.plot(t, fb["s3"] - U[:, 2], ".", c="tab:orange", label=f"s3_fb - s3_pax (std {nv['s3_diff_std']:.3f})")
    ax.set_xlabel("time (min)")
    ax.set_ylabel("difference")
    ax.set_title("'constant offset' hypothesis: flat lines would support it")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.suptitle(f"PAX1000 vs fiberbench   verdict: {res['verdict']}", fontsize=13)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


# ===========================================================================
#  Results log
# ===========================================================================

RESULT_COLS = ["run_id", "analysed_at", "calib", "simulated", "wavelength_nm", "n_used", "verdict",
               "gain_s1", "gain_s3", "offset_s1", "offset_s3", "rms_s1", "rms_s3", "floor_s1", "floor_s3",
               "cv_rms_s1", "cv_rms_s3", "stab_deg_s1", "stab_deg_s3", "ab_angle_deg", "anchor_pax_std_deg",
               "pax_dop_mean", "cov_min_eig", "cov_max_gap_deg", "naive_std_s1", "naive_std_s3"]


def append_results(res, meta, calib) -> None:
    A = res["axes"]
    row = {"run_id": meta.get("run_id", ""), "analysed_at": datetime.now().isoformat(timespec="seconds"),
           "calib": calib, "simulated": int(bool(meta.get("simulated"))),
           "wavelength_nm": meta.get("wavelength_nm", ""), "n_used": res["n_used"], "verdict": res["verdict"],
           "gain_s1": A["s1"]["gain"], "gain_s3": A["s3"]["gain"], "offset_s1": A["s1"]["offset"],
           "offset_s3": A["s3"]["offset"], "rms_s1": A["s1"]["rms"], "rms_s3": A["s3"]["rms"],
           "floor_s1": A["s1"]["floor"], "floor_s3": A["s3"]["floor"], "cv_rms_s1": A["s1"]["cv_rms"],
           "cv_rms_s3": A["s3"]["cv_rms"], "stab_deg_s1": A["s1"]["block_spread_excess_deg"],
           "stab_deg_s3": A["s3"]["block_spread_excess_deg"], "ab_angle_deg": res["ab_angle_deg"],
           "anchor_pax_std_deg": res["anchors"].get("pax_std_deg", ""), "pax_dop_mean": res["dop"]["mean"],
           "cov_min_eig": res["coverage"]["min_eig"], "cov_max_gap_deg": res["coverage"]["max_gap_deg"],
           "naive_std_s1": res["naive"]["s1_diff_std"], "naive_std_s3": res["naive"]["s3_diff_std"]}
    new = not cm.RESULTS_CSV.exists()
    try:
        with open(cm.RESULTS_CSV, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                w.writerow(RESULT_COLS)
            w.writerow([f"{row[c]:.6g}" if isinstance(row[c], float) and not math.isnan(row[c]) else
                        ("" if isinstance(row[c], float) else row[c]) for c in RESULT_COLS])
    except OSError as exc:       # file open in Excel / locked by OneDrive: never lose the analysis for this
        print(f"  (could not append to {cm.RESULTS_CSV}: {exc}; the report and summary were still written)")


# ===========================================================================
#  Entry point
# ===========================================================================

def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Analyse a PAX1000 vs fiberbench run",
                                 formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("run", help="path to cmp_<id>_steps.csv, a run id, or 'latest'")
    ap.add_argument("--calib", choices=("acquisition", "current"), default="acquisition",
                    help="acquisition = fiberbench calibration that was in force during the run "
                         "(from the meta file); current = today's config.py (re-score old data)")
    ap.add_argument("--fit-from", default=None, help="summary.json of a sweep (for hold runs)")
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("--no-log", action="store_true", help="do not append to pax_vs_fb_results.csv")
    for k, v in DEFAULT_THR.items():
        ap.add_argument("--" + k.replace("_", "-"), type=float, default=v)
    a = ap.parse_args(argv)
    thr = {k: getattr(a, k) for k in DEFAULT_THR}

    if a.fit_from and not Path(a.fit_from).exists():
        print(f"--fit-from {a.fit_from!r} does not exist.")
        return 2
    steps = locate(a.run)
    stem = stem_of(steps)
    cols, meta, idx = load(steps, a.calib)
    phases = {str(p) for p in cols["phase"][idx]}
    if len(idx) < 12:
        print(f"only {len(idx)} usable rows in {steps.name}; need at least 12.")
        return 4

    if phases == {"hold"}:
        res = analyze_hold(cols, meta, idx, a.fit_from)
        lines = hold_report(res, steps)
        cm.write_json(Path(f"{stem}_hold_summary.json"), res)
        Path(f"{stem}_hold_report.md").write_text("\n".join(lines), encoding="utf-8")
        print("\n".join(lines))
        return 0

    res = analyze_sweep(cols, meta, idx, thr)
    lines = sweep_report(res, meta, thr, a.calib, steps)
    Path(f"{stem}_report.md").write_text("\n".join(lines), encoding="utf-8")
    summary = {k: v for k, v in res.items() if k != "_data"}
    summary["axes"] = {name: {k: v for k, v in d.items() if not k.startswith("_")}   # copies: res keeps its arrays
                       for name, d in res["axes"].items()}
    summary["fit"] = {"alpha": res["alpha"], "beta": res["beta"],
                      "gain_s1": res["axes"]["s1"]["gain"], "gain_s3": res["axes"]["s3"]["gain"]}
    summary["thresholds"] = thr
    summary["calib"] = a.calib
    cm.write_json(Path(f"{stem}_summary.json"), summary)
    if not a.no_plots:
        try:
            make_plots(res, Path(f"{stem}_fit.png"))
        except Exception as exc:                                  # plots must never lose the numbers
            print(f"  (plot failed: {exc})")
    if not a.no_log:
        append_results(res, meta, a.calib)

    A = res["axes"]
    print("\n" + "=" * 74)
    print(f"  PAX1000 vs fiberbench:  {res['verdict']}   ({res['n_used']} states, "
          f"{res['duration_min']:.1f} min, calibration: {a.calib})")
    print("=" * 74)
    for c in res["checks"]:
        print(f"   {c['status']:<5} {c['name']:<30} {c['value']:<44} [{c['limit']}]")
    print(f"\n   alpha = {np.round(res['alpha'], 3).tolist()}   beta = {np.round(res['beta'], 3).tolist()}"
          f"   angle(alpha,beta) = {res['ab_angle_deg']:.1f} deg")
    print(f"   'constant offset' hypothesis: std(s1_fb - s1_pax) = {res['naive']['s1_diff_std']:.3f}, "
          f"std(s3_fb - s3_pax) = {res['naive']['s3_diff_std']:.3f}   vs rotation-model rms "
          f"{A['s1']['rms']:.4f} / {A['s3']['rms']:.4f}")
    for h in hints(res, thr):
        print(f"   -> {h}")
    print(f"\n   report: {stem}_report.md   plot: {stem}_fit.png   summary: {stem}_summary.json\n")
    return 0 if res["verdict"] != "FAIL" else 1


if __name__ == "__main__":
    sys.exit(main())
