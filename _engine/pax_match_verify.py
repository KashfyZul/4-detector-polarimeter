#!/usr/bin/env python3
"""
pax_match_verify.py -- check pax_match.py against the PAX1000 on a set of polarisation states.

For every state the MPC320 is set, then the fiberbench (4 detectors, scope) and the PAX1000 are read.
The fiberbench s1, s3 go through pax_match's model (--model quad by default), which returns TWO
candidate SOPs in the PAX frame (the S2 sign is not measurable).  Both candidates are logged next to
the PAX values for S1, S2, S3, azimuth and ellipticity.

ANCHORING (automatic, ONCE): pax_match cannot tell the sign of S2, so every fiberbench reading has two
candidates in the PAX frame.  At the FIRST usable state the PAX's current S1,S2,S3 pick the starting side
(that is the anchor).  After that pax_match's own 'nearest' rule picks the side at every state, with no
further help from the PAX, exactly as in real use.  Both candidates of every state are logged against the
PAX.  The report gives (a) the best-of-the-two angle, which does not depend on the side and is the
calibration check (the verdict uses it), and (b) how often the side pax_match showed was the right one.
The states are visited in short hops along the sphere (nearest neighbour) so the 'nearest' rule has the
best chance; a wrong side is the S2 ambiguity, not a calibration fault.  --anchor each restores re-anchoring
from the PAX at every state (then the S2 side is circular).  A forward check (the model applied to the PAX
vector predicts the fiberbench s1, s3) is ambiguity-free and is also reported.

TWO WAYS TO CHOOSE THE STATES
  --spread even   (default)  N states spread evenly over the Poincare sphere.  The paddle-angle ->
                  SOP map depends on the fibres, so the paddles first visit a pool of states with the
                  PAX alone (pre-scan); a farthest-point selection then keeps the N with the largest
                  mutual angular spacing.
  --spread input             states given by the user:
        --states-file f.csv   header: p1,p2,p3   (paddle angles, deg)
                                 or s1,s2,s3     (target Stokes; nearest reachable pool state is used)
                                 or az,el        (target azimuth / ellipticity, deg; same)
        or, with no file, typed in at a prompt:   p 10 20 30    |    s 0.3 -0.5 0.8    |    e 35 -10
  --states N   number of states (even mode); in input mode it limits how many are used.

USAGE
    python pax_match_verify.py --wavelength 1310 --states 40
    python pax_match_verify.py --wavelength 1310 --spread input --states-file my_states.csv
    python pax_match_verify.py --simulate --states 20            (no hardware: tests the plumbing only)

Needs pax_match_cal.json from  python pax_match.py fit  (fitted from a sweep taken with the SAME fibres).
Nothing is modified outside the new  verify runs\\  folder.  Close Kinesis, the PAX GUI and PC-DSO first.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace
from typing import Dict, List, Optional

import numpy as np

HERE = Path(__file__).resolve().parent
CMP_DIR = HERE / "pax comparison"
OUT_DIR = HERE / "verify runs"
for _p in (CMP_DIR, HERE / "detector calibration", HERE):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import cmp_common as cm                                           # noqa: E402
from cmp_common import KEYS, CsvLog, config                       # noqa: E402
import cmp_acquire as ca                                          # noqa: E402
import pax_match as pm                                            # noqa: E402
import cal_common as cc                                           # noqa: E402
from cal_common import ScopeReader                                # noqa: E402


# ===========================================================================
#  SOP helpers
# ===========================================================================

def az_el(u) -> tuple:
    """Azimuth psi and ellipticity chi (deg) of a Stokes vector: psi = 1/2 atan2(S2, S1), chi = 1/2 asin(S3)."""
    u = np.asarray(u, float)
    n = np.linalg.norm(u)
    u = u / n if n > 0 else u
    return (0.5 * math.degrees(math.atan2(u[1], u[0])),
            0.5 * math.degrees(math.asin(max(-1.0, min(1.0, u[2])))))


def wrap_az(d: float) -> float:
    """Azimuth difference wrapped into [-90, 90) (azimuth has a 180 deg period)."""
    return (d + 90.0) % 180.0 - 90.0


def az_el_to_stokes(az_deg: float, el_deg: float) -> np.ndarray:
    psi, chi = math.radians(az_deg), math.radians(el_deg)
    return np.array([math.cos(2 * chi) * math.cos(2 * psi),
                     math.cos(2 * chi) * math.sin(2 * psi),
                     math.sin(2 * chi)])


def forward(mapper, u) -> np.ndarray:
    """Model prediction of the fiberbench (s1, s3) for a PAX-frame unit vector."""
    u = np.asarray(u, float)
    if hasattr(mapper, "forward"):
        return mapper.forward(u)[0]
    return np.array([float(mapper.alpha @ u) + mapper.c1, float(mapper.beta @ u) + mapper.c3])


# ===========================================================================
#  User-defined states
# ===========================================================================

def parse_state_line(line: str) -> Optional[dict]:
    """'p 10 20 30' | 's 0.3 -0.5 0.8' | 'e 35 -10'  ->  {'kind': 'p'|'s'|'e', 'v': [...]}"""
    t = line.replace(",", " ").split()
    if not t:
        return None
    kind = t[0].lower()
    need = {"p": 3, "s": 3, "e": 2}
    if kind not in need or len(t) != need[kind] + 1:
        raise ValueError(f"cannot read {line!r}: use  p a b c  |  s s1 s2 s3  |  e az el")
    return {"kind": kind, "v": [float(x) for x in t[1:]]}


def load_states_file(path: Path) -> List[dict]:
    import csv
    with open(path, newline="", encoding="utf-8-sig") as f:
        rows = list(csv.reader(f))
    rows = [r for r in rows if r and any(c.strip() for c in r)]
    if not rows:
        raise SystemExit(f"{path} is empty")
    head = [c.strip().lower() for c in rows[0]]
    try:
        float(head[0])
        raise SystemExit(f"{path}: the first row must be a header: p1,p2,p3  or  s1,s2,s3  or  az,el")
    except ValueError:
        pass
    sets = {("p1", "p2", "p3"): "p", ("s1", "s2", "s3"): "s", ("az", "el"): "e"}
    for cols, kind in sets.items():
        if all(c in head for c in cols):
            ix = [head.index(c) for c in cols]
            return [{"kind": kind, "v": [float(r[i]) for i in ix]} for r in rows[1:]]
    raise SystemExit(f"{path}: header {head} not understood (p1,p2,p3 | s1,s2,s3 | az,el)")


def prompt_states(n: Optional[int]) -> List[dict]:
    print("\n  Enter the states, one per line (empty line to finish):")
    print("     p 10 20 30      paddle angles in degrees (0..160)")
    print("     s 0.3 -0.5 0.8  target Stokes S1 S2 S3 (nearest reachable state is used)")
    print("     e 35 -10        target azimuth, ellipticity in degrees (same)")
    out: List[dict] = []
    while n is None or len(out) < n:
        try:
            line = input(f"   state {len(out) + 1} > ")
        except EOFError:
            break
        if not line.strip():
            break
        try:
            out.append(parse_state_line(line))
        except ValueError as exc:
            print("    ", exc)
    return out


def sop_target(st: dict) -> np.ndarray:
    v = st["v"]
    if st["kind"] == "s":
        u = np.array(v, float)
        if np.linalg.norm(u) == 0:
            raise ValueError("target Stokes vector is zero")
        return u / np.linalg.norm(u)
    return az_el_to_stokes(v[0], v[1])


# ===========================================================================
#  Comparison of one state
# ===========================================================================

def compare_state(row: dict, mapper, corr: "pm.Corrector", anchor_each: bool = False) -> dict:
    """The fiberbench reading of one measured step through pax_match, versus the PAX.

    sel = the candidate pax_match shows (its 'nearest' policy: closest to the previously shown SOP; the
          start side comes from ONE anchor taken from the PAX at the first usable state, unless
          anchor_each, which re-anchors from the PAX at every state -- circular for the S2 sign);
    alt = the other (mirror) candidate.   Both are compared with the PAX of this same state.
    """
    V = {k: 0.5 * (row[f"VA_{k}"] + row[f"VB_{k}"]) for k in KEYS}
    from stokes import stokes
    r = stokes(V)
    pax = np.array([row["pax_s1"], row["pax_s2"], row["pax_s3"]], float)
    pu = pax / np.linalg.norm(pax)
    pax_az, pax_el = az_el(pu)
    if anchor_each:
        corr.seed(pu)
    res = corr(r)                                                # candidates + branch policy
    sel = np.array([res["u1"], res["u2"], res["u3"]], float)
    alt = np.array(res["alt"], float)
    up, um, clamped = mapper.candidates(r["s1"], r["s3"])
    side = "+" if pm.angle_deg(sel, up) <= pm.angle_deg(sel, um) else "-"
    e_sel, e_alt = pm.angle_deg(sel, pu), pm.angle_deg(alt, pu)
    out = {"raw_s1": r["s1"], "raw_s3": r["s3"], "clamped": int(clamped), "sel_side": side,
           "branch_ok": int(e_sel <= e_alt), "best_err_deg": min(e_sel, e_alt),
           "pax_az": pax_az, "pax_el": pax_el, "pax_u1": pu[0], "pax_u2": pu[1], "pax_u3": pu[2]}
    for tag, c in (("sel", sel), ("alt", alt)):
        az, el = az_el(c)
        out.update({f"{tag}_s1": c[0], f"{tag}_s2": c[1], f"{tag}_s3": c[2], f"{tag}_az": az, f"{tag}_el": el,
                    f"{tag}_err_deg": pm.angle_deg(c, pu),
                    f"{tag}_d_s1": c[0] - pu[0], f"{tag}_d_s2": c[1] - pu[1], f"{tag}_d_s3": c[2] - pu[2],
                    f"{tag}_d_az": wrap_az(az - pax_az), f"{tag}_d_el": el - pax_el})
    pred = forward(mapper, pu)                                   # ambiguity-free forward check
    out.update({"pred_s1": pred[0], "pred_s3": pred[1],
                "res_s1": r["s1"] - pred[0], "res_s3": r["s3"] - pred[1]})
    return out


QUANT = ("s1", "s2", "s3", "az", "el")
UNITS = {"s1": "", "s2": "", "s3": "", "az": " deg", "el": " deg"}


def compare_columns() -> List[str]:
    cols = ["state", "kind", "ok", "note", "target", "p1_cmd", "p2_cmd", "p3_cmd", "p1", "p2", "p3",
            "pax_dop", "pax_power_dbm", "pax_s1", "pax_s2", "pax_s3", "pax_az", "pax_el",
            "raw_s1", "raw_s3", "clamped", "sel_side", "branch_ok", "best_err_deg"]
    for tag in ("sel", "alt"):
        cols += [f"{tag}_{q}" for q in QUANT] + [f"{tag}_err_deg"] + [f"{tag}_d_{q}" for q in QUANT]
    cols += ["pred_s1", "pred_s3", "res_s1", "res_s3"]
    return cols


# ===========================================================================
#  Statistics, report, plot
# ===========================================================================

def stats(rows: List[dict], tag: str) -> Dict[str, dict]:
    out = {}
    for q in QUANT:
        d = np.array([r[f"{tag}_d_{q}"] for r in rows], float)
        out[q] = {"mean": float(d.mean()), "rms": float(np.sqrt(np.mean(d ** 2))), "max": float(np.abs(d).max())}
    e = np.array([r[f"{tag}_err_deg"] for r in rows], float)
    out["angle"] = {"median": float(np.median(e)), "p95": float(np.percentile(e, 95)), "max": float(e.max())}
    return out


def write_report(path: Path, args, rows_all: List[dict], cal: dict, meta_extra: dict) -> Optional[dict]:
    rows = [r for r in rows_all if r.get("ok") == 1 and "sel_err_deg" in r]
    L: List[str] = [f"# pax_match verification -- {path.stem.replace('_report', '')}", ""]
    if not rows:
        L.append("No usable states.")
        path.write_text("\n".join(L), encoding="utf-8")
        return None
    ss, sa = stats(rows, "sel"), stats(rows, "alt")
    tol = args.tol_deg
    best = np.array([r["best_err_deg"] for r in rows])
    sel_e = np.array([r["sel_err_deg"] for r in rows])
    p95 = float(np.percentile(best, 95))
    branch_ok = np.array([r["branch_ok"] for r in rows], int)
    wrong = [r["state"] for r in rows if not r["branch_ok"]]
    res1 = np.array([r["res_s1"] for r in rows])
    res3 = np.array([r["res_s3"] for r in rows])
    verdict = "PASS" if p95 <= tol else ("MARGINAL" if p95 <= 2 * tol else "FAIL")
    anchor_txt = ("re-anchored from the PAX at EVERY state (the S2 side is then circular)" if args.anchor == "each"
                  else "anchored ONCE, from the PAX at the first usable state; after that pax_match picks the side itself")
    L += [f"**Verdict: {verdict}**  (model: {args.model}; {len(rows)} usable of {len(rows_all)} states; "
          f"PASS if 95 % of states have a candidate within {tol:g} deg of the PAX, MARGINAL up to {2 * tol:g} deg)", "",
          f"- calibration: `{cal['source_steps']}` ({cal['n_states']} states), fitted {cal['created']}",
          f"- anchoring: {anchor_txt}",
          f"- spread: {args.spread}; wavelength {args.wavelength:g} nm" + (f"; {meta_extra.get('note', '')}" if meta_extra.get('note') else ""),
          "", "## Angle between each candidate and the PAX SOP", "",
          "| | median | 95th pct | max |", "|---|---|---|---|",
          f"| best of the two candidates (the verdict uses this) | {np.median(best):.2f} deg | {p95:.2f} deg | {best.max():.2f} deg |",
          f"| candidate shown by pax_match (selected) | {ss['angle']['median']:.2f} deg | {ss['angle']['p95']:.2f} deg | {ss['angle']['max']:.2f} deg |",
          f"| other (mirror) candidate | {sa['angle']['median']:.2f} deg | {sa['angle']['p95']:.2f} deg | {sa['angle']['max']:.2f} deg |", "",
          "The best-of-two row tests S1, S3 and |S2| and does not depend on which side pax_match picked.", "",
          "## Did pax_match pick the right side?", "",
          f"- the shown candidate was the one nearer the PAX in {int(branch_ok.sum())} of {len(rows)} states "
          f"({100 * branch_ok.mean():.0f} %)"
          + (f"; first wrong state: {wrong[0]}" if wrong else ""),
          f"- states within {tol:g} deg using the SHOWN candidate: {100 * float(np.mean(sel_e <= tol)):.0f} %", "",
          "A wrong side is the S2 ambiguity, not a calibration fault: nothing in the fiberbench data says which "
          "side is right, and once the SOP crosses the plane of the analyser axes between two states the "
          "'nearest' rule can land on the mirror and stay there.  Compare the best-of-two row for the calibration.", "",
          "## Differences (candidate - PAX), per quantity", "",
          "| quantity | selected mean | selected rms | selected max | other mean | other rms | other max |",
          "|---|---|---|---|---|---|---|"]
    for q in QUANT:
        u = UNITS[q]
        L.append(f"| {q} | {ss[q]['mean']:+.4f}{u} | {ss[q]['rms']:.4f}{u} | {ss[q]['max']:.4f}{u} | "
                 f"{sa[q]['mean']:+.4f}{u} | {sa[q]['rms']:.4f}{u} | {sa[q]['max']:.4f}{u} |")
    L += ["", "## Forward check (no sign ambiguity)", "",
          "The model applied to the PAX vector predicts the fiberbench s1 and s3; measured minus predicted:", "",
          f"- s1: mean {res1.mean():+.4f}, rms {np.sqrt(np.mean(res1 ** 2)):.4f}, max {np.abs(res1).max():.4f}"
          f"   (1 unit ~ 57 deg, so 0.01 ~ 0.57 deg)",
          f"- s3: mean {res3.mean():+.4f}, rms {np.sqrt(np.mean(res3 ** 2)):.4f}, max {np.abs(res3).max():.4f}", ""]
    bad = [r for r in rows if r["best_err_deg"] > tol]
    if bad:
        L += [f"## States where even the better candidate is outside {tol:g} deg ({len(bad)})", "",
              "| state | PAX s1 s2 s3 | shown s1 s2 s3 | shown err | other err |", "|---|---|---|---|---|"]
        for r in bad[:40]:
            L.append(f"| {r['state']} | {r['pax_s1']:+.3f} {r['pax_s2']:+.3f} {r['pax_s3']:+.3f} | "
                     f"{r['sel_s1']:+.3f} {r['sel_s2']:+.3f} {r['sel_s3']:+.3f} | {r['sel_err_deg']:.2f} | "
                     f"{r['alt_err_deg']:.2f} |")
        L += ["", "Errors concentrated near the plane of the analyser axes alpha, beta are expected: the third "
                  "component is poorly determined there (see pax_match.py).  Errors everywhere mean the fibres "
                  "moved since the sweep the calibration came from: redo the sweep and `pax_match.py fit`.", ""]
    skipped = [r for r in rows_all if r.get("ok") != 1]
    if skipped:
        L += [f"## Skipped states ({len(skipped)})", ""] + [f"- state {r['state']}: {r.get('note', '')}" for r in skipped] + [""]
    L += ["## All states", "",
          "| # | PAX s1 | s2 | s3 | az | el | shown s1 | s2 | s3 | az | el | err | other err | side ok |",
          "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        L.append(f"| {r['state']} | {r['pax_s1']:+.3f} | {r['pax_s2']:+.3f} | {r['pax_s3']:+.3f} | "
                 f"{r['pax_az']:+.1f} | {r['pax_el']:+.1f} | {r['sel_s1']:+.3f} | {r['sel_s2']:+.3f} | "
                 f"{r['sel_s3']:+.3f} | {r['sel_az']:+.1f} | {r['sel_el']:+.1f} | {r['sel_err_deg']:.2f} | "
                 f"{r['alt_err_deg']:.1f} | {'yes' if r['branch_ok'] else 'NO'} |")
    path.write_text("\n".join(L), encoding="utf-8")
    return {"verdict": verdict, "selected": ss, "other": sa, "best_p95_deg": p95,
            "best_median_deg": float(np.median(best)), "branch_ok_fraction": float(branch_ok.mean()),
            "n_usable": len(rows), "n_states": len(rows_all), "res_s1_rms": float(np.sqrt(np.mean(res1 ** 2))),
            "res_s3_rms": float(np.sqrt(np.mean(res3 ** 2)))}


def make_plot(path: Path, rows_all: List[dict]) -> bool:
    rows = [r for r in rows_all if r.get("ok") == 1 and "sel_err_deg" in r]
    if not rows:
        return False
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    fig, ax = plt.subplots(2, 3, figsize=(13, 8))
    lims = {"s1": (-1.05, 1.05), "s2": (-1.05, 1.05), "s3": (-1.05, 1.05), "az": (-95, 95), "el": (-47, 47)}
    for a, q in zip(ax.ravel()[:5], QUANT):
        x = np.array([r[f"pax_{q}"] for r in rows])
        a.plot(lims[q], lims[q], color="0.7", lw=1, zorder=1)
        a.scatter(x, [r[f"alt_{q}"] for r in rows], s=22, facecolors="none", edgecolors="tab:orange",
                  label="other candidate", zorder=2)
        a.scatter(x, [r[f"sel_{q}"] for r in rows], s=16, color="tab:blue", label="candidate shown (follows the start anchor)", zorder=3)
        a.set_xlim(lims[q]); a.set_ylim(lims[q]); a.set_aspect("equal")
        a.set_xlabel(f"PAX {q}" + (" [deg]" if q in ("az", "el") else ""))
        a.set_ylabel(f"pax_match {q}" + (" [deg]" if q in ("az", "el") else ""))
        a.set_title(q if q not in ("az", "el") else {"az": "azimuth", "el": "ellipticity"}[q])
        a.grid(alpha=0.3)
    ax[0, 0].legend(fontsize=8, loc="upper left")
    a = ax[1, 2]
    st = [r["state"] for r in rows]
    a.plot(st, [r["sel_err_deg"] for r in rows], "o-", ms=3, color="tab:blue", label="shown")
    a.plot(st, [r["alt_err_deg"] for r in rows], "o", ms=3, mfc="none", color="tab:orange", label="other")
    a.plot(st, [r["best_err_deg"] for r in rows], "-", lw=1, color="k", label="best of two")
    a.set_xlabel("state"); a.set_ylabel("angle to PAX SOP [deg]"); a.set_title("error per state")
    a.grid(alpha=0.3); a.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return True


# ===========================================================================
#  Arguments
# ===========================================================================

def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="Compare pax_match.py (both mirror candidates) with the PAX1000 "
                                             "on MPC320 states", formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--wavelength", type=float, default=None, metavar="NM", help="laser wavelength, nm (mandatory)")
    ap.add_argument("--spread", choices=("even", "input"), default="even",
                    help="even = states spread evenly over the sphere;  input = states you specify")
    ap.add_argument("--states", type=int, default=None,
                    help="number of states: even mode (default 30); input mode: max number to use")
    ap.add_argument("--states-file", default=None, help="input mode: CSV with p1,p2,p3 | s1,s2,s3 | az,el")
    ap.add_argument("--model", choices=("quad", "linear"), default="quad", help="pax_match model")
    ap.add_argument("--anchor", choices=("once", "each"), default="once",
                    help="once = the PAX picks the starting S2 side at the first usable state only (default); "
                         "each = re-anchor from the PAX at every state")
    ap.add_argument("--cal", default=str(pm.CAL_FILE), help="pax_match calibration file")
    ap.add_argument("--pool-factor", type=float, default=4.0,
                    help="even mode: pre-scan pool = this x --states paddle states (more = more even)")
    ap.add_argument("--pool", type=int, default=300, help="input mode with SOP targets: pre-scan pool size")
    ap.add_argument("--tol-deg", type=float, default=5.0, help="a state matches if a candidate is within this angle of the PAX")
    ap.add_argument("--range", nargs=2, type=float, default=(0.0, 160.0), metavar=("LO", "HI"))
    ap.add_argument("--velocity", type=int, default=100)
    ap.add_argument("--settle", type=float, default=0.3)
    ap.add_argument("--pool-pause", type=float, default=0.3)
    ap.add_argument("--pool-scans", type=int, default=2)
    ap.add_argument("--n-fb", type=int, default=4)
    ap.add_argument("--n-pax", type=int, default=10)
    ap.add_argument("--pax-mode", default="H512")
    ap.add_argument("--pax-timeout", type=float, default=5.0)
    ap.add_argument("--min-dop", type=float, default=0.90)
    ap.add_argument("--port", default=None)
    ap.add_argument("--serial", default=None)
    ap.add_argument("--pax-resource", default=None)
    ap.add_argument("--out-dir", default=str(OUT_DIR))
    ap.add_argument("--timebase", default="1.0ms")
    ap.add_argument("--skip-dark", action="store_true")
    ap.add_argument("--no-timing-check", action="store_true")
    ap.add_argument("--yes", action="store_true", help="never wait for ENTER")
    ap.add_argument("--simulate", action="store_true", help="software model of the bench (tests the plumbing)")
    ap.add_argument("--sim-fault", choices=("none", "gain", "offset"), default="none",
                    help="simulation only: plant a fault the ideal model does not know about")
    ap.add_argument("--sim-seed", type=int, default=1)
    ap.add_argument("--sim-pax-noise-deg", type=float, default=0.15)
    ap.add_argument("--sim-fb-noise-v", type=float, default=0.0008)
    return ap


def full_args(argv) -> argparse.Namespace:
    """Our options + the defaults cmp_acquire's helpers expect."""
    mine = build_parser().parse_args(argv)
    base = vars(ca.build_parser().parse_args([]))
    ns = {**base, **vars(mine)}
    ns["mode"] = "sweep"
    if ns["timebase"].lower() == "none":
        ns["timebase"] = None
    return argparse.Namespace(**ns)


# ===========================================================================
#  Main
# ===========================================================================

def main(argv=None) -> int:
    args = full_args(argv)
    if not args.simulate and args.wavelength is None:
        print("error: --wavelength NM is required (the PAX1000 needs the true laser wavelength).")
        return 2
    if args.wavelength is None:
        args.wavelength = 1550.0
    states_given = args.states is not None
    if args.states is None:
        args.states = 30
    if args.spread == "even" and args.states < 3:
        print("error: --states must be at least 3.")
        return 2

    cal = None
    if not args.simulate:
        cal_path = Path(args.cal)
        if not cal_path.exists():
            print(f"error: {cal_path.name} not found. Run  python pax_match.py fit  first.")
            return 2
        cal = json.loads(cal_path.read_text(encoding="utf-8"))
        if args.model == "quad" and not cal.get("quad"):
            print(f"error: {cal_path.name} has no quadratic model: run  python pax_match.py fit  again.")
            return 2

    # user-defined states are read BEFORE any hardware is touched
    user_states: List[dict] = []
    if args.spread == "input":
        if args.states_file:
            user_states = load_states_file(Path(args.states_file))
        else:
            user_states = prompt_states(args.states if states_given else None)
        if states_given:
            user_states = user_states[:args.states]
        if not user_states:
            print("no states given.")
            return 2
        print(f"  {len(user_states)} user-defined states "
              f"({sum(s['kind'] == 'p' for s in user_states)} paddle, "
              f"{sum(s['kind'] != 'p' for s in user_states)} target-SOP)")

    run_id = cm.new_run_id()
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    stem = out / f"verify_{run_id}"

    print("\n" + "=" * 74)
    print(f"  pax_match verification   --   spread: {args.spread}   model: {args.model}   run {run_id}")
    print("=" * 74)
    if cal:
        bad = pm._cfg_mismatch(cal)
        if bad:
            print("  WARNING: config.py differs from the calibration the pax_match fit used (fit invalid):")
            for b in bad:
                print("     -", b)

    hw = SimpleNamespace(clock=None, scope=None, pc=None, pax=None, rig=None)
    reader = None
    steplog = flog = slog = cmplog = None
    rows_all: List[dict] = []
    step_rows: List[dict] = []
    status = 0
    meta_extra: dict = {}
    try:
        ca.connect_hw(args, hw)
        clock, scope, pc, pax = hw.clock, hw.scope, hw.pc, hw.pax
        reader = ScopeReader(scope, clock, src_settle=args.src_settle, flush=args.flush,
                             timer=args.measure_timer, scale_rule=args.scale_rule)
        reader.configure(args.timebase)
        print(f"  scope timebase {reader.timebase}, VAVG flush {reader.flush_s * 1e3:.0f} ms")
        if not args.no_timing_check:
            print("\n  [0a] checking the scope reads fresh values ...")
            cc.timing_check(reader)
        if not args.skip_dark and not args.simulate and getattr(config, "SESSION_DARK_SCAN", False):
            import session_dark
            session_dark.run_startup(scope)
        else:
            import calibration
            if not args.simulate:
                calibration.clear_session_offsets()
            print("  session dark scan skipped - fiberbench uses config.py values only.")

        print(f"\n  [0b] starting the PAX1000 at {args.wavelength:g} nm, mode {args.pax_mode}")
        ca._ask("      Has the PAX warmed up for 15 min?  Light on, DS15 connected.  ENTER > ", args)
        first = pax.start(wavelength_nm=args.wavelength, mode=args.pax_mode)
        print(f"      first scan: {first}")
        if first is not None and first.power_dbm is not None and not -40.0 <= first.power_dbm <= 3.0:
            print(f"  !! PAX power {first.power_dbm:.1f} dBm is outside the specified accuracy range (-40 .. +3 dBm).")

        # ---- the pax_match model ---------------------------------------------------------------
        if args.simulate:
            rig = hw.rig
            lin = pm.Mapper(rig.alpha_true, rig.beta_true, 0.0, 0.0)
            qc = np.zeros((9, 2))
            qc[:3, 0], qc[:3, 1] = rig.alpha_true, rig.beta_true
            cal = {"source_steps": "simulated bench (truth)", "n_states": 0,
                   "created": datetime.now().isoformat(timespec="seconds")}
            mapper = pm.QuadMapper(qc, lin) if args.model == "quad" else lin
        else:
            lin = pm.Mapper.from_json(cal["mapper"])
            mapper = pm.QuadMapper.from_json(cal["quad"], lin) if args.model == "quad" else lin
        corr = pm.Corrector(mapper, "nearest")

        # ---- MPC320 -----------------------------------------------------------------------------
        pc.enable()
        pc.velocity = args.velocity
        pc.check_enabled = False
        pc.move_timeout = 3.0
        start_pos = pc.positions()

        def reopen_mpc():
            from mpc320 import PolarizationController
            old = hw.pc
            port = args.port or getattr(getattr(old, "_t", None), "resource_name", None)
            try:
                old.close()
            except Exception:                                            # noqa: BLE001
                pass
            time.sleep(1.0)
            new = PolarizationController.connect(port, serial=None if port else args.serial)
            new.enable()
            new.velocity = args.velocity
            new.check_enabled = False
            new.move_timeout = 3.0
            hw.pc = new
            print(f"    MPC320 serial port re-opened ({port})")
            return new

        lo, hi = args.range
        pad = ca.Paddles(pc, lo, hi, sleep=clock.sleep, reopen=None if args.simulate else reopen_mpc)
        pad.pos = [start_pos[1], start_pos[2], start_pos[3]]
        print(f"  MPC320 paddles start at {start_pos[1]:.1f} {start_pos[2]:.1f} {start_pos[3]:.1f} deg")

        if not args.yes and not args.simulate:
            print("\n  The paddles are about to move.  Hands off the paddles, light ON, fibres taped.\n"
                  "  Ctrl+C at any time stops and analyses what was recorded so far.")
        ca._ask("  Press ENTER to start > ", args)

        # ---- choose the states -----------------------------------------------------------------
        targets: List[dict] = []                     # {"p": (p1,p2,p3), "label": str, "kind": str}
        need_pool = args.spread == "even" or any(s["kind"] != "p" for s in user_states)
        pool: List[dict] = []
        if need_pool:
            if args.spread == "even":
                args.steps, args.pool_factor = args.states, args.pool_factor
            else:
                args.steps, args.pool_factor = args.pool, 1.0       # pool size = --pool
            pool, _ = ca.prescan(args, clock, pad, pax, lo, hi)
            if len(pool) < 12:
                raise ca.PrescanFailed(f"pre-scan found only {len(pool)} usable states")
        if args.spread == "even":
            U = np.array([q["u"] for q in pool])
            idx = cm.select_even(U, args.states)
            cov = cm.coverage(U[idx])
            meta_extra["note"] = (f"{len(idx)} states from a pool of {len(pool)}; predicted max empty cap "
                                  f"{cov['max_gap_deg']:.0f} deg")
            print(f"  selected {len(idx)} of {len(pool)} pool states; predicted max empty cap "
                  f"{cov['max_gap_deg']:.0f} deg, min eigenvalue {cov['min_eig']:.2f}")
            # visit in short hops ALONG THE SPHERE (nearest neighbour in SOP), starting nearest the pre-scan's
            # anchor state, so pax_match's side-following ('nearest') has the best chance after the one anchor
            order = [min(idx, key=lambda i: pm.angle_deg(U[i], U[0]))]
            left = [i for i in idx if i != order[0]]
            while left:
                k = min(left, key=lambda i: pm.angle_deg(U[i], U[order[-1]]))
                order.append(k)
                left.remove(k)
            for k in order:
                targets.append({"p": tuple(pool[k]["p_cmd"]), "kind": "even", "label": ""})
        else:
            used = set()
            Pu = np.array([q["u"] for q in pool]) if pool else None
            for st in user_states:
                if st["kind"] == "p":
                    p = tuple(min(hi, max(lo, x)) for x in st["v"])
                    targets.append({"p": p, "kind": "p", "label": "p " + " ".join(f"{x:g}" for x in st["v"])})
                else:
                    t = sop_target(st)
                    dots = Pu @ t
                    for j in np.argsort(-dots):                  # best unused reachable state
                        if int(j) not in used:
                            break
                    used.add(int(j))
                    miss = pm.angle_deg(Pu[int(j)], t)
                    lab = f"{st['kind']} " + " ".join(f"{x:g}" for x in st["v"]) + f" (reachable to {miss:.1f} deg)"
                    if miss > 15:
                        print(f"  !! target {lab}: the nearest reachable state is {miss:.0f} deg away")
                    targets.append({"p": tuple(pool[int(j)]["p_cmd"]), "kind": st["kind"], "label": lab})
        total = len(targets)
        print(f"  {total} states to measure")

        # ---- logs -------------------------------------------------------------------------------
        steplog = CsvLog(Path(f"{stem}_steps.csv"), cm.step_columns())
        slog = CsvLog(Path(f"{stem}_pax_scans.csv"),
                      ["step", "revs", "timestamp", "flags", "power_w", "dop", "az_deg", "el_deg",
                       "s1", "s2", "s3", "ok"])
        flog = CsvLog(Path(f"{stem}_fb_frames.csv"), ["step", "block", "t_s"] + [f"V_{k}" for k in KEYS])
        cmplog = CsvLog(Path(f"{stem}_compare.csv"), compare_columns())
        meta = {"run_id": run_id, "started": datetime.now().isoformat(timespec="seconds"),
                "args": vars(args), "wavelength_nm": args.wavelength, "simulated": args.simulate,
                "pax": {"idn": ca._safe(lambda: pax.idn), "calibration_date": ca._safe(lambda: pax.calibration_date)},
                "mpc": {"idn": ca._safe(lambda: pc.idn), "start_positions": start_pos},
                "fb_config": cm.fb_config_snapshot(), "pax_match_cal": {k: cal.get(k) for k in ("source_steps", "created")},
                "targets": [{"p": list(t["p"]), "label": t["label"]} for t in targets]}
        cm.write_json(Path(f"{stem}_meta.json"), meta)
        ctx = SimpleNamespace(args=args, reader=reader, pax=pax, clock=clock, t0=clock.now(),
                              steplog=steplog, slog=slog, flog=flog, rows=step_rows)
        ctx.t0 = clock.now()

        # ---- measure -----------------------------------------------------------------------------
        fails = 0
        anchored = False
        for i, tg in enumerate(targets, 1):
            try:
                act, cmd = pad.goto(tg["p"])
                clock.sleep(reader.flush_s + args.settle)
                row = ca.measure_state(ctx, i, "verify", cmd, act)
                fails = 0
            except ca.MoveFailed:
                raise
            except ca.STEP_ERRORS as exc:
                fails += 1
                print(f" [{i:>3}/{total}] state failed ({type(exc).__name__}): {exc}")
                if isinstance(exc, ca.AptError):
                    if pad.recover():
                        print("    MPC320 communication recovered")
                    else:
                        pad.pos = [None, None, None]
                steplog.write({"step": i, "phase": "verify", "ok": 0, "note": f"FAILED: {type(exc).__name__}: {exc}"})
                cmplog.write({"state": i, "kind": tg["kind"], "ok": 0, "note": f"FAILED: {type(exc).__name__}",
                              "target": tg["label"]})
                rows_all.append({"state": i, "ok": 0, "note": f"FAILED: {type(exc).__name__}"})
                if fails >= 5:
                    raise
                continue
            step_rows.append(row)
            rec = {"state": i, "kind": tg["kind"], "ok": int(row["ok"]), "note": row["note"], "target": tg["label"],
                   "p1_cmd": row.get("p1_cmd"), "p2_cmd": row.get("p2_cmd"), "p3_cmd": row.get("p3_cmd"),
                   "p1": row.get("p1"), "p2": row.get("p2"), "p3": row.get("p3"),
                   "pax_dop": row["pax_dop"], "pax_power_dbm": row["pax_power_dbm"],
                   "pax_s1": row["pax_s1"], "pax_s2": row["pax_s2"], "pax_s3": row["pax_s3"]}
            if rec["ok"] == 1:
                try:
                    if args.anchor == "once" and not anchored:
                        corr.seed([row["pax_s1"], row["pax_s2"], row["pax_s3"]])    # the ONE anchor
                        anchored = True
                        print("    anchored: pax_match starts on the side nearest the PAX "
                              f"({row['pax_s1']:+.3f} {row['pax_s2']:+.3f} {row['pax_s3']:+.3f})")
                    rec.update(compare_state(row, mapper, corr, anchor_each=args.anchor == "each"))
                except ValueError as exc:                              # stokes() refused (non-positive arm total)
                    rec["ok"], rec["note"] = 0, (rec["note"] + "; " if rec["note"] else "") + f"stokes: {exc}"
            cmplog.write(rec)
            rows_all.append(rec)
            if rec["ok"] == 1:
                print(f" [{i:>3}/{total}] PAX {rec['pax_s1']:+.3f} {rec['pax_s2']:+.3f} {rec['pax_s3']:+.3f}"
                      f" | shown {rec['sel_s1']:+.3f} {rec['sel_s2']:+.3f} {rec['sel_s3']:+.3f}"
                      f" err {rec['sel_err_deg']:5.1f} deg | other {rec['alt_err_deg']:5.1f} deg"
                      f" | {'side ok' if rec['branch_ok'] else 'WRONG SIDE'}"
                      + (f"  !! {rec['note']}" if rec["note"] else ""))
            else:
                print(f" [{i:>3}/{total}] skipped: {rec['note']}")

    except KeyboardInterrupt:
        print("\n  interrupted - closing instruments and analysing what was recorded.")
        status = 1
    except (ca.MoveFailed, ca.PrescanFailed) + ca.STEP_ERRORS as exc:
        print(f"\n  STOPPED ({type(exc).__name__}): {exc}")
        status = 3
    finally:
        for c in (steplog, slog, flog, cmplog):
            if c:
                c.close()
        for fn in (getattr(hw.pc, "stop_all", None), getattr(hw.pax, "close", None),
                   getattr(hw.pc, "close", None), getattr(reader, "restore", None),
                   getattr(hw.scope, "close", None)):
            try:
                if fn:
                    fn()
            except Exception:                                            # noqa: BLE001
                pass

    usable = [r for r in rows_all if r.get("ok") == 1]
    print(f"\n  recorded {len(rows_all)} states ({len(usable)} usable).  Files: {stem}_*")
    if not usable:
        return status or 4
    summ = write_report(Path(f"{stem}_report.md"), args, rows_all, cal, meta_extra)
    plotted = make_plot(Path(f"{stem}_plot.png"), rows_all)
    if summ:
        cm.write_json(Path(f"{stem}_summary.json"), summ)
        a = summ["selected"]
        print("\n" + "=" * 74)
        print(f"  verdict: {summ['verdict']}   (best candidate: median {summ['best_median_deg']:.2f} deg, "
              f"95 % within {summ['best_p95_deg']:.2f} deg; limit {args.tol_deg:g})")
        print(f"  side shown by pax_match was the right one in {100 * summ['branch_ok_fraction']:.0f} % of states "
              f"(anchor: {args.anchor})")
        print(f"  shown candidate vs PAX: median {a['angle']['median']:.2f}  95% {a['angle']['p95']:.2f}  "
              f"max {a['angle']['max']:.2f} deg")
        print("  rms of (shown candidate - PAX):  " + "   ".join(
            f"{q} {a[q]['rms']:.4f}{UNITS[q]}" for q in QUANT))
        print(f"  forward check (measured - predicted fiberbench): s1 rms {summ['res_s1_rms']:.4f}   "
              f"s3 rms {summ['res_s3_rms']:.4f}")
        print("=" * 74)
        print(f"  report: {stem}_report.md" + (f"   plot: {stem}_plot.png" if plotted else ""))
    return status


if __name__ == "__main__":
    sys.exit(main())
