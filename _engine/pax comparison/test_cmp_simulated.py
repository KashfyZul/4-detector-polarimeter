#!/usr/bin/env python3
"""
test_cmp_simulated.py -- self-test of the comparison tools, no hardware needed.

    python test_cmp_simulated.py            (about 1 minute)
    python -m pytest test_cmp_simulated.py

What it proves
  1. physics   a fixed fibre rotation preserves angles between SOPs but is NOT a constant
               additive offset (this is the fact-check of the original assumption).
  2. maths     the regression recovers the planted analyser axes and unit gain.
  3. bench     on a simulated bench (same optics model as the detector-calibration
               simulator) a correct fiberbench PASSES, and each planted fault is flagged
               AND attributed correctly:
                   gain   -> span error of the H detectors      -> NON-LINEAR distortion
                   offset -> unmodelled zero offset on A_H      -> LINEAR error (gain = 1 - offset)
                   drift  -> PAX-side fibre rotating 1.5 deg/min-> NOT CONSTANT
  4. hold      --mode hold + --fit-from measures the drift of the relation.
  5. paddles   the move/retry logic survives lost MOVE_COMPLETED messages.
"""

from __future__ import annotations

import json
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

import cmp_acquire
import cmp_analyze
import cmp_common as cm
import cmp_sim


def _rot(seed: int) -> np.ndarray:
    rng = np.random.default_rng(seed)
    q = rng.normal(size=4)
    q /= np.linalg.norm(q)
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _run(fault: str, tmp: Path, steps: int = 100, extra=(), name: str = "") -> dict:
    out = tmp / (name or fault)
    # --pool-factor 1: the scenario thresholds were tuned on the plain paddle-space sweep (the pre-scan only
    # shifts the sweep later in time, which matters for the drift scenario); the pre-scan has its own test.
    if "--pool-factor" not in extra:
        extra = ("--pool-factor", "1", *extra)
    cmp_acquire.main(["--simulate", "--sim-fault", fault, "--steps", str(steps), "--out-dir", str(out),
                      "--no-analyze", *extra])
    steps_csv = sorted(out.glob("cmp_*_steps.csv"))[-1]
    return _analyse(steps_csv)


def _analyse(steps_csv: Path) -> dict:
    cmp_analyze.main([str(steps_csv), "--no-log", "--no-plots"])
    return json.loads(Path(str(steps_csv)[:-len("_steps.csv")] + "_summary.json").read_text())


def _hints(summary: dict) -> list:
    return cmp_analyze.hints(summary, summary["thresholds"])


# ---------------------------------------------------------------------------
def test_rotation_is_not_an_offset():
    rng = np.random.default_rng(3)
    s = rng.normal(size=(200, 3))
    s /= np.linalg.norm(s, axis=1, keepdims=True)           # SOPs leaving the MPC320
    u = s @ _rot(1).T                                       # seen by instrument 1 (its own fibre)
    v = s @ _rot(2).T                                       # seen by instrument 2
    # (a) angles BETWEEN states are identical for both instruments ...
    ang_u = np.degrees(np.arccos(np.clip(np.sum(u[:-1] * u[1:], axis=1), -1, 1)))
    ang_v = np.degrees(np.arccos(np.clip(np.sum(v[:-1] * v[1:], axis=1), -1, 1)))
    assert np.max(np.abs(ang_u - ang_v)) < 1e-9
    # (b) ... but the component-wise difference is NOT constant
    for c in range(3):
        assert np.std(v[:, c] - u[:, c]) > 0.1, f"component {c} difference looks constant"
    # (c) a pure azimuth offset (rotation about s3) keeps ellipticity and shifts azimuth
    th = math.radians(20)
    Rz = np.array([[math.cos(th), -math.sin(th), 0], [math.sin(th), math.cos(th), 0], [0, 0, 1]])
    w = s @ Rz.T
    assert np.allclose(w[:, 2], s[:, 2])


def test_fit_recovers_axes():
    rng = np.random.default_rng(4)
    U = rng.normal(size=(150, 3))
    U /= np.linalg.norm(U, axis=1, keepdims=True)
    alpha = np.array([0.37, 0.66, 0.65]); alpha /= np.linalg.norm(alpha)
    y = U @ alpha + rng.normal(0, 0.003, 150)
    f = cm.fit_axis(U, y)
    assert np.linalg.norm(f["coef"] - alpha) < 0.01 and abs(f["gain"] - 1) < 0.01
    f2 = cm.fit_axis(U, 0.9 * y + 0.03, intercept=True)           # gain 0.9, offset 0.03
    assert abs(f2["gain"] - 0.9) < 0.01 and abs(f2["c0"] - 0.03) < 0.005


def test_coverage_flags_a_planar_sweep():
    rng = np.random.default_rng(5)
    ring = np.c_[np.cos(t := rng.uniform(0, 6.28, 100)), np.sin(t), np.zeros(100)]
    assert cm.coverage(ring)["min_eig"] < 0.01
    sph = rng.normal(size=(300, 3))
    assert cm.coverage(sph)["min_eig"] > 0.25


# ---------------------------------------------------------------------------
def test_bench_scenarios():
    with tempfile.TemporaryDirectory() as d:
        tmp = Path(d)
        truth = cmp_sim.make_rig("none")

        s = _run("none", tmp)
        assert s["verdict"] == "PASS", s["verdict"]
        assert np.linalg.norm(np.array(s["alpha"]) - truth.alpha_true) < 0.01
        assert np.linalg.norm(np.array(s["beta"]) - truth.beta_true) < 0.01
        assert s["naive"]["s1_diff_std"] > 20 * s["axes"]["s1"]["rms"]
        print("  none    : PASS, axes recovered, naive-offset std "
              f"{s['naive']['s1_diff_std']:.2f} vs rotation-model rms {s['axes']['s1']['rms']:.4f}")

        s = _run("gain", tmp)
        assert s["verdict"] in ("MARGINAL", "FAIL")
        h = _hints(s)
        assert any(x.startswith("NON-LINEAR") for x in h), h
        assert not any(x.startswith("NOT CONSTANT") for x in h), h
        print(f"  gain    : {s['verdict']}, flagged NON-LINEAR (span error)")

        s = _run("offset", tmp)
        a = s["axes"]["s1"]
        assert s["verdict"] == "FAIL"
        assert abs(a["gain"] - (1 - a["offset"])) < 0.02, "zero-offset fingerprint gain = 1 - offset"
        h = _hints(s)
        assert any(x.startswith("LINEAR") for x in h) and not any(x.startswith("NOT CONSTANT") for x in h), h
        print(f"  offset  : FAIL, flagged LINEAR error (gain {a['gain']:.3f}, offset {a['offset']:+.3f})")

        s = _run("drift", tmp)
        assert s["verdict"] == "FAIL"
        assert any(x.startswith("NOT CONSTANT") for x in _hints(s))
        print(f"  drift   : FAIL, axis moved {s['axes']['s1']['block_spread_deg']:.1f} deg between blocks")


def test_non_orthogonal_axes_cannot_hide():
    """A perfectly LINEAR fiberbench with non-orthogonal analysers has ~zero residual: only the
    angle between alpha and beta can reveal it, so it must be a check of its own."""
    with tempfile.TemporaryDirectory() as d:
        s = _run("ortho", Path(d))
        assert s["axes"]["s1"]["rms"] < 0.005 and s["axes"]["s3"]["rms"] < 0.005, "fit should be perfect"
        assert s["verdict"] == "MARGINAL", s["verdict"]
        assert any(c["name"] == "analyser axes orthogonal" and c["status"] == "WARN" for c in s["checks"])
        assert any(h.startswith("ANALYSER AXES NOT ORTHOGONAL") for h in _hints(s))
        print(f"  ortho   : MARGINAL, angle(alpha,beta) = {s['ab_angle_deg']:.1f} deg with rms "
              f"{s['axes']['s1']['rms']:.4f}")


def test_dropped_steps_are_not_hidden():
    """Marking 25 % of the steps unusable (e.g. clipped detector) must show up as a warning."""
    import csv
    with tempfile.TemporaryDirectory() as d:
        _run("none", Path(d), name="drop")
        steps_csv = sorted((Path(d) / "drop").glob("cmp_*_steps.csv"))[-1]
        with open(steps_csv, newline="", encoding="utf-8") as f:
            rd = csv.DictReader(f)
            fields, rows = rd.fieldnames, list(rd)
        for i, r in enumerate(rows):
            if i % 4 == 1:
                r["ok"], r["note"] = "0", "CLIPPED A_H"
        with open(steps_csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(rows)
        s = _analyse(steps_csv)
        chk = next(c for c in s["checks"] if c["name"] == "usable steps")
        assert chk["status"] == "WARN" and "clipped detector" in chk["value"], chk
        assert s["rows"]["reasons"]["clipped detector"] > 20
        print(f"  dropped : flagged -> {chk['value']}")


def test_noisy_bench_is_not_called_drifting():
    """Large random noise and NO drift must not be mistaken for 'the constant moved'."""
    with tempfile.TemporaryDirectory() as d:
        s = _run("none", Path(d), extra=["--sim-pax-noise-deg", "2.0", "--sim-fb-noise-v", "0.02"], name="noisy")
        a = s["axes"]["s1"]
        assert a["rms"] > 0.003, "the test bench should actually be noisy"
        assert not any(h.startswith("NOT CONSTANT") for h in _hints(s)), _hints(s)
        assert a["block_spread_excess_deg"] < 1.0, a["block_spread_excess_deg"]
        assert a["rms_over_floor"] < 3.0, f"residual should be noise-limited, rms/floor = {a['rms_over_floor']:.1f}"
        print(f"  noisy   : rms {a['rms']:.4f} (floor {a['floor']:.4f}), axis spread {a['block_spread_deg']:.2f} deg "
              f"raw / {a['block_spread_excess_deg']:.2f} beyond noise -> not called drift")


def test_hold_measures_relation_drift():
    with tempfile.TemporaryDirectory() as d:
        tmp = Path(d)
        sweep = _run("none", tmp)
        fit = next((tmp / "none").glob("*_summary.json"))
        drift = {}
        for fault in ("none", "drift"):
            out = tmp / f"hold_{fault}"
            cmp_acquire.main(["--simulate", "--sim-fault", fault, "--mode", "hold", "--minutes", "3",
                              "--out-dir", str(out), "--no-analyze"])
            steps_csv = sorted(out.glob("cmp_*_steps.csv"))[-1]
            cmp_analyze.main([str(steps_csv), "--fit-from", str(fit)])
            r = json.loads(Path(str(steps_csv)[:-len("_steps.csv")] + "_hold_summary.json").read_text())
            drift[fault] = max(abs(v["relative_drift_deg_per_min"]) for v in r["relation_drift"].values())
        assert drift["none"] < 0.05 and drift["drift"] > 0.2, drift
        print(f"  hold    : relation drift {drift['none']:.3f} deg/min (clean) vs {drift['drift']:.2f} (planted)")


def test_paddles_survive_lost_completions():
    import sim_hardware as sh
    sim = sh.make_sim("mpc")
    sim.mpc.lost_prob = 0.3                                # 30 % of MOVE_COMPLETED never arrive
    pad = cmp_acquire.Paddles(sim.mpc, 0.0, 160.0)
    pad.pos = list(sim.mpc.pos)
    rng = np.random.default_rng(6)
    for _ in range(60):
        target = rng.uniform(0, 160, 3)
        act, cmd = pad.goto(target)
        assert np.max(np.abs(np.array(act) - np.array(cmd))) < 0.3
    assert pad.lost_completions > 0, "the test did not exercise the retry path"
    print(f"  paddles : 60 moves, {pad.lost_completions} lost completions recovered")


def test_prescan_selects_even_sphere_coverage():
    with tempfile.TemporaryDirectory() as d:
        out = Path(d)
        cmp_acquire.main(["--simulate", "--steps", "40", "--pool-factor", "3", "--out-dir", str(out),
                          "--no-analyze", "--yes"])
        meta = json.loads(sorted(out.glob("cmp_*_meta.json"))[-1].read_text())
        info = meta["pool"]
        assert info["pool_n"] >= 100 and info["selected_n"] == 40, info
        assert info["coverage_selected"]["max_gap_deg"] <= info["coverage_first_n_of_pool"]["max_gap_deg"] + 1.0
        pool_csv = sorted(out.glob("cmp_*_pool.csv"))[-1]
        cols = cm.read_csv_columns(pool_csv)
        assert int(np.nansum(cols["in_sweep"])) >= 40
        print(f"  prescan : {info['pool_n']} pool states -> 40 selected, max gap "
              f"{info['coverage_first_n_of_pool']['max_gap_deg']:.0f} -> {info['coverage_selected']['max_gap_deg']:.0f} deg")


def test_select_even_beats_clustered_pool():
    rng = np.random.default_rng(0)
    U = cm.unit_rows(rng.normal(size=(450, 3)) * np.array([1, 1, 0.35]) + np.array([0.5, 0, 0]))
    idx = cm.select_even(U, 120, visited=np.array([[1.0, 0.0, 0.0]]))
    assert len(set(idx)) == 120
    assert cm.coverage(U[idx])["max_gap_deg"] < cm.coverage(U[:120])["max_gap_deg"]


class _FakePc:
    """MPC320 whose status requests fail `fail` times (a controller that goes quiet)."""
    COUNTS_PER_DEG = 1370.0 / 170.0

    def __init__(self, fail=0):
        self.fail, self.calls, self.pos = fail, 0, [80.0, 80.0, 80.0]
        self._t = type("T", (), {"clear": lambda self: None})()

    def positions(self):
        self.calls += 1
        if self.fail > 0:
            self.fail -= 1
            raise cmp_acquire.AptError("no reply to MOT_REQ_USTATUSUPDATE")
        return {i + 1: p for i, p in enumerate(self.pos)}

    def move_all(self, moves, **kw):
        for n, a in moves.items():
            self.pos[n - 1] = a
        return {n: type("S", (), {"position_deg": a})() for n, a in moves.items()}


def test_paddles_need_no_status_request_and_recover_from_silence():
    pc = _FakePc()
    pad = cmp_acquire.Paddles(pc, 0.0, 160.0, sleep=lambda s: None)
    pad.pos = [80.0, 80.0, 80.0]
    act, _ = pad.goto([10.0, 20.0, 30.0])
    assert pc.calls == 0, "a normal move must not need a status round trip (the controller may ignore it)"
    assert max(abs(a - b) for a, b in zip(act, (10.0, 20.0, 30.0))) < 0.2
    pc.fail = 1                                            # one silent probe: flush/wait/retry recovers
    assert pad.recover() and pad.reopened == 0
    pc.fail = 99                                           # dead: must re-open the port
    fresh = _FakePc()
    pad.reopen = lambda: fresh
    assert pad.recover() and pad.reopened == 1 and pad.pc is fresh
    pad2 = cmp_acquire.Paddles(_FakePc(fail=99), 0.0, 160.0, sleep=lambda s: None)
    assert pad2.recover() is False                         # nothing to re-open with: reports failure


class _StalePc(_FakePc):
    """Real MPC320 behaviour: MOVE_COMPLETED carries the position from BEFORE the move."""

    def move_all(self, moves, **kw):
        before = list(self.pos)
        for n, a in moves.items():
            self.pos[n - 1] = a
        return {n: type("S", (), {"position_deg": before[n - 1]})() for n, a in moves.items()}

    @property
    def paddle(self):
        outer = self

        class _One:
            def __init__(self, n):
                self.n = n

            def move_to(self, a):
                before = outer.pos[self.n - 1]
                outer.pos[self.n - 1] = a
                return type("S", (), {"position_deg": before})()
        return {1: _One(1), 2: _One(2), 3: _One(3)}


def test_paddle_bookkeeping_ignores_stale_move_completed():
    pc = _StalePc()
    pad = cmp_acquire.Paddles(pc, 0.0, 160.0, sleep=lambda s: None)
    pad.pos = list(pc.pos)
    # the last target repeats a position from two moves earlier: a stale bookkeeping would skip a needed move
    for t in ([10.0, 20.0, 30.0], [10.0, 50.0, 30.0], [80.0, 80.0, 80.0], [10.0, 20.0, 30.0]):
        act, cmd = pad.goto(t)
        assert max(abs(a - c) for a, c in zip(act, cmd)) < 0.2, (act, cmd)
        assert max(abs(a - c) for a, c in zip(pc.pos, cmd)) < 0.2, ("physical position", pc.pos, cmd)
    assert pc.calls == 0


def main() -> int:
    tests =[v for k, v in sorted(globals().items()) if k.startswith("test_") and callable(v)]
    failed = 0
    for t in tests:
        print(f"{t.__name__} ...")
        try:
            t()
            print("  ok")
        except Exception as exc:                                    # noqa: BLE001
            import traceback
            traceback.print_exc()
            print(f"  FAILED: {exc!r}")
            failed += 1
    print(f"\n{len(tests) - failed}/{len(tests)} tests passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
