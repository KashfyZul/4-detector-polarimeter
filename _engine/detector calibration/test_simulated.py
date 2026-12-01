#!/usr/bin/env python3
"""
test_simulated.py -- self-check of the calibration scripts against the software
bench model (sim_hardware.py), where the TRUE extremes are known.

    python test_simulated.py

Runs cal_mpc320 and cal_manual in --simulate mode, reads the CSV they wrote and
compares with ground truth.  Passing means the search logic, the stale-read
guard, the median filter and the CSV plumbing all work.  It says nothing about
your real hardware -- for that, do a first run with the real scripts and look
at the CHECKS block.
"""

import contextlib
import csv
import io
import sys
import tempfile
from pathlib import Path

import cal_common as cc
import cal_manual
import cal_mpc320
import sim_hardware


def run(main, tmp: Path):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rc = main(["--simulate", "--out-dir", str(tmp)])
    text = buf.getvalue()
    rows = list(csv.DictReader(open(tmp / "detector_calibration_results.csv")))
    return rc, text, rows[-4:]


def main() -> int:
    truth = sim_hardware.make_sim("mpc").bench.truth()
    failures = 0
    for name, entry in (("mpc320", cal_mpc320.main), ("manual", cal_manual.main)):
        with tempfile.TemporaryDirectory() as d:
            rc, text, rows = run(entry, Path(d))
        dur = [ln for ln in text.splitlines() if "duration" in ln]
        print(f"\n{name}: exit {rc};  {dur[-1].strip() if dur else ''}")
        print(f"  {'det':<4}{'max found':>11}{'true':>9}{'err':>8}   "
              f"{'min found':>10}{'true':>9}{'err mV':>8}")
        for r in rows:
            k = r["key"]
            vmax, vmin = float(r["v_max"]), float(r["v_min"])
            tmax, tmin = truth[k]
            ok_max = abs(vmax - tmax) <= 0.005 * tmax
            ok_min = abs(vmin - tmin) <= max(0.004, 0.25 * tmin)
            failures += (not ok_max) + (not ok_min)
            print(f"  {k:<4}{vmax:>11.4f}{tmax:>9.4f}{100*(vmax-tmax)/tmax:>+7.2f}%"
                  f"{vmin:>12.5f}{tmin:>9.5f}{1e3*(vmin-tmin):>+8.1f}"
                  f"   {'ok' if ok_max and ok_min else 'FAIL'}")
    print("\n" + ("ALL PASSED" if not failures else f"{failures} check(s) FAILED"))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
