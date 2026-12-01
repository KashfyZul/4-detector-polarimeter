"""Append each measurement to CSV: raw volts + normalised + derived.

Column headers are DERIVED FROM config.CH, so they track the port -> detector
mapping automatically.  Hardcoding them (as rev 1 did) silently mislabels
every row after an arm swap.
"""

import csv
import os
from datetime import datetime

import config

_DERIVED = ["S0", "s1", "s3", "DOP_min", "s2_max", "arc_deg",
            "chi_deg", "psi_deg"]


def _header() -> list:
    """timestamp | raw volts (named by detector) | normalised | derived."""
    volts = [f"V_{config.CH[k].name}" for k in config.ORDER]
    norm  = [f"n_{k}" for k in config.ORDER]
    return ["timestamp"] + volts + norm + _DERIVED


def _check_header(path: str, header: list) -> None:
    """Warn if an existing log was written under a different port mapping."""
    try:
        with open(path, newline="") as f:
            existing = next(csv.reader(f), None)
    except (OSError, StopIteration):
        return
    if existing and existing != header:
        print(f"\n  !! WARNING: {path} was written with a different column")
        print( "     layout (the detector mapping has changed since).")
        print(f"     existing: {','.join(existing[:5])}...")
        print(f"     current : {','.join(header[:5])}...")
        print( "     Rename or archive the old file to avoid mixing rows.\n")


def log_row(readings: dict, r: dict) -> None:
    """Raw voltages are logged so data survives a later recalibration."""
    if not config.LOG_CSV:
        return

    header = _header()
    new = not os.path.exists(config.LOG_CSV)
    if not new:
        _check_header(config.LOG_CSV, header)

    with open(config.LOG_CSV, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(header)
        n = r["n"]
        w.writerow(
            [datetime.now().isoformat(timespec="seconds")]
            + [readings[k] for k in config.ORDER]
            + [f"{n[k]:.6f}" for k in config.ORDER]
            + [f"{r['S0']:.6f}", f"{r['s1']:.6f}", f"{r['s3']:.6f}",
               f"{r['rho']:.6f}", f"{r['y_max']:.6f}", f"{r['arc_deg']:.2f}",
               f"{r['chi']:.3f}", f"{r['psi']:.3f}"]
        )
