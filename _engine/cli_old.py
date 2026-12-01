"""Prompts and the measurement loop."""

import sys

import config
from calibration import show_calibration
from stokes import stokes
from report import report
from logger import log_row
import sphere as sphere_mod
import validate
import time

from mp720681 import Oscilloscope
import json


BANNER = """
================================================================
  4-Detector Polarimeter  ->  S0, s1, s3  ->  Poincare sphere
  arm A = Top/Left (no QWP)      arm B = Right/Bottom (QWP)
  commands:  c = calibration   p = toggle plot
             v = validate signs    q = quit
================================================================"""


def ask(port: str) -> float:
    c = config.CH[port]
    while True:
        raw = input(f"   {port:4s} [{c.name:<6s} {c.port[:5]}]  V = ").strip()
        low = raw.lower()
        if low in ("q", "quit", "exit"):
            raise KeyboardInterrupt
        if low == "c":
            show_calibration(); continue
        if low == "v":
            validate.run(); continue
        if low == "p":
            config.AUTO_PLOT = not config.AUTO_PLOT   # module attr, stays live
            print(f"     -> plotting {'ON' if config.AUTO_PLOT else 'OFF'}")
            continue
        try:
            return float(raw)
        except ValueError:
            print("     -> enter a number, or 'c' / 'p' / 'v' / 'q'")


# def get_voltage(port: str) -> float:
#     c = config.CH[port]
#     with Oscilloscope.connect(probe_rate=1.0) as scope:
#         scope.quick_setup(1, scale=5.0, timebase=1e-3, coupling="DC")
#         # while True:
#         #     try:
#         return scope.measure.vavg(c.channel_num)
#             # except: 
                
def get_voltage(port: str, *, retries: int = 5,
                delay: float = 0.5) -> float:
    """Read the average DC voltage on the channel mapped to `port`."""
    c = config.CH[port]
    ch = c.channel_num

    with Oscilloscope.connect(probe_rate=1.0) as scope:
        # NOTE: quick_setup must target the SAME channel you measure
        scope.quick_setup(ch, scale=5.0, timebase=1e-3, coupling="DC")

        last_error = None
        for attempt in range(retries):
            try:
                value = scope.measure.vavg(ch)
            except (ScopeError, pyvisa.errors.VisaIOError, OSError) as exc:
                last_error = exc
                scope.clear()                 # flush a desynced buffer
                time.sleep(delay)
                continue

            if value is None:                 # blank reply or 9.9e36
                last_error = ValueError("measurement not calculable")
                time.sleep(delay)
                continue

            if scope.measure.is_overflowing:  # clipped -> number is garbage
                raise ValueError(
                    f"{port}: signal exceeds the "
                    f"{scope.ch[ch].max_measurable:.2f} V window at "
                    f"{scope.ch[ch].scale} V/div -- increase the scale."
                )

            return value

        raise ScopeError(
            f"{port}: no valid reading on CH{ch} after {retries} attempts "
            f"(last: {last_error})"
        )

def _refresh(plot, pause: float = 0.2) -> None:
    """Let matplotlib process GUI events before we block on input()."""
    try:
        import matplotlib.pyplot as plt
        plt.pause(pause)
    except Exception:
        pass


def run() -> None:
    print(BANNER)
    if not sphere_mod.AVAILABLE:
        print("\n  NOTE: numpy/matplotlib not found -- text report only.")
        print("        pip install numpy matplotlib   to enable plotting.")
    show_calibration()

    plot = sphere_mod.SpherePlot() if sphere_mod.AVAILABLE else None
    shot = 0

    def finish(message: str = "done.") -> None:
        """Single cleanup path -- used by 'q', Ctrl-C and EOF alike."""
        print(f"\n\n  {message}")
        if config.LOG_CSV:
            print(f"  log written to {config.LOG_CSV}")
        if plot:
            plot.finish()
        print()

    try:
        while True:
            try:
                shot += 1
                print(f"\n--- measurement {shot} "
                      "---------------------------------------------")
                readings = {k: get_voltage(k) for k in config.ORDER}
                r = stokes(readings)
                report(r)
                log_row(readings, r)
                if plot and config.AUTO_PLOT:
                    plot.add(r)
                    _refresh(plot)          # keep the figure responsive
            except ValueError as e:
                print(f"\n  ERROR: {e}")

            # ---- wait for the user before the next shot ----
            try:
                answer = input("\n  [ENTER] next measurement   "
                               "[q] quit > ").strip().lower()
            except EOFError:                # piped stdin / closed terminal
                finish("input closed.")
                return

            if answer in ("q", "quit", "exit"):
                finish()
                return

    except KeyboardInterrupt:
        finish()
        sys.exit(0)



# def run() -> None:
#     print(BANNER)
#     if not sphere_mod.AVAILABLE:
#         print("\n  NOTE: numpy/matplotlib not found -- text report only.")
#         print("        pip install numpy matplotlib   to enable plotting.")
#     show_calibration()

#     plot = sphere_mod.SpherePlot() if sphere_mod.AVAILABLE else None
#     shot = 0
#     while True:
#         try:
#             shot += 1
#             print(f"\n--- measurement {shot} "
#                   "---------------------------------------------")
#             readings = {k: get_voltage(k) for k in config.ORDER}
#             r = stokes(readings)
#             report(r)
#             log_row(readings, r)
#             if plot and config.AUTO_PLOT:
#                 plot.add(r)
#         except KeyboardInterrupt:
#             print("\n\n  done.")
#             if config.LOG_CSV:
#                 print(f"  log written to {config.LOG_CSV}\n")
#             if plot:
#                 plot.finish()
#             sys.exit(0)
#         except ValueError as e:
#             print(f"\n  ERROR: {e}")
