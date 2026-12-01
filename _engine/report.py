"""Terminal report and sanity warnings."""

import os
import sys

import config
from calibration import background_share
from stokes import vertical_fraction, classify


# ===========================================================================
#  ANSI colour support
# ===========================================================================

def _colour_enabled() -> bool:
    """Colour only when writing to a real terminal and not disabled."""
    if os.environ.get("NO_COLOR") is not None:
        return False
    if os.environ.get("FORCE_COLOR"):
        return True
    if not hasattr(sys.stdout, "isatty") or not sys.stdout.isatty():
        return False
    if sys.platform == "win32":
        try:                                  # enable VT100 on Windows 10+
            import ctypes
            k = ctypes.windll.kernel32
            k.SetConsoleMode(k.GetStdHandle(-11), 7)
        except Exception:
            return False
    return True


_ON = _colour_enabled()

_CODES = {
    "reset":   "\033[0m",
    "bold":    "\033[1m",
    "dim":     "\033[2m",
    "red":     "\033[31m",
    "green":   "\033[32m",
    "yellow":  "\033[33m",
    "blue":    "\033[34m",
    "magenta": "\033[35m",
    "cyan":    "\033[36m",
    "white":   "\033[37m",
    "bred":    "\033[91m",
    "bgreen":  "\033[92m",
    "byellow": "\033[93m",
    "bblue":   "\033[94m",
    "bmag":    "\033[95m",
    "bcyan":   "\033[96m",
}


def c(text, *styles) -> str:
    """Wrap text in ANSI styles.  Pad BEFORE calling so widths stay right."""
    if not _ON or not styles:
        return text
    prefix = "".join(_CODES.get(s, "") for s in styles)
    return f"{prefix}{text}{_CODES['reset']}"


def _head(title: str, width: int = 60) -> None:
    print("\n  " + c(title, "bold", "bcyan"))
    print("  " + c("-" * width, "dim"))


def _val_colour(value: float, lo: float, hi: float, margin: float = 0.0):
    """green inside [lo,hi], yellow just outside, red well outside."""
    if lo <= value <= hi:
        return ("bgreen",)
    if lo - margin <= value <= hi + margin:
        return ("byellow",)
    return ("bred",)


def _signed_colour(value: float, strong: float = 0.9):
    """Bright for a decisive value, dim-cyan for a middling one."""
    if abs(value) >= strong:
        return ("bold", "bgreen" if value > 0 else "bmag")
    if abs(value) >= 0.1:
        return ("bcyan",)
    return ("dim", "white")


# ===========================================================================
#  Report sections
# ===========================================================================

def _bar(value: float, width: int = 26) -> str:
    return "#" * int(round(max(0.0, min(1.0, value)) * width))


def print_ports(r: dict) -> None:
    _head("Normalised port fractions")
    for key in config.ORDER:
        ch, n = config.CH[key], r["n"][key]
        arm_style = "bblue" if key.startswith("A") else "bmag"
        bar = f"{_bar(n):<26s}"
        if n >= 0.66:
            bar_style = ("bgreen",)
        elif n >= 0.33:
            bar_style = ("byellow",)
        else:
            bar_style = ("bcyan",)
        print("   "
              + c(f"{key:4s}", "bold", arm_style) + " "
              + c(f"{ch.name:<7s}", "white")
              + c(f"{ch.port[:5]:<7s}", "dim")
              + c("n = ", "dim")
              + c(f"{n:+7.4f}", *_val_colour(n, 0.0, 1.0,
                                             config.WARN_N_MARGIN))
              + "  |" + c(bar, *bar_style) + "|")
    print("\n   "
          + c("arm A total : ", "dim") + c(f"{r['sumA']:7.4f}", "bblue")
          + "      "
          + c("arm B total : ", "dim") + c(f"{r['sumB']:7.4f}", "bmag"))


def print_power(r: dict) -> None:
    S0 = r["S0"]
    _head("Total power")
    print("   " + c("S0 = ", "dim")
          + c(f"{S0:7.4f}", *_val_colour(S0, 0.98, 1.02,
                                         config.WARN_POWER_DRIFT))
          + c("   (calibration units; 1.000 = source at "
              "calibration power)", "dim"))
    if abs(S0 - 1.0) > 0.02:
        style = "bred" if abs(S0 - 1.0) > config.WARN_POWER_DRIFT else "byellow"
        print("        " + c(f"-> source is at {100 * S0:.1f}% of "
                             "calibration power", style))


def print_state(r: dict) -> None:
    s1, s3 = r["s1"], r["s3"]
    _head("Polarization state   [normalised Stokes, s_i = S_i / S0]")
    print(c("        value      meaning at +1          meaning at -1", "dim"))
    print("   " + c("s1 = ", "bold")
          + c(f"{s1:+7.4f}", *_signed_colour(s1))
          + "   " + c("all horizontal", "bgreen")
          + "         " + c("all vertical", "bmag"))
    print("   " + c("s2 = ", "bold") + c("  n/a  ", "dim")
          + "   " + c("(45 deg linear)", "dim")
          + "        " + c("(135 deg linear)", "dim")
          + "   " + c("<- NOT MEASURABLE", "bold", "byellow"))
    print("   " + c("s3 = ", "bold")
          + c(f"{s3:+7.4f}", *_signed_colour(s3))
          + "   " + c("right circular", "bgreen")
          + "         " + c("left circular", "bmag"))
    print("\n   " + c("state vector  s = ", "dim")
          + c("(1.0000, ", "bcyan")
          + c(f"{s1:+.4f}", *_signed_colour(s1))
          + c(",  n/a , ", "bcyan")
          + c(f"{s3:+.4f}", *_signed_colour(s3))
          + c(")", "bcyan"))


def print_derived(r: dict) -> None:
    f_v = vertical_fraction(r["s1"])
    rho, arc = r["rho"], r["arc_deg"]
    _head("Derived")

    print("   " + c("vertical power fraction  f_V = ", "dim")
          + c(f"{f_v:6.4f}", "bold", "bcyan")
          + "   " + c(f"({100*f_v:5.1f} %)", "bcyan"))

    rho_style = ("bgreen",) if rho > 0.9 else \
                ("byellow",) if rho > 0.5 else ("bred",)
    print("   " + c("DOP lower bound              >= ", "dim")
          + c(f"{rho:6.4f}", *rho_style))

    print("   " + c("ellipticity              chi = ", "dim")
          + c(f"{r['chi']:+6.2f}", "bold", "bcyan")
          + c(" deg   ", "dim") + c("(unambiguous)", "dim"))

    print("   " + c("azimuth                  psi = ", "dim")
          + c(f"{r['psi']:+6.2f}", "bold", "bcyan")
          + c(" deg  OR  ", "dim")
          + c(f"{-r['psi']:+6.2f}", "bold", "bcyan")
          + c(" deg   ", "dim") + c("(sign unknown)", "byellow"))

    print("   " + c("|s2| if fully polarised      =  ", "dim")
          + c(f"{r['y_max']:6.4f}", "bcyan"))

    arc_style = ("bgreen",) if arc < 20 else \
                ("byellow",) if arc < 60 else ("bred",)
    print("   " + c("surface locus half-angle     =  ", "dim")
          + c(f"{arc:5.1f}", *arc_style)
          + c(" deg   ", "dim")
          + c("(0 = point, 90 = no info)", "dim"))

    label = classify(r["s1"], r["s3"], rho)
    if label.startswith("DEGENERATE"):
        label_style = ("bold", "bred")
    elif label.startswith("near"):
        label_style = ("bold", "bgreen")
    else:
        label_style = ("bold", "byellow")
    print("   " + c("likely state                 :  ", "dim")
          + c(label, *label_style))


def collect_warnings(r: dict) -> list:
    w = []
    s1, s3 = r["s1"], r["s3"]

    if s1 * s1 + s3 * s3 > 1.0 + 1e-6:
        w.append("s1^2 + s3^2 > 1 -- UNPHYSICAL. Check darks and that "
                 "max/min were taken at the same gain and source power.")

    mean_arm = 0.5 * (r["sumA"] + r["sumB"])
    rel = abs(r["sumA"] - r["sumB"]) / mean_arm
    if rel > config.WARN_ARM_MISMATCH:
        w.append(f"Arm totals differ by {100*rel:.1f}% -- expect ~0. "
                 "Suspect misalignment, clipping, or a stale max/min.")

    for key in config.ORDER:
        n = r["n"][key]
        m = config.WARN_N_MARGIN
        if not (-m <= n <= 1.0 + m):
            w.append(f"{key} ({config.CH[key].name}) = {n:+.4f}, outside "
                     "[0,1] -- reading lies beyond its calibrated span.")

    if abs(r["S0"] - 1.0) > config.WARN_POWER_DRIFT:
        w.append(f"Mean arm power is {r['S0']:.3f} of calibration -- source "
                 "has drifted. s1/s3 remain valid (they are ratios).")

    for key in config.ORDER:
        bg = background_share(config.CH[key])
        if bg > config.WARN_BG_SHARE:
            w.append(f"{key} ({config.CH[key].name}) null is {100*bg:.0f}% "
                     "stray light -- its extinction figure reflects the room, "
                     "not the PBS.")
    return w


def report(r: dict) -> None:
    print_ports(r)
    print_power(r)
    print_state(r)
    print_derived(r)
    warnings = collect_warnings(r)
    if warnings:
        print("\n  " + c("!! WARNINGS", "bold", "bred"))
        for msg in warnings:
            print("   " + c("- ", "bred") + c(msg, "byellow"))
