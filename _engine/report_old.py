"""Terminal report and sanity warnings."""

import config
from calibration import background_share
from stokes import vertical_fraction, classify


def _bar(value: float, width: int = 26) -> str:
    return "#" * int(round(max(0.0, min(1.0, value)) * width))


def print_ports(r: dict) -> None:
    print("\n  Normalised port fractions")
    print("  " + "-" * 60)
    for key in config.ORDER:
        c, n = config.CH[key], r["n"][key]
        print(f"   {key:4s} {c.name:<7s}{c.port[:5]:<7s} n = {n:+7.4f}  "
              f"|{_bar(n):<26s}|")
    print(f"\n   arm A total : {r['sumA']:7.4f}      "
          f"arm B total : {r['sumB']:7.4f}")


def print_power(r: dict) -> None:
    S0 = r["S0"]
    print("\n  Total power")
    print("  " + "-" * 60)
    print(f"   S0 = {S0:7.4f}   (calibration units; 1.000 = source at "
          "calibration power)")
    if abs(S0 - 1.0) > 0.02:
        print(f"        -> source is at {100 * S0:.1f}% of calibration power")


def print_state(r: dict) -> None:
    s1, s3 = r["s1"], r["s3"]
    print("\n  Polarization state   [normalised Stokes, s_i = S_i / S0]")
    print("  " + "-" * 60)
    print( "        value      meaning at +1          meaning at -1")
    print(f"   s1 = {s1:+7.4f}   all horizontal         all vertical")
    print( "   s2 =   n/a     (45 deg linear)        (135 deg linear)"
           "   <- NOT MEASURABLE")
    print(f"   s3 = {s3:+7.4f}   right circular         left circular")
    print(f"\n   state vector  s = (1.0000, {s1:+.4f},  n/a , {s3:+.4f})")


def print_derived(r: dict) -> None:
    f_v = vertical_fraction(r["s1"])
    print("\n  Derived")
    print("  " + "-" * 60)
    print(f"   vertical power fraction  f_V = {f_v:6.4f}   ({100*f_v:5.1f} %)")
    print(f"   DOP lower bound              >= {r['rho']:6.4f}")
    print(f"   ellipticity              chi = {r['chi']:+6.2f} deg   "
          "(unambiguous)")
    print(f"   azimuth                  psi = {r['psi']:+6.2f} deg  OR  "
          f"{-r['psi']:+6.2f} deg   (sign unknown)")
    print(f"   |s2| if fully polarised      =  {r['y_max']:6.4f}")
    print(f"   surface locus half-angle     =  {r['arc_deg']:5.1f} deg   "
          "(0 = point, 90 = no info)")
    print(f"   likely state                 :  "
          f"{classify(r['s1'], r['s3'], r['rho'])}")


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
        print("\n  !! WARNINGS")
        for msg in warnings:
            print(f"   - {msg}")
