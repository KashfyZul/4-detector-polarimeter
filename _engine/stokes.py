"""Voltages -> normalised Stokes parameters and derived quantities."""

import math

import config
from calibration import normalise


def stokes(readings: dict) -> dict:
    """readings: {"A_H": V, "A_V": V, "B_H": V, "B_V": V} in volts.

    Returns a dict with:
      n        per-port normalised fractions
      sumA     arm A total  (~1.000 at calibration power)
      sumB     arm B total
      S0       mean arm power, calibration units
      s1       (Top - Left)   / sumA     H/V imbalance
      s3       (Bottom-Right) / sumB     circular imbalance, sign per config
      rho      sqrt(s1^2 + s3^2)         DOP LOWER BOUND
      y_max    |s2| if the light were fully polarised
      arc_deg  half-angle of the surface locus = arccos(rho)
               0 deg  -> state fully determined
               90 deg -> half a great circle, i.e. no information
      chi      ellipticity, deg   (unambiguous -- depends only on s3)
      psi      azimuth, deg       (sign AMBIGUOUS -- +psi and -psi both fit)
    """
    n = {k: normalise(readings[k], config.CH[k]) for k in config.ORDER}

    sumA = n["A_H"] + n["A_V"]
    sumB = n["B_H"] + n["B_V"]
    if sumA <= 0 or sumB <= 0:
        raise ValueError("Non-positive arm total -- check darks / inputs.")

    s1 = (n["A_H"] - n["A_V"]) / sumA                        # Top    - Left
    s3 = config.S3_SIGN * (n["B_V"] - n["B_H"]) / sumB       # Bottom - Right
    S0 = 0.5 * (sumA + sumB)

    rho     = math.hypot(s1, s3)
    y_max   = math.sqrt(max(0.0, 1.0 - rho * rho))
    arc_deg = math.degrees(math.acos(max(-1.0, min(1.0, rho))))
    chi     = 0.5 * math.degrees(math.asin(max(-1.0, min(1.0, s3))))
    psi     = 0.5 * math.degrees(math.atan2(y_max, s1))

    return dict(n=n, sumA=sumA, sumB=sumB, S0=S0, s1=s1, s3=s3,
                rho=rho, y_max=y_max, arc_deg=arc_deg, chi=chi, psi=psi)


def vertical_fraction(s1: float) -> float:
    """Fraction of total power in the vertical eigenstate."""
    return (1.0 - s1) / 2.0


def classify(s1: float, s3: float, rho: float) -> str:
    if abs(s3) > 0.9:
        return "near-circular (" + ("right" if s3 > 0 else "left") + ")"
    if abs(s1) > 0.9:
        return "near-linear " + ("horizontal" if s1 > 0 else "vertical")
    if rho < 0.1:
        return "DEGENERATE: 45/135 linear, or unpolarised -- indistinguishable"
    return "elliptical / mixed"
