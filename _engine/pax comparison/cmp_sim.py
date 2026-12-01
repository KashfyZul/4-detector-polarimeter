"""
cmp_sim.py -- software model of the whole comparison bench, for --simulate runs
and for test_cmp_simulated.py.

Re-uses sim_hardware.py (the scope + MPC320 + fiberbench optics model of the
detector-calibration scripts) and adds a PAX1000 that looks at the SAME light
through its own fixed fibre rotation R_pax:

        u_pax(t) = R_pax(t) . s_true(t)          (+ small angular noise)

The fiberbench's analyser axes in the bench model are sim_hardware.SimBench.A_AXIS
(arm A -> s1) and B_AXIS (arm B -> s3), so the TRUE regression vectors are

        alpha_true = R_pax . A_AXIS        beta_true = R_pax . B_AXIS

and the analysis must recover them.  Faults that can be injected:

    none     everything correct                               -> expect PASS
    gain     the H detectors' calibrated span is wrong by +x  -> s1/s3 non-linear
    offset   a zero offset on one detector (dark not removed) -> intercept / bias
    drift    the PAX-side fibre slowly rotates (deg/min)       -> "constant" is not
    ortho    the two fiberbench analyser axes are not orthogonal (a perfect LINEAR fit, so only
             the angle between alpha and beta betrays it)
"""

from __future__ import annotations

import math
from types import SimpleNamespace
from typing import Dict

import numpy as np

import cmp_common as cm
from cmp_common import KEYS, config

import sim_hardware as sh                                   # noqa: E402  (detector calibration/)
from pax1000 import Polarimeter, Sample, stokes_to_angles   # noqa: E402


def rotation(axis, angle_deg: float) -> np.ndarray:
    """Rodrigues rotation matrix."""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    t = math.radians(angle_deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * (K @ K)


class SimPax:
    """The subset of pax1000.Polarimeter that cmp_acquire.py uses."""

    average_of = staticmethod(Polarimeter.average_of)
    idn = "THORLABS,PAX1000IR2 SIMULATED,000000,0.0"
    calibration_date = "simulated"
    external_power_connected = True

    def __init__(self, bench, clock, R0: np.ndarray, *, noise_deg: float = 0.15,
                 period: float = 0.02, drift_deg_min: float = 0.0,
                 drift_axis=(0.2, 0.9, -0.3), seed: int = 5):
        self.bench, self.clock, self.R0 = bench, clock, R0
        self.noise_rad = math.radians(noise_deg)
        self.period = period
        self.drift_deg_s = drift_deg_min / 60.0
        self.drift_axis = drift_axis
        self.seed = seed
        self.mode = "H512"
        self.wavelength_nm = 1550.0
        self.rotation = False
        self._last_key = None

    def R_at(self, t: float) -> np.ndarray:
        if self.drift_deg_s == 0.0:
            return self.R0
        return rotation(self.drift_axis, self.drift_deg_s * t) @ self.R0

    # ---- Polarimeter API subset -------------------------------------------
    def latest(self) -> Sample:
        k = int(self.clock.now() // self.period)
        t = k * self.period
        s = np.array(self.bench.stokes(self.bench.params_at(max(0.0, t - 0.5 * self.period)), t))
        rng = np.random.default_rng((self.seed, k))
        u = self.R_at(t) @ s + rng.normal(0.0, self.noise_rad / math.sqrt(2.0), 3)
        u = u / np.linalg.norm(u)
        az, el = stokes_to_angles(*u)
        dop = 0.995 + rng.normal(0.0, 0.001)
        power = 5e-6 * (1.0 + rng.normal(0.0, 0.003))
        return Sample(k, t, 1, 1 << 9, 8, -0.2, 0.2, self.period, 0.0, az, el, dop, power)

    def measure(self, timeout: float = 5.0, *, fresh: bool = True, require_ok: bool = False,
                allow_invalid: bool = False, poll: float = 0.005, after=None) -> Sample:
        ref = after if after is not None else self._last_key
        while True:
            s = self.latest()
            if ref is None or s.key != ref:
                self._last_key = s.key
                return s
            self.clock.sleep(self.period)                    # virtual time, not wall time

    def start(self, wavelength_nm=None, *, mode=None, sample_rate_hz=None, autorange=True,
              wait=True, timeout=15.0):
        if wavelength_nm is not None:
            self.wavelength_nm = wavelength_nm
        if mode is not None:
            self.mode = mode
        self.rotation = True
        return self.measure()

    def stop(self):
        self.rotation = False
        return self

    def close(self, stop_motor: bool = True) -> None:
        pass

    @property
    def sample_rate_hz(self) -> float:
        return 1.0 / self.period

    def state(self) -> Dict[str, object]:
        return {"idn": self.idn, "wavelength_nm": self.wavelength_nm, "mode": self.mode,
                "simulated": True}


def make_rig(fault: str = "none", *, seed: int = 1, pax_noise_deg: float = 0.15,
             fb_noise_v: float = 0.0008, gain_err: float = 0.08, offset_v: float = 0.3,
             drift_deg_min: float = 1.5, common_drift_deg_s: float = 0.05) -> SimpleNamespace:
    """Build scope + MPC320 + PAX sharing one physical model.

    Also overwrites config.CH with the bench's TRUE calibration (so 'none' is a
    perfectly calibrated fiberbench) and then applies the requested fault.
    """
    if fault not in ("none", "gain", "offset", "drift", "ortho"):
        raise ValueError(f"unknown fault {fault!r}")
    sim = sh.make_sim("mpc", seed=seed, drift_deg_s=common_drift_deg_s)
    bench = sim.bench
    bench.noise_v = fb_noise_v
    truth = bench.truth()

    for k in KEYS:                                           # perfect calibration
        c = config.CH[k]
        c.v_max, c.v_min = truth[k]
        c.v_dark_bg = bench.DARK[k] + bench.BG[k]
        c.v_dark_tr = bench.DARK[k]
    config.S3_SIGN = +1
    import calibration
    calibration.clear_session_offsets()

    if fault == "gain":                                      # H-detector span mis-calibrated
        for k in ("A_H", "B_H"):
            c = config.CH[k]
            c.v_max = c.v_min + (c.v_max - c.v_min) * (1.0 + gain_err)
    elif fault == "offset":                                  # unmodelled zero shift, one detector
        bench.DARK = dict(bench.DARK)                        # instance copy (class dict is shared)
        bench.DARK["A_H"] += offset_v
    elif fault == "ortho":                                   # arm-B analyser strongly tilted toward s1:
        b = np.array([0.25, 0.04, 0.97])                     # a.b ~ 0.27 (angle ~74 deg).  The fit is
        bench.B_AXIS = tuple(b / np.linalg.norm(b))          # still PERFECTLY linear: only angle(alpha,
                                                             # beta) can reveal it

    R0 = rotation((0.3, -0.5, 0.8), 70.0)
    pax = SimPax(bench, sim.clock, R0, noise_deg=pax_noise_deg,
                 drift_deg_min=drift_deg_min if fault == "drift" else 0.0)
    return SimpleNamespace(
        sim=sim, clock=sim.clock, scope=sim.scope, mpc=sim.mpc, pax=pax, bench=bench, fault=fault,
        alpha_true=R0 @ np.asarray(bench.A_AXIS), beta_true=R0 @ np.asarray(bench.B_AXIS))
