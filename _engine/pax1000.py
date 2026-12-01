"""
pax1000.py -- Pythonic driver for the Thorlabs PAX1000 series polarimeters
(PAX1000VIS, PAX1000IR1, PAX1000IR2 and their /M variants -- written for the
PAX1000IR2/M, 900 to 1700 nm).

Wraps the SCPI command set from the "PAX1000 Write Your Own Application"
programmers reference (v1.3) so you write Python instead of SCPI.  The
instrument is a USBTMC device: it needs NI-VISA (or another VISA) plus the
Thorlabs PAX1000 software/driver installed, and `pip install pyvisa`.

    from pax1000 import Polarimeter

    with Polarimeter.connect() as pax:                 # first PAX found on USB
        print(pax.idn)
        pax.start(wavelength_nm=1550.0)                # wavelength, autorange, motor ON
        s = pax.measure()                              # one fresh scan
        print(f"{s.power_dbm:.2f} dBm  DOP {s.dop:.3f}  "
              f"azimuth {s.azimuth_deg:.2f} deg  ellipticity {s.ellipticity_deg:.2f} deg")
        print(s.s1, s.s2, s.s3)                        # normalised Stokes vector
        avg = pax.average(20)                          # 20 scans, Stokes-averaged
        pax.stop()                                     # motor off

------------------------------------------------------------------------------
THINGS THAT WILL BITE YOU
------------------------------------------------------------------------------
1. NOT TESTED ON REAL HARDWARE.  Written from the two PDFs and checked only
   against a software simulator (test_drivers.py).

2. THE WAVELENGTH MUST BE SET.  The /4 waveplate's retardation depends on
   wavelength; the manual calls entering it "mandatory for correct
   measurements".  start(wavelength_nm=...) or pax.wavelength_nm = ... .
   Allowed range for the IR2/M: 900-1700 nm (read the live limits with
   pax.wavelength_range_nm).

3. MONOCHROMATIC, COHERENT LIGHT ONLY (laser).  Broadband / LED / ASE light
   gives meaningless polarization numbers.  Specified accuracy: -40 to +3 dBm,
   after 15 minutes of warm-up; dynamic range -60 to +10 dBm.

4. THE MOTOR MUST BE RUNNING.  The waveplate has to rotate for scans to be
   produced.  start() switches it on; close() switches it off again
   (close(stop_motor=False) to leave it running).  Switching the motor on when
   the unit is outside 5-40 C raises instrument error 109.

5. SAMPLE RATE.  Over USB power alone only 50-100 Hz basic sample rate is
   possible; 50-400 Hz needs the DS15 external supply.  A 'USB supply voltage
   too low' flag means: plug the supply in.  Rate follows the waveplate speed:
   basic rate = 2 x rev/s, and the operating mode (H/F/D) divides it.  The
   formula in the guide is a picture; the relation used here
   (sample_rate_hz) is derived from the text -- check it against what the
   Thorlabs GUI shows for the same settings.

6. UNITS OF THE DATA SET.  SENSe:DATA:LATest? returns azimuth (theta) and
   ellipticity (eta) but the programmers reference does not state the unit.
   The driver assumes RADIANS (as the TLPAX C driver does) and sanity-checks
   |eta| <= 45 deg; if you see PaxError "ellipticity out of range", construct
   with angle_unit="deg".  Power is in watts, DOP is 0..1.  The timestamp and
   revTime fields are kept raw (units not documented).

7. STOKES SIGN CONVENTION.  s1 = cos2eta*cos2theta, s2 = cos2eta*sin2theta,
   s3 = sin2eta, so horizontal light is s1 = +1 and right-circular is s3 = +1
   (matches the guide's table of states: H = 0/0, +45 = 45/0, R = +45 ellipticity).
   The guide's prose says S1 is "vertical minus horizontal", which would flip
   the sign of s1 -- compare against the PAX GUI once and set
   Polarimeter.S1_SIGN = -1 if needed.

8. FRESH vs STALE.  latest() returns the last COMPLETED scan immediately and
   may return the same scan twice.  measure() waits for a new one.

9. OUT-OF-SYNC / ADC flags.  Sample.problems lists anything that makes a scan
   untrustworthy (ADC overflow/underrun, out of sync, motor speed off, gain
   switching ...).  measure(require_ok=True) retries until a clean scan.
------------------------------------------------------------------------------
"""

from __future__ import annotations

import math
import re
import time
from dataclasses import dataclass, field
from typing import Any, Dict, Iterator, List, Optional, Sequence, Tuple, Union

__version__ = "1.0.0"
__all__ = [
    "Polarimeter", "PAX1000", "Sample", "Average",
    "PaxError", "TransportError", "InstrumentError", "NoDataError", "WaitTimeout",
    "MODES", "PAX_FLAGS", "QUESTIONABLE_BITS", "OPERATION_BITS", "AUXILIARY_BITS",
    "decode_flags", "stokes_to_angles", "angles_to_stokes", "extinction_ratio_db",
    "mw_to_dbm", "dbm_to_mw", "list_instruments", "COMMANDS",
]


# ===========================================================================
#  Errors
# ===========================================================================

class PaxError(RuntimeError):
    """Base error for all PAX1000 problems."""


class TransportError(PaxError):
    """VISA / USB problem."""


class InstrumentError(PaxError):
    """The polarimeter reported an error through SYSTem:ERRor?"""

    def __init__(self, code: int, message: str, command: str = ""):
        self.code, self.message, self.command = code, message, command
        hint = _ERROR_HINTS.get(code, "")
        super().__init__(f"[{code}] {message}" + (f"  (after {command!r})" if command else "")
                         + (f"\n  hint: {hint}" if hint else ""))


class NoDataError(PaxError):
    """No usable measurement data set was returned."""


class WaitTimeout(PaxError):
    """A wait helper gave up."""


_ERROR_HINTS = {
    101: "That operating mode is not supported by this unit.",
    108: "Stop the motor (rotation = False) before changing its direction.",
    109: "Unit is outside its 5-40 C operating range: motor cannot start.",
    196: "Authentication required (service function).",
    -113: "Undefined header: the command is not known to this firmware.",
    -221: "Settings conflict: e.g. speed not allowed in this mode / power-supply state.",
    -222: "Value out of range (check wavelength_range_nm / rotation_speed_limits).",
}


# ===========================================================================
#  Tables from the programmers reference
# ===========================================================================

#: SENSe:CALCulate:MODE numeric value <-> name.  H = half waveplate turn,
#: F = one full turn, D = two turns; the number is the FFT length.
MODES: Dict[int, str] = {
    1: "H512", 2: "H1024", 3: "H2048",
    4: "F512", 5: "F1024", 6: "F2048",
    7: "D512", 8: "D1024", 9: "D2048",
}
_MODE_BY_NAME = {v: k for k, v in MODES.items()}
_TURNS = {"H": 0.5, "F": 1.0, "D": 2.0}

#: PAX flags of each scan (section 3.1, "paxFlags").  bit -> (short name, meaning)
PAX_FLAGS: Dict[int, Tuple[str, str]] = {
    0: ("MOTLO", "motor speed too low"),
    1: ("MOTHI", "motor speed too high"),
    2: ("ADCLO", "ADC underrun (signal too weak for this range)"),
    3: ("ADCHI", "ADC overflow (signal too strong for this range)"),
    4: ("UTEMP", "operating temperature below limit"),
    5: ("OTEMP", "operating temperature above limit"),
    6: ("UVOLT", "USB supply voltage too low (connect the external supply)"),
    7: ("OCUR", "USB supply current too high"),
    8: ("RNG", "gain (TIA) switching in progress"),
    9: ("ENAAUTO", "autoranging enabled"),
    10: ("OTAUTO", "one-time autoranging in progress"),
    11: ("SYNC", "out of sync during last scan -- result invalid"),
    12: ("VEXTPRES", "external power supply present"),
    16: ("TRIMMED", "motor is trimmed"),
    20: ("MLOCK", "motor in lock condition"),
    21: ("MOVERCUR", "motor controller over-current"),
    23: ("MOVERTEMP", "motor controller over-temperature"),
    24: ("MHWLIM", "motor controller hardware current limit"),
    25: ("MABSPEED", "motor controller: abnormal motor speed"),
    26: ("MABKT", "motor controller: abnormal KT"),
    27: ("MMISSING", "motor controller: motor missing"),
    28: ("MOPENLOOP", "motor stuck in open loop"),
    29: ("MCLOSEDLOOP", "motor stuck in closed loop"),
}
#: Bits that are plain information, not a problem.
_INFO_BITS = {9, 12, 16}
#: Motor-controller (DRV10983) mirror bits.  Their fault bits are LATCHED by the chip and can stay
#: set after a transient (e.g. a USB/power glitch) even though the motor now runs fine, so they are
#: reported as warnings, not as reasons to reject a scan.  If the motor really is stuck the scans
#: themselves become invalid / out-of-sync, which IS treated as a problem.
_MOTOR_CTRL_BITS = {20, 21, 23, 24, 25, 26, 27, 28, 29}

#: STATus:QUEStionable:CONDition bits
QUESTIONABLE_BITS: Dict[int, str] = {
    0: "MOTLO motor below set speed", 1: "MOTHI motor above set speed",
    2: "ADCLO ADC underrun", 3: "ADCHI ADC overflow",
    4: "RNG gain switching", 5: "ENAAUTO autorange enabled",
    6: "OTAUTO one-time autorange active", 7: "SYNC out of synchronisation",
}
#: STATus:OPERation:CONDition bits (8..12 are device specific)
OPERATION_BITS: Dict[int, str] = {
    8: "VEXTPRES external supply connected", 9: "OCUR USB current above limit",
    10: "UVOLT USB voltage below limit", 11: "UTEMP temperature below limit",
    12: "OTEMP temperature above limit",
}
#: STATus:AUXiliary:CONDition bits (motor controller DRV10983 mirror)
AUXILIARY_BITS: Dict[int, str] = {
    0: "motor trimmed", 4: "motor locked", 5: "motor over-current",
    7: "motor controller over-temperature", 8: "hardware current limit",
    9: "abnormal motor speed", 10: "abnormal motor KT", 11: "motor missing",
    12: "stuck in open loop", 13: "stuck in closed loop",
}


def decode_flags(value: int, table: Dict[int, Any] = None, only_problems: bool = False,
                 motor_ctrl: Optional[bool] = None) -> List[str]:
    """Names of the bits set in `value` (default table: PAX_FLAGS).

    only_problems=True drops the informational bits; motor_ctrl=False drops the latched
    motor-controller bits, motor_ctrl=True keeps only those."""
    out = []
    if table is None:
        for bit, (name, text) in PAX_FLAGS.items():
            if not value & (1 << bit):
                continue
            if only_problems and bit in _INFO_BITS:
                continue
            if motor_ctrl is False and bit in _MOTOR_CTRL_BITS:
                continue
            if motor_ctrl is True and bit not in _MOTOR_CTRL_BITS:
                continue
            out.append(f"{name}: {text}")
        return out
    for bit, text in table.items():
        if value & (1 << bit):
            out.append(text)
    return out


#: Command catalogue (python call -> SCPI)
COMMANDS: Dict[str, str] = {
    "idn": "*IDN?",
    "reset()": "*RST",
    "self_test()": "*TST?",
    "errors()": "SYSTem:ERRor[:NEXT]?",
    "wavelength_nm": "SENSe:CORRection:WAVelength <m> / ?  [MIN|MAX|DEF]",
    "mode": "SENSe:CALCulate:MODE <1..9|H512..D2048> / ?",
    "autorange": "SENSe:POWer:RANGe:AUTO {0|1|ONCE} / ?",
    "autorange_once()": "SENSe:POWer:RANGe:AUTO ONCE",
    "range_index": "SENSe:POWer:RANGe:INDex <1..16> / ?",
    "range_upper_w": "SENSe:POWer:RANGe[:UPPer] <W> / ?",
    "range_nominal_w(i)": "SENSe:POWer:RANGe:NOMinal? [i|MIN|MAX]",
    "latest()": "SENSe:DATA[:PRIMary]:LATest?",
    "rotation": "INPut:ROTation[:STATe] {0|1} / ?",
    "rotation_speed": "INPut:ROTation:VELocity <1/s> / ?  [MIN|MAX|DEF]",
    "rotation_speed_limits": "INPut:ROTation:VELocity:LIMits?",
    "calibration_date": "CALibration:STRing?",
    "status_byte / *CLS/ESR/ESE/SRE/OPC": "*STB? *CLS *ESR? *ESE *SRE *OPC?",
    "operation/questionable/auxiliary_condition": "STATus:OPERation|QUEStionable|AUXiliary:CONDition?",
}


# ===========================================================================
#  Unit helpers and polarization maths
# ===========================================================================

def mw_to_dbm(mw: float) -> Optional[float]:
    return None if mw is None or mw <= 0 else 10.0 * math.log10(mw)


def dbm_to_mw(dbm: float) -> float:
    return 10.0 ** (dbm / 10.0)


def angles_to_stokes(azimuth_rad: float, ellipticity_rad: float) -> Tuple[float, float, float]:
    """Normalised Stokes vector (s1, s2, s3) of a fully polarized state."""
    c = math.cos(2 * ellipticity_rad)
    return (c * math.cos(2 * azimuth_rad), c * math.sin(2 * azimuth_rad),
            math.sin(2 * ellipticity_rad))


def stokes_to_angles(s1: float, s2: float, s3: float) -> Tuple[float, float]:
    """(azimuth_rad, ellipticity_rad) of the polarized part of a Stokes vector."""
    norm = math.sqrt(s1 * s1 + s2 * s2 + s3 * s3)
    if norm == 0:
        return 0.0, 0.0
    return 0.5 * math.atan2(s2, s1), 0.5 * math.asin(max(-1.0, min(1.0, s3 / norm)))


def extinction_ratio_db(dop: float, ellipticity_rad: float, compensate_dop: bool = True) -> Optional[float]:
    """Polarization extinction ratio of a (nominally linear) state, in dB.

    ER = 10 log10((1 + DOLP) / (1 - DOLP)) with DOLP = DOP*cos(2 eta)  (rotating
    analyzer definition, which accounts for DOP and ellipticity).  With
    compensate_dop=False DOP is taken as 1 (pure ellipse axis ratio).  Derived from
    the measured SOP -- not a PAX command; returns None for perfectly linear light
    (infinite ER)."""
    dolp = (dop if compensate_dop else 1.0) * math.cos(2 * ellipticity_rad)
    if dolp >= 1.0:
        return None
    return 10.0 * math.log10((1.0 + dolp) / (1.0 - dolp))


# ===========================================================================
#  Measurement results
# ===========================================================================

@dataclass
class Sample:
    """One completed scan (SENSe:DATA:LATest?)."""
    revs: int
    timestamp: float
    op_mode: int
    flags: int
    tia_range: int
    adc_min: float
    adc_max: float
    rev_time: float
    mis_adj: float
    azimuth_rad: float        # theta
    ellipticity_rad: float    # eta
    dop: float                # degree of polarization, 0..1
    power_w: float            # total optical power
    s1_sign: float = 1.0
    valid: bool = True        # False: the unit sent its "not a number" marker (9.91E37) instead of a result

    # ---- identity ----
    @property
    def key(self) -> Tuple[int, float]:
        """Identifies the scan (changes with every new scan)."""
        return (self.revs, self.timestamp)

    @property
    def mode_name(self) -> str:
        return "IDLE" if self.op_mode == 0 else MODES.get(self.op_mode, str(self.op_mode))

    # ---- angles ----
    @property
    def azimuth_deg(self) -> float:
        return math.degrees(self.azimuth_rad)

    @property
    def ellipticity_deg(self) -> float:
        return math.degrees(self.ellipticity_rad)

    # ---- power ----
    @property
    def power_mw(self) -> float:
        return self.power_w * 1e3

    @property
    def power_dbm(self) -> Optional[float]:
        return mw_to_dbm(self.power_mw)

    @property
    def polarized_power_w(self) -> float:
        return self.power_w * self.dop

    @property
    def unpolarized_power_w(self) -> float:
        return self.power_w * (1.0 - self.dop)

    # ---- Stokes ----
    @property
    def normalized_stokes(self) -> Tuple[float, float, float]:
        """(s1, s2, s3) of the polarized part (unit length)."""
        s1, s2, s3 = angles_to_stokes(self.azimuth_rad, self.ellipticity_rad)
        return (self.s1_sign * s1, s2, s3)

    @property
    def s1(self) -> float:
        return self.normalized_stokes[0]

    @property
    def s2(self) -> float:
        return self.normalized_stokes[1]

    @property
    def s3(self) -> float:
        return self.normalized_stokes[2]

    @property
    def stokes(self) -> Tuple[float, float, float, float]:
        """Non-normalised (S0, S1, S2, S3) in watts: S0 = total power, (S1..S3) = P * DOP * (s1..s3)."""
        s1, s2, s3 = self.normalized_stokes
        k = self.power_w * self.dop
        return (self.power_w, k * s1, k * s2, k * s3)

    @property
    def dolp(self) -> float:
        """Degree of linear polarization."""
        return self.dop * math.cos(2 * self.ellipticity_rad)

    @property
    def docp(self) -> float:
        """Degree of circular polarization (signed: + right-handed)."""
        return self.dop * math.sin(2 * self.ellipticity_rad)

    @property
    def power_split_ratio(self) -> float:
        """Power in the x component of the polarization ellipse, 0..1 = (1 + s1)/2."""
        return 0.5 * (1.0 + self.s1)

    @property
    def phase_difference_deg(self) -> float:
        """Phase difference between Ey and Ex, -180..180 deg = atan2(s3, s2).
        (Standard convention -- sign depends on the handedness convention; check vs the GUI.)"""
        return math.degrees(math.atan2(self.s3, self.s2))

    @property
    def extinction_ratio_db(self) -> Optional[float]:
        return extinction_ratio_db(self.dop, self.ellipticity_rad)

    # ---- quality ----
    @property
    def flag_text(self) -> List[str]:
        """Readable PAX flags of this scan ([] for an invalid scan: its flags are a placeholder)."""
        return decode_flags(self.flags) if self.valid else []

    @property
    def problems(self) -> List[str]:
        """Conditions that make this scan untrustworthy (informational flags excluded)."""
        if not self.valid:
            # the flags of an invalid data set are a placeholder (all ones = -1), not real status
            return ["NODATA: the unit returned no valid polarization result (9.91E37 = not-a-number); "
                    "its flags field is a placeholder -- see Polarimeter.diagnose() / status_flags()"]
        return decode_flags(self.flags, only_problems=True, motor_ctrl=False)

    @property
    def warnings(self) -> List[str]:
        """Latched motor-controller fault bits.  They do not make a valid scan wrong; they can
        remain set after a power/USB glitch until the unit is power-cycled."""
        return decode_flags(self.flags, motor_ctrl=True) if self.valid else []

    @property
    def measured_speed_rev_s(self) -> Optional[float]:
        """Waveplate speed actually measured during this scan (1 / revolution time), if any."""
        return 1.0 / self.rev_time if self.valid and self.rev_time and self.rev_time > 0 else None

    @property
    def ok(self) -> bool:
        return not self.problems

    def __str__(self) -> str:
        p = self.power_dbm
        if not self.valid:
            return f"Sample(NO VALID RESULT; {'; '.join(self.problems)})"
        return (f"Sample({'%.2f dBm' % p if p is not None else 'no power'}, DOP {self.dop:.3f}, "
                f"az {self.azimuth_deg:.2f} deg, el {self.ellipticity_deg:.2f} deg"
                f"{', PROBLEMS: ' + '; '.join(self.problems) if self.problems else ''}"
                f"{', warnings: ' + '; '.join(w.split(':')[0] for w in self.warnings) if self.warnings else ''})")


@dataclass
class Average:
    """Result of Polarimeter.average(): Stokes vectors averaged over n scans."""
    n: int
    power_w: float
    power_std_w: float
    s1: float
    s2: float
    s3: float
    dop: float                  # DOP of the averaged Stokes vector (drops if the SOP wanders)
    azimuth_rad: float
    ellipticity_rad: float
    dop_mean: float             # mean of the per-scan DOP values
    samples: List[Sample] = field(default_factory=list, repr=False)

    @property
    def azimuth_deg(self) -> float:
        return math.degrees(self.azimuth_rad)

    @property
    def ellipticity_deg(self) -> float:
        return math.degrees(self.ellipticity_rad)

    @property
    def power_dbm(self) -> Optional[float]:
        return mw_to_dbm(self.power_w * 1e3)

    @property
    def extinction_ratio_db(self) -> Optional[float]:
        return extinction_ratio_db(self.dop, self.ellipticity_rad)


# ===========================================================================
#  Transport
# ===========================================================================

THORLABS_VID = "0X1313"


class _VisaTransport:
    """USBTMC through PyVISA."""

    def __init__(self, resource: Optional[str] = None, timeout_ms: int = 5000,
                 serial: Optional[str] = None):
        try:
            import pyvisa
        except ImportError as exc:                              # pragma: no cover
            raise TransportError("pyvisa is not installed.  Run:  pip install pyvisa") from exc
        rm = pyvisa.ResourceManager()
        if resource is None:
            found = [r for r in rm.list_resources()
                     if r.upper().startswith("USB") and THORLABS_VID in r.upper()]
            if serial:
                found = [r for r in found if serial.upper() in r.upper()]
            if len(found) > 1:                      # several Thorlabs USB instruments: ask who is a PAX
                keep = []
                for r in found:
                    try:
                        d = rm.open_resource(r)
                        d.timeout = 2000
                        idn = d.query("*IDN?")
                        d.close()
                        if "PAX" in idn.upper():
                            keep.append(r)
                    except Exception:
                        continue
                found = keep or found
            if not found:
                raise TransportError(
                    "No PAX1000 found on USB (VISA, vendor 0x1313).\n"
                    "  - Is it connected by USB (connect BEFORE starting software)?\n"
                    "  - Are NI-VISA and the Thorlabs PAX1000 software/driver installed?\n"
                    "  - Is the Thorlabs PAX1000 GUI running and holding the device?  Close it.")
            if len(found) > 1:
                raise TransportError("Several PAX1000 found -- pass resource=... or serial=...:\n  "
                                     + "\n  ".join(found))
            resource = found[0]
        self.resource_name = resource
        self._dev = rm.open_resource(resource)
        self._dev.timeout = timeout_ms
        self._dev.read_termination = "\n"
        self._dev.write_termination = "\n"

    def write(self, cmd: str) -> None:
        self._dev.write(cmd)

    def query(self, cmd: str) -> str:
        return self._dev.query(cmd)

    def clear(self) -> None:
        try:
            self._dev.clear()
        except Exception:
            pass

    def set_timeout(self, ms: int) -> None:
        self._dev.timeout = ms

    def close(self) -> None:
        try:
            self._dev.close()
        except Exception:
            pass


def list_instruments() -> List[str]:
    """VISA resource names of Thorlabs (vendor 0x1313) USB instruments.  May include
    non-PAX Thorlabs devices; Polarimeter.connect() filters by *IDN? when needed."""
    try:
        import pyvisa
    except ImportError as exc:                                  # pragma: no cover
        raise TransportError("pyvisa is not installed.  Run:  pip install pyvisa") from exc
    rm = pyvisa.ResourceManager()
    return [r for r in rm.list_resources() if r.upper().startswith("USB") and THORLABS_VID in r.upper()]


# ===========================================================================
#  The polarimeter
# ===========================================================================

#: anything above this in a result field is the SCPI "not a number" marker (9.91E37)
_INVALID_ABOVE = 1e30

_NUM = re.compile(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")


def _floats(text: str) -> List[float]:
    return [float(x) for x in _NUM.findall(text or "")]


def _truthy(text: Optional[str]) -> bool:
    return str(text).strip().upper() in ("1", "ON", "TRUE", "+1")


class Polarimeter:
    """Thorlabs PAX1000 polarimeter.

        pax = Polarimeter.connect()                      # auto-find on USB
        pax = Polarimeter.connect("USB0::0x1313::...::INSTR")
    """

    #: multiply s1 by this (see note 7 in the module docstring)
    S1_SIGN: float = 1.0

    def __init__(self, transport, *, check_errors: bool = True, retries: int = 2,
                 settle: float = 0.0, angle_unit: str = "rad"):
        if angle_unit not in ("rad", "deg"):
            raise ValueError("angle_unit must be 'rad' or 'deg'")
        self._t = transport
        self.check_errors = check_errors
        self.retries = retries
        self.settle = settle
        self.angle_unit = angle_unit
        self._wl_limits: Optional[Tuple[float, float]] = None
        self._last_key: Optional[Tuple[int, float]] = None

    # ---- construction ------------------------------------------------------
    @classmethod
    def connect(cls, resource: Optional[str] = None, *, serial: Optional[str] = None,
                timeout_ms: int = 5000, **kw) -> "Polarimeter":
        """Open over USBTMC (VISA).  With no arguments the single PAX on USB is used."""
        return cls(_VisaTransport(resource, timeout_ms, serial), **kw)

    @staticmethod
    def list_instruments() -> List[str]:
        return list_instruments()

    # ---- context manager ---------------------------------------------------
    def __enter__(self) -> "Polarimeter":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def __repr__(self) -> str:
        return f"<Polarimeter {getattr(self._t, 'resource_name', '?')}>"

    def close(self, stop_motor: bool = True) -> None:
        """Close the VISA session.  The waveplate motor is switched off first
        (stop_motor=False to leave it spinning)."""
        if stop_motor:
            try:
                self._t.write("INPut:ROTation:STATe OFF")
            except Exception:
                pass
        try:
            self._t.close()
        except Exception:
            pass

    # ---- raw I/O -------------------------------------------------------------
    def write(self, command: str) -> None:
        """Send a raw SCPI command (then check the error queue if enabled)."""
        self._t.write(command)
        if self.settle:
            time.sleep(self.settle)
        if self.check_errors:
            self._raise_pending(command)

    def query(self, command: str, *, check: Optional[bool] = None) -> str:
        """Send a raw SCPI query and return the stripped reply."""
        last: Optional[Exception] = None
        for _ in range(max(1, self.retries)):
            try:
                reply = self._t.query(command)
            except Exception as exc:                              # VISA timeout etc.
                last = exc
                time.sleep(0.1)
                continue
            if (self.check_errors if check is None else check):
                self._raise_pending(command)
            return "" if reply is None else reply.strip()
        code, msg = self._safe_pop_error()
        if code:
            raise InstrumentError(code, msg, command) from last
        raise TransportError(f"query {command!r} failed: {last}") from last

    def _pop_error(self) -> Tuple[int, str]:
        reply = self._t.query("SYSTem:ERRor:NEXT?").strip()
        code_text, _, msg = reply.partition(",")
        try:
            code = int(float(code_text))
        except ValueError:
            code = 0
        return code, msg.strip().strip('"')

    def _safe_pop_error(self) -> Tuple[int, str]:
        try:
            return self._pop_error()
        except Exception:
            return 0, ""

    def _raise_pending(self, command: str) -> None:
        code, msg = self._pop_error()
        if code:
            raise InstrumentError(code, msg, command)

    def errors(self, limit: int = 10) -> List[Tuple[int, str]]:
        """Drain the error queue (up to 10 entries): [(code, message), ...]."""
        out = []
        for _ in range(limit):
            code, msg = self._pop_error()
            if code == 0:
                break
            out.append((code, msg))
        return out

    def clear_status(self) -> "Polarimeter":
        self._t.write("*CLS")
        return self

    # ---- identification --------------------------------------------------------
    @property
    def idn(self) -> str:
        """'THORLABS,<model>,<serial>,<firmware>'"""
        return self.query("*IDN?", check=False)

    def _idn_parts(self) -> List[str]:
        return [p.strip() for p in self.idn.split(",")]

    @property
    def model(self) -> str:
        p = self._idn_parts()
        return p[1] if len(p) > 1 else ""

    @property
    def serial_number(self) -> str:
        p = self._idn_parts()
        return p[2] if len(p) > 2 else ""

    @property
    def firmware(self) -> str:
        p = self._idn_parts()
        return p[3] if len(p) > 3 else ""

    @property
    def calibration_date(self) -> str:
        """The calibration string written at the last calibration (usually a date)."""
        return self.query("CALibration:STRing?").strip('"')

    @property
    def scpi_version(self) -> str:
        return self.query("SYSTem:VERSion?")

    def reset(self) -> "Polarimeter":
        """*RST -- default settings (the motor is stopped)."""
        self._t.write("*RST")
        self._wl_limits = None
        return self

    def self_test(self) -> bool:
        """*TST? -- True when the self-test passes (reply 0)."""
        return int(float(self.query("*TST?", check=False))) == 0

    def wait_complete(self) -> None:
        """*OPC? -- block until pending operations are finished."""
        self.query("*OPC?", check=False)

    # ---- wavelength --------------------------------------------------------------
    @property
    def wavelength_nm(self) -> float:
        """Operating wavelength in nm (the device works in metres).  MANDATORY for accuracy."""
        return float(self.query("SENSe:CORRection:WAVelength?")) * 1e9

    @wavelength_nm.setter
    def wavelength_nm(self, nm: float) -> None:
        lo, hi = self.wavelength_range_nm
        if not lo - 1e-6 <= nm <= hi + 1e-6:
            raise ValueError(f"wavelength {nm} nm outside this unit's range {lo:.0f}..{hi:.0f} nm")
        self.write(f"SENSe:CORRection:WAVelength {nm * 1e-9:.6e}")

    @property
    def wavelength_range_nm(self) -> Tuple[float, float]:
        """(min, max) wavelength in nm, read from the instrument (900..1700 for the IR2/M)."""
        if self._wl_limits is None:
            lo = float(self.query("SENSe:CORRection:WAVelength? MIN")) * 1e9
            hi = float(self.query("SENSe:CORRection:WAVelength? MAX")) * 1e9
            self._wl_limits = (lo, hi)
        return self._wl_limits

    @property
    def default_wavelength_nm(self) -> float:
        return float(self.query("SENSe:CORRection:WAVelength? DEF")) * 1e9

    # ---- operating mode / FFT ----------------------------------------------------------
    @property
    def mode(self) -> str:
        """Averaging mode name: H512..H2048 (half turn), F512..F2048 (full turn),
        D512..D2048 (two turns).  Set with a name or the number 1..9."""
        r = self.query("SENSe:CALCulate:MODE?").strip().upper()
        if r in _MODE_BY_NAME or r == "IDLE":
            return r
        try:
            n = int(float(r))
        except ValueError:
            return r
        return "IDLE" if n == 0 else MODES.get(n, r)       # 0 = IDLE (assumed; the guide lists IDLE as a value)

    @mode.setter
    def mode(self, value: Union[str, int]) -> None:
        if isinstance(value, str):
            name = value.strip().upper()
            if name != "IDLE" and name not in _MODE_BY_NAME:
                raise ValueError(f"unknown mode {value!r}; use one of {sorted(_MODE_BY_NAME)} or 1..9")
            self.write(f"SENSe:CALCulate:MODE {name}")
        else:
            if int(value) not in MODES:
                raise ValueError("numeric mode must be 1..9")
            self.write(f"SENSe:CALCulate:MODE {int(value)}")

    @staticmethod
    def mode_info(mode: Union[str, int]) -> Dict[str, Any]:
        """{'name', 'number', 'turns', 'fft_points'} for a mode name or number."""
        name = MODES[mode] if isinstance(mode, int) else mode.upper()
        return {"name": name, "number": _MODE_BY_NAME[name], "turns": _TURNS[name[0]],
                "fft_points": int(name[1:])}

    # ---- waveplate motor -------------------------------------------------------------------
    @property
    def rotation(self) -> bool:
        """Waveplate motor on/off.  It must be ON to produce scans."""
        return _truthy(self.query("INPut:ROTation:STATe?"))

    @rotation.setter
    def rotation(self, on: bool) -> None:
        self.write(f"INPut:ROTation:STATe {'ON' if on else 'OFF'}")

    @property
    def rotation_speed(self) -> float:
        """Waveplate speed in revolutions per second (1/s).  The device coerces the value
        to its limits, which depend on the mode and the power supply."""
        return float(self.query("INPut:ROTation:VELocity?"))

    @rotation_speed.setter
    def rotation_speed(self, rev_per_s: float) -> None:
        self.write(f"INPut:ROTation:VELocity {float(rev_per_s):.6g}")

    @property
    def rotation_speed_limits(self) -> List[float]:
        """INPut:ROTation:VELocity:LIMits? -- the maximum speed(s) in 1/s for operation
        with and without the external supply (order as returned by the unit)."""
        return _floats(self.query("INPut:ROTation:VELocity:LIMits?"))

    @property
    def sample_rate_hz(self) -> float:
        """Resulting measurement rate for the current speed and mode.

        basic rate = 2 x rev/s (one sample per half turn); H -> x1, F -> x1/2, D -> x1/4.
        Derived from the guide's text (the printed formula is an image)."""
        mode = self.mode
        info = self.mode_info(mode if mode in _MODE_BY_NAME else "H512")
        return 2.0 * self.rotation_speed / (2.0 * info["turns"])

    def set_sample_rate(self, hz: float) -> float:
        """Choose the waveplate speed that gives `hz` scans/s in the current mode.
        Returns the rate actually obtained (the unit coerces to its limits)."""
        mode = self.mode
        info = self.mode_info(mode if mode in _MODE_BY_NAME else "H512")
        self.rotation_speed = hz * info["turns"]
        return self.sample_rate_hz

    # ---- power range ---------------------------------------------------------------------------
    @property
    def autorange(self) -> bool:
        return _truthy(self.query("SENSe:POWer:RANGe:AUTO?"))

    @autorange.setter
    def autorange(self, on: bool) -> None:
        self.write(f"SENSe:POWer:RANGe:AUTO {'ON' if on else 'OFF'}")

    def autorange_once(self) -> "Polarimeter":
        """Run a single autoranging pass, then freeze the range."""
        self.write("SENSe:POWer:RANGe:AUTO ONCE")
        return self

    @property
    def range_index(self) -> int:
        """Gain range 1..16 (1 = least sensitive / highest power, 16 = most sensitive)."""
        return int(float(self.query("SENSe:POWer:RANGe:INDex?")))

    @range_index.setter
    def range_index(self, index: int) -> None:
        if not 1 <= int(index) <= 16:
            raise ValueError("range index must be 1..16")
        self.write(f"SENSe:POWer:RANGe:INDex {int(index)}")

    @property
    def range_upper_w(self) -> float:
        """Most positive signal level (W) the active range can handle."""
        return float(self.query("SENSe:POWer:RANGe:UPPer?"))

    @range_upper_w.setter
    def range_upper_w(self, watts: float) -> None:
        self.write(f"SENSe:POWer:RANGe:UPPer {float(watts):.6e}")

    def range_nominal_w(self, index: Optional[int] = None) -> float:
        """Maximum power (W) of range `index` (default: the active range)."""
        cmd = "SENSe:POWer:RANGe:NOMinal?" + ("" if index is None else f" {int(index)}")
        return float(self.query(cmd))

    def power_ranges(self) -> Dict[int, float]:
        """{index: max power in W} for all 16 ranges."""
        return {i: self.range_nominal_w(i) for i in range(1, 17)}

    # ---- measurement -----------------------------------------------------------------------------
    def _parse_sample(self, reply: str) -> Sample:
        v = _floats(reply)
        if len(v) < 13:
            raise NoDataError(f"expected 13 values in SENSe:DATA:LATest? reply, got {len(v)}: {reply!r}.  "
                              "Is the motor running (start()) and the mode not IDLE?")
        revs, ts, opmode, flags, tia, amin, amax, revtime, misadj, theta, eta, dop, ptot = v[:13]
        # field order as listed in the programmers reference (13 values)
        # SCPI "not a number" (9.91E37) / NaN / Inf in the result fields => no valid scan yet
        # (typically: no light or too little light, range switching, motor still spinning up)
        valid = True
        fixed = []
        for x in (theta, eta, dop, ptot):
            if x != x or abs(x) > _INVALID_ABOVE:
                valid = False
                x = math.nan
            fixed.append(x)
        theta, eta, dop, ptot = fixed
        if valid and self.angle_unit == "deg":
            theta, eta = math.radians(theta), math.radians(eta)
        if valid and abs(eta) > math.pi / 4 + 0.02:
            raise PaxError(f"ellipticity out of range ({eta:.3f} {'rad' if self.angle_unit == 'rad' else 'deg'}): "
                           f"the data set is probably in the other angle unit -- "
                           f"construct with angle_unit='{'deg' if self.angle_unit == 'rad' else 'rad'}'")
        return Sample(int(revs), ts, int(opmode), int(flags), int(tia), amin, amax, revtime, misadj,
                      theta, eta, dop, ptot, self.S1_SIGN, valid)

    def latest(self) -> Sample:
        """The most recent completed scan, immediately (may be the same one as last time)."""
        return self._parse_sample(self.query("SENSe:DATA:LATest?", check=False))

    def measure(self, timeout: float = 5.0, *, fresh: bool = True, require_ok: bool = False,
                allow_invalid: bool = False, poll: float = 0.005,
                after: Optional[Tuple[int, float]] = None) -> Sample:
        """Get one scan.  fresh=True waits for a scan newer than the previous call (on the very
        first call: newer than whatever the unit is holding right now, so a stale scan left over
        from an earlier session is never returned); `after=sample.key` waits for a scan newer
        than that one.  require_ok=True keeps going until the scan has no ADC/sync/motor
        problems.  Scans without a valid result (the unit sends 9.91E37) are skipped unless
        allow_invalid=True; if none arrives in time, WaitTimeout explains why."""
        deadline = time.monotonic() + timeout
        ref = after if after is not None else (self._last_key if fresh else None)
        first_key: Optional[Tuple[int, float]] = None
        if fresh and ref is None:
            ref = first_key = self.latest().key
        last_problem: List[str] = []
        while True:
            s = self.latest()
            if ref is None or s.key != ref:
                if (s.valid or allow_invalid) and (not require_ok or s.ok):
                    self._last_key = s.key
                    return s
                last_problem = s.problems
                ref = s.key                      # looked at this one, wait for the next
            elif not s.valid:
                last_problem = s.problems
            if time.monotonic() > deadline:
                if last_problem:
                    raise WaitTimeout(f"no clean scan within {timeout:g} s; last problems: "
                                      + "; ".join(last_problem) + self._no_data_hint(last_problem))
                stuck = f" The scan counter is stuck at revs={ref[0]}." if ref else ""
                try:
                    real = self.status_flags()
                except Exception:                                  # noqa: BLE001
                    real = []
                raise WaitTimeout(
                    f"no new scan within {timeout:g} s -- the waveplate is not producing scans "
                    f"(rotation={self.rotation}, mode={self.mode}).{stuck}"
                    + (f"\n  Instrument status: {'; '.join(real)}" if real else "")
                    + "\n  Run pax.diagnose().  Check mode is not IDLE (pax.mode = 'H512'), the motor "
                      "turns (listen / feel for vibration), and power-cycle the unit if needed.")
            time.sleep(poll)

    def _no_data_hint(self, problems: Sequence[str]) -> str:
        if not any(p.startswith("NODATA") for p in problems):
            return ""
        try:
            real = self.status_flags()
        except Exception:                                          # noqa: BLE001
            real = []
        head = ("\n  Instrument status registers: " + "; ".join(real)) if real else \
               "\n  Instrument status registers report nothing abnormal."
        return (head + "\n  The polarimeter returns scans but no result.  Run pax.diagnose() for a checklist.  "
                "If light is reaching the aperture (coherent laser, >= about -60 dBm) look at motor/"
                "power-supply messages first.")

    def acquire(self, n: int, timeout_per_scan: float = 5.0, *, require_ok: bool = False) -> List[Sample]:
        """n successive distinct scans."""
        out: List[Sample] = []
        for _ in range(int(n)):
            out.append(self.measure(timeout_per_scan, require_ok=require_ok))
        return out

    def stream(self, n: Optional[int] = None, timeout_per_scan: float = 5.0) -> Iterator[Sample]:
        """Generator of fresh scans (n of them, or forever if n is None)."""
        count = 0
        while n is None or count < n:
            yield self.measure(timeout_per_scan)
            count += 1

    def average(self, n: int = 10, timeout_per_scan: float = 5.0, *, require_ok: bool = True) -> Average:
        """Average n scans in Stokes space (the physically correct way: SOP and DOP of the
        mean Stokes vector) and report the power mean/standard deviation."""
        samples = self.acquire(n, timeout_per_scan, require_ok=require_ok)
        return self.average_of(samples)

    @staticmethod
    def average_of(samples: Sequence[Sample]) -> Average:
        if not samples:
            raise NoDataError("no samples to average")
        n = len(samples)
        S = [sum(s.stokes[i] for s in samples) / n for i in range(4)]
        p = S[0]
        powers = [s.power_w for s in samples]
        mean_p = sum(powers) / n
        std_p = math.sqrt(sum((x - mean_p) ** 2 for x in powers) / (n - 1)) if n > 1 else 0.0
        pol = math.sqrt(S[1] ** 2 + S[2] ** 2 + S[3] ** 2)
        dop = pol / p if p > 0 else 0.0
        if pol > 0:
            s1, s2, s3 = S[1] / pol, S[2] / pol, S[3] / pol
        else:
            s1 = s2 = s3 = 0.0
        # note: S1 already carries the sign convention, so angles are taken from (s1,s2,s3) as given
        az, el = stokes_to_angles(s1 * samples[0].s1_sign, s2, s3)
        return Average(n, p, std_p, s1, s2, s3, dop, az, el, sum(s.dop for s in samples) / n,
                       list(samples))

    def wait_stable(self, timeout: float = 15.0, poll: float = 0.1,
                    after: Optional[Tuple[int, float]] = None) -> Sample:
        """Wait until scans are free of motor-speed, gain-switching and sync flags
        (after start(), a speed or range change).  Only scans newer than `after` count."""
        deadline = time.monotonic() + timeout
        why = ""
        ref = after
        while True:
            try:
                s = self.measure(timeout=max(0.5, deadline - time.monotonic()), fresh=True, after=ref)
                ref = s.key
                if s.ok:
                    return s
                why = "; ".join(s.problems)
            except WaitTimeout as exc:
                why = str(exc)
            except NoDataError as exc:
                why = str(exc)
            if time.monotonic() > deadline:
                raise WaitTimeout(f"polarimeter not stable within {timeout:g} s -- {why}\n"
                                  "  (use start(..., wait=False) if you only want to switch it on)")
            time.sleep(poll)

    # ---- convenience: configure and start ----------------------------------------------------------
    def start(self, wavelength_nm: Optional[float] = None, *, mode: Optional[Union[str, int]] = None,
              sample_rate_hz: Optional[float] = None, autorange: bool = True,
              wait: bool = True, timeout: float = 15.0) -> Optional[Sample]:
        """Configure and switch the motor on.

        wavelength_nm   operating wavelength (required once per session, unless already set)
        mode            e.g. 'H512' (fast) .. 'D2048' (most accurate); default: keep the current
                        mode, or 'H512' if the unit is in IDLE / an undocumented mode
        sample_rate_hz  waveplate speed that gives this rate in the chosen mode
        autorange       enable automatic gain (recommended)
        wait            block until the first NEW clean scan; returns it
        """
        if wavelength_nm is not None:
            self.wavelength_nm = wavelength_nm
        if mode is not None:
            self.mode = mode
        elif self.mode not in _MODE_BY_NAME:          # IDLE / unknown: choose the fast default
            self.mode = "H512"
        self.autorange = autorange
        if sample_rate_hz is not None:
            self.set_sample_rate(sample_rate_hz)
        self.rotation = True
        if wait:
            try:
                ref = self.latest().key               # whatever the unit holds now is stale
            except PaxError:
                ref = None
            return self.wait_stable(timeout, after=ref)
        return None

    def stop(self) -> "Polarimeter":
        """Stop the waveplate motor."""
        self.rotation = False
        return self

    # ---- status ----------------------------------------------------------------------------------------
    @property
    def status_byte(self) -> int:
        return int(float(self.query("*STB?", check=False)))

    @property
    def operation_condition(self) -> int:
        return int(float(self.query("STATus:OPERation:CONDition?", check=False)))

    @property
    def questionable_condition(self) -> int:
        return int(float(self.query("STATus:QUEStionable:CONDition?", check=False)))

    @property
    def auxiliary_condition(self) -> int:
        return int(float(self.query("STATus:AUXiliary:CONDition?", check=False)))

    def status_flags(self) -> List[str]:
        """Readable list of everything abnormal in the OPERation / QUEStionable / AUXiliary registers."""
        out = decode_flags(self.operation_condition & ~(1 << 8), OPERATION_BITS)
        out += [t for t in decode_flags(self.questionable_condition, QUESTIONABLE_BITS)
                if not t.startswith(("ENAAUTO",))]
        out += [t for t in decode_flags(self.auxiliary_condition, AUXILIARY_BITS) if t != "motor trimmed"]
        return out

    @property
    def external_power_connected(self) -> bool:
        return bool(self.operation_condition & (1 << 8))

    def diagnose(self, spin_up: float = 3.0, verbose: bool = True, watch: float = 1.0) -> Dict[str, Any]:
        """Check why scans are not valid.  Switches the motor on, waits `spin_up` seconds,
        reads the REAL status registers and prints a short verdict.

        Returns {'verdict': [...], 'status_flags': [...], 'errors': [...], 'rotation': bool,
                 'speed': rev/s, 'external_power': bool, 'sample': Sample, ...}."""
        info: Dict[str, Any] = {}
        self.clear_status()
        info["wavelength_nm"] = self.wavelength_nm
        info["mode"] = self.mode
        info["rotation_cmd_before"] = self.rotation
        self.rotation = True
        time.sleep(max(0.0, spin_up))
        info["rotation"] = self.rotation
        info["speed"] = self.rotation_speed
        info["speed_limits"] = self.rotation_speed_limits
        info["external_power"] = self.external_power_connected
        info["operation_condition"] = self.operation_condition
        info["questionable_condition"] = self.questionable_condition
        info["auxiliary_condition"] = self.auxiliary_condition
        info["status_flags"] = self.status_flags()
        info["errors"] = self.errors()
        info["autorange"] = self.autorange
        info["range_index"] = self.range_index
        s0 = self.latest()
        time.sleep(max(0.0, watch))
        s = self.latest()
        info["sample"] = s
        advancing = s.key != s0.key
        info["scans_advancing"] = advancing
        info["scan_counter"] = (s0.revs, s.revs)
        v: List[str] = []
        aux = info["auxiliary_condition"]
        meas = s.measured_speed_rev_s
        info["measured_speed_rev_s"] = meas
        # New, valid scans can only exist if the waveplate is turning (the result is an FFT of the
        # signal modulated by the rotation), so that is the proof.  The measured speed is only
        # informational: whether revTime is per revolution or per scan (half turn) depends on the mode.
        running = bool(advancing and s.valid)
        info["motor_running"] = running
        info["rev_time"] = s.rev_time
        info["speed_ratio"] = (meas / info["speed"]) if (meas and info["speed"]) else None
        if not advancing:
            v.append(f"NO NEW SCANS: the scan counter did not move in {watch:g} s (revs={s0.revs} -> "
                     f"{s.revs}).  Whatever sample you see is a STALE leftover; the waveplate is not "
                     "turning / not producing results.")
        if aux & (1 << 11) or (s.valid and any(w.startswith("MMISSING") for w in s.warnings)):
            if running:
                v.append("'Motor missing' bit is set, but new valid scans are arriving, which is only "
                         "possible while the waveplate turns.  The motor controller latches fault bits, so "
                         "this is most likely a stale flag from an earlier power/USB glitch.  A full power "
                         "cycle (unplug USB and DS15, wait 10 s) normally clears it; if the readings are "
                         "good you can ignore it.")
            else:
                v.append("MOTOR MISSING: the motor controller cannot detect the waveplate motor and the "
                         "waveplate is not confirmed to be turning, so there can be no polarization "
                         "result.  Power-cycle (unplug USB and DS15, wait 10 s, reconnect with the DS15 "
                         "plugged in); if the Thorlabs GUI shows no valid data either, the unit needs "
                         "service (contact Thorlabs).")
        if info["mode"] not in _MODE_BY_NAME:
            v.append(f"Operating mode reads '{info['mode']}' (IDLE or undocumented), not one of the "
                     "measuring modes H512..D2048.  Set one explicitly: pax.mode = 'H512' (start() now "
                     "does this for you), then run diagnose() again.")
        for bit, text in ((13, "motor stuck in closed loop"), (12, "motor stuck in open loop"),
                          (4, "motor locked (waveplate blocked?)"), (5, "motor over-current"),
                          (7, "motor controller over-temperature"), (10, "abnormal motor KT"),
                          (9, "abnormal motor speed"), (8, "motor controller hardware current limit")):
            if aux & (1 << bit):
                v.append(("(latched, motor runs) " if running else "MOTOR: ") + text)
        op = info["operation_condition"]
        if op & (1 << 10):
            v.append("USB supply voltage below limit: connect the external DS15 supply.")
        if op & (1 << 9):
            v.append("USB supply current above limit: connect the external DS15 supply.")
        if op & (1 << 11):
            v.append("Temperature below the operating limit (unit too cold).")
        if op & (1 << 12):
            v.append("Temperature above the operating limit.")
        if not info["external_power"]:
            v.append("No external power supply detected: only 50-100 Hz sample rate is possible "
                     "over USB power alone; the DS15 supply is recommended.")
        if info["errors"]:
            v.append("Error queue: " + "; ".join(f"[{c}] {m}" for c, m in info["errors"]))
        if s.valid and advancing:
            v.append("The unit IS returning new, valid scans now"
                     + (f" ({s.power_dbm:.2f} dBm, DOP {s.dop:.3f})." if s.power_dbm is not None else "."))
        elif not v:
            v.append("No hardware fault reported.  Most likely no (or too little) light reaches the "
                     "aperture: check coherent laser, fibre/collimator alignment, wavelength, power "
                     ">= -60 dBm; autorange on.")
        info["verdict"] = v
        if verbose:
            print(f"{self.idn}")
            print(f"  wavelength {info['wavelength_nm']:.1f} nm, mode {info['mode']}, motor "
                  f"{'ON' if info['rotation'] else 'OFF'} at {info['speed']:g} rev/s, "
                  f"external supply {'yes' if info['external_power'] else 'NO'}")
            print(f"  registers: operation={op:#06x} questionable={info['questionable_condition']:#06x} "
                  f"auxiliary={aux:#06x}")
            print(f"  scan counter {info['scan_counter'][0]} -> {info['scan_counter'][1]} in {watch:g} s "
                  f"({'advancing' if advancing else 'FROZEN'}), revTime {s.rev_time:g} s"
                  + (f" (= {meas:.1f} 1/s)" if meas else ""))
            for line in v:
                print("  *", line)
        return info

    # ---- everything at a glance -----------------------------------------------------------------------
    def state(self) -> Dict[str, Any]:
        """Snapshot of every readable setting (each item fetched defensively)."""
        out: Dict[str, Any] = {"resource": getattr(self._t, "resource_name", "?")}

        def grab(key: str, fn) -> None:
            try:
                out[key] = fn()
            except Exception as exc:                              # noqa: BLE001
                out[key] = f"<error: {exc}>"

        grab("idn", lambda: self.idn)
        grab("calibration_date", lambda: self.calibration_date)
        grab("wavelength_nm", lambda: round(self.wavelength_nm, 3))
        grab("wavelength_range_nm", lambda: tuple(round(x, 1) for x in self.wavelength_range_nm))
        grab("mode", lambda: self.mode)
        grab("rotation", lambda: self.rotation)
        grab("rotation_speed_rev_s", lambda: self.rotation_speed)
        grab("rotation_speed_limits", lambda: self.rotation_speed_limits)
        grab("sample_rate_hz", lambda: round(self.sample_rate_hz, 2))
        grab("autorange", lambda: self.autorange)
        grab("range_index", lambda: self.range_index)
        grab("range_upper_w", lambda: self.range_upper_w)
        grab("external_power", lambda: self.external_power_connected)
        grab("status_flags", self.status_flags)
        return out


class PAX1000(Polarimeter):
    """Alias with the model name."""


# ===========================================================================
#  Demo
# ===========================================================================

if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="PAX1000 quick check: prints a few scans")
    ap.add_argument("--wavelength", type=float, default=1550.0, help="nm (default 1550)")
    ap.add_argument("--resource", default=None, help="VISA resource (default: auto)")
    ap.add_argument("-n", type=int, default=5, help="number of scans to print")
    args = ap.parse_args()

    with Polarimeter.connect(args.resource) as pax:
        print("Connected:", pax.idn)
        for k, v in pax.state().items():
            print(f"  {k}: {v}")
        pax.start(wavelength_nm=args.wavelength)
        for i, s in enumerate(pax.stream(args.n), 1):
            print(f"{i:2d}: {s}")
        avg = pax.average(10)
        print(f"avg of {avg.n}: {avg.power_dbm:.2f} dBm, DOP {avg.dop:.3f}, "
              f"az {avg.azimuth_deg:.2f} deg, el {avg.ellipticity_deg:.2f} deg")
