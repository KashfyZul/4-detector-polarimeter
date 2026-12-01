"""
mp720681.py -- Pythonic driver for the Multicomp Pro MP720681 PC oscilloscope.

Wraps the SCPI command set from MP720681 Programming Manual v1.0.3 so you
write Python instead of SCPI strings.

    from mp720681 import Oscilloscope

    with Oscilloscope.connect() as scope:
        print(scope.idn)
        scope.reset()
        scope.ch1.setup(display=True, coupling="DC", scale=2.0)
        scope.horizontal.scale = 1e-3
        scope.run()
        print(scope.measure.vpp(1))

Transports: USBTMC / LXI via PyVISA, or a raw TCP socket (no VISA needed).

------------------------------------------------------------------------------
THREE THINGS THAT WILL BITE YOU
------------------------------------------------------------------------------
1. NO ERROR QUEUE.  Only *IDN and *RST exist as common commands.  A malformed
   or out-of-range command is silently discarded.  Read-back is the only
   error-detection mechanism -- set Oscilloscope.verify = True to enforce it.

2. DISCRETE PARAMETERS.  :CH<n>:SCALe and :HORIzontal:SCALe accept only exact
   tokens from a fixed ladder ('1.0ms', not '1e-3' / '0.001' / '1ms').  This
   library snaps floats to the nearest valid token automatically.

3. NO PROBE SCALING IN FIRMWARE.  :MEASure and :CH<n>:SCALe are referred to
   the BNC connector.  The PC DSO GUI applies the Probe Rate multiplier
   itself; there is no :CH<n>:PROBe command.  Mirror the GUI setting in
   Channel.probe_rate.  For a direct BNC coax (1:1) leave it at 1.0.
------------------------------------------------------------------------------
"""

from __future__ import annotations

import re
import socket
import time
from typing import Any, Dict, List, Optional, Sequence, Union

__version__ = "2.0.0"
__all__ = [
    "Oscilloscope", "Channel", "Horizontal", "Acquire", "Trigger",
    "Measure", "Waveform", "Lan",
    "ScopeError", "VerifyError", "NotCalculable",
    "parse_value", "format_value", "COMMANDS",
]


# ===========================================================================
#  Errors
# ===========================================================================

class ScopeError(RuntimeError):
    """Base error for all MP720681 problems."""


class VerifyError(ScopeError):
    """A setting was written but did not read back as expected.

    The MP720681 has no error queue, so rejected commands fail silently.
    Raised only when Oscilloscope.verify is True.
    """


class NotCalculable(ScopeError):
    """The instrument returned 9.900000e+36 -- value cannot be calculated.

    Typical causes: asking for FREQuency on a flat DC level, or a width
    measurement on a signal with no edges.
    """


# ===========================================================================
#  Value formatting / parsing
# ===========================================================================

#: Returned by :MEASure when "the measurement value not possible to be
#: calculated" (programming manual, :MEASure:<items> section).
NOT_CALCULABLE_SENTINEL = 9.9e36

_SI_PREFIX = {
    "n": 1e-9, "u": 1e-6, "\u00b5": 1e-6, "m": 1e-3,
    "": 1.0, "k": 1e3, "K": 1e3, "M": 1e6, "G": 1e9,
}

_VALUE_RE = re.compile(
    r"^\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s*([a-zA-Z\u00b5%/]*)\s*$"
)


def parse_value(text: Optional[str]) -> Optional[float]:
    """Parse any scope reply into a float in SI base units.

    Handles both reply dialects this instrument uses:
        settings     -> '1.00V', '10ms', '500uS'    (unit-suffixed)
        measurements -> '1.000000e+03'              (scientific, no unit)

    Returns None for enum replies such as 'ON' / 'DC' / 'Trig'd'.

        >>> parse_value('10ms')
        0.01
        >>> parse_value('1.000000e+03')
        1000.0
        >>> parse_value('ON') is None
        True
    """
    if text is None:
        return None
    m = _VALUE_RE.match(text.strip())
    if not m:
        return None
    number, suffix = m.groups()
    prefix = ""
    # A prefix only counts if a unit letter follows it ('10ms' -> 'm' + 's',
    # but '5V' -> no prefix, and bare '1000' -> no suffix at all).
    if len(suffix) >= 2 and suffix[0] in "nu\u00b5mkKMG":
        prefix = suffix[0]
    try:
        return float(number) * _SI_PREFIX.get(prefix, 1.0)
    except ValueError:
        return None


def format_value(value: Union[float, int, str], unit: str) -> str:
    """Render a float the way this firmware's Real parameters expect.

    Used for continuous (Real) parameters such as trigger level and holdoff.
    Discrete parameters must use snap_token() instead.

        >>> format_value(1e-3, 's')
        '1.0ms'
        >>> format_value(0.5, 'V')
        '500.0mV'
    """
    if isinstance(value, str):
        return value
    v = float(value)
    if v == 0:
        return f"0.0{unit}"
    sign = "-" if v < 0 else ""
    a = abs(v)
    for prefix, factor in (("G", 1e9), ("M", 1e6), ("k", 1e3), ("", 1.0),
                           ("m", 1e-3), ("u", 1e-6), ("n", 1e-9)):
        if a >= factor:
            return f"{sign}{a / factor:.1f}{prefix}{unit}"
    return f"{sign}{a / 1e-9:.1f}n{unit}"


def snap_token(value: Union[float, int, str],
               tokens: Sequence[str]) -> str:
    """Map a numeric value onto the nearest token from a discrete ladder.

    Strings pass through untouched, so you can always force an exact token.

        >>> snap_token(1e-3, Horizontal.TIMEBASES)
        '1.0ms'
        >>> snap_token(0.003, Horizontal.TIMEBASES)
        '2.0ms'
        >>> snap_token('5.0ms', Horizontal.TIMEBASES)
        '5.0ms'
    """
    if isinstance(value, str):
        return value
    target = float(value)
    best, best_err = tokens[0], float("inf")
    for tok in tokens:
        parsed = parse_value(tok)
        if parsed is None:
            continue
        err = abs(parsed - target)
        if err < best_err:
            best, best_err = tok, err
    return best


def _normalise_bool(value: Any) -> str:
    if isinstance(value, str):
        return value.upper()
    return "ON" if value else "OFF"


def _is_on(reply: Optional[str]) -> Optional[bool]:
    if reply is None:
        return None
    return reply.strip().upper() in ("ON", "1", "TRUE")


def _as_channel(ch: Union[int, str]) -> str:
    """1 -> 'CH1';  'ch2' -> 'CH2';  'CH3' -> 'CH3'."""
    if isinstance(ch, int):
        return f"CH{ch}"
    s = str(ch).strip().upper()
    return s if s.startswith("CH") else f"CH{s}"


def _as_digit(ch: Union[int, str]) -> str:
    """Channel as a bare digit -- required by two-channel :MEASure items."""
    if isinstance(ch, int):
        return str(ch)
    return str(ch).strip().upper().lstrip("CH") or "1"


# ===========================================================================
#  Transports
# ===========================================================================

class _VisaTransport:
    """USBTMC or LXI via PyVISA + NI-VISA."""

    def __init__(self, resource: Optional[str] = None,
                 timeout_ms: int = 10000):
        try:
            import pyvisa
        except ImportError as exc:                        # pragma: no cover
            raise ScopeError(
                "pyvisa is not installed.  Run:  pip install pyvisa"
            ) from exc

        rm = pyvisa.ResourceManager()
        if resource is None:
            found = [r for r in rm.list_resources()
                     if "USB" in r.upper() or "TCPIP" in r.upper()]
            if not found:
                raise ScopeError(
                    "No VISA instrument found.\n"
                    "  - Is the status indicator GREEN?\n"
                    "  - Is the PC DSO software CLOSED? (USBTMC is exclusive)\n"
                    "  - Is NI-VISA installed and the PC rebooted?\n"
                    "  - If USB-powered, does the port supply 1.5 A or more?"
                )
            resource = found[0]

        self.resource_name = resource
        self._dev = rm.open_resource(resource)
        self._dev.timeout = timeout_ms
        self._dev.read_termination = "\n"
        self._dev.write_termination = "\n"

    def write(self, cmd: str) -> int:
        return self._dev.write(cmd)

    def read(self) -> str:
        return self._dev.read()

    def query(self, cmd: str) -> str:
        return self._dev.query(cmd)

    def read_raw(self) -> bytes:
        return self._dev.read_raw()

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


class _SocketTransport:
    """Raw TCP socket over LAN. Requires no VISA driver at all."""

    def __init__(self, host: str, port: int = 8866, timeout_s: float = 10.0):
        self.resource_name = f"TCP::{host}::{port}"
        self._timeout = timeout_s
        self._sock = socket.create_connection((host, port), timeout=timeout_s)
        self._sock.settimeout(timeout_s)

    def write(self, cmd: str) -> int:
        data = (cmd + "\n").encode()
        self._sock.sendall(data)
        return len(data)

    def read(self) -> str:
        chunks: List[bytes] = []
        while True:
            byte = self._sock.recv(1)
            if not byte or byte == b"\n":
                break
            chunks.append(byte)
        return b"".join(chunks).decode(errors="replace")

    def query(self, cmd: str) -> str:
        self.write(cmd)
        return self.read()

    def read_raw(self) -> bytes:
        return self._sock.recv(1 << 20)

    def clear(self) -> None:
        self._sock.settimeout(0.2)
        try:
            while self._sock.recv(4096):
                pass
        except Exception:
            pass
        self._sock.settimeout(self._timeout)

    def set_timeout(self, ms: int) -> None:
        self._timeout = ms / 1000.0
        self._sock.settimeout(self._timeout)

    def close(self) -> None:
        try:
            self._sock.close()
        except Exception:
            pass


# ===========================================================================
#  Sub-system base
# ===========================================================================

class _Node:
    """Common base: holds a back-reference to the Oscilloscope."""

    def __init__(self, scope: "Oscilloscope"):
        self._s = scope

    # -- discrete parameter ------------------------------------------------
    def _set_token(self, cmd: str, value: Any,
                   tokens: Sequence[str]) -> None:
        token = snap_token(value, tokens)
        self._s.write(f"{cmd} {token}")
        if self._s.verify:
            self._s._verify(cmd, token)

    # -- enumerated parameter ---------------------------------------------
    def _set_enum(self, cmd: str, value: str,
                  allowed: Sequence[str]) -> None:
        v = str(value).strip().upper()
        if v not in {a.upper() for a in allowed}:
            raise ValueError(f"{cmd}: {value!r} is not one of {list(allowed)}")
        self._s.write(f"{cmd} {v}")
        if self._s.verify:
            self._s._verify(cmd, v)

    # -- continuous (Real) parameter --------------------------------------
    def _set_real(self, cmd: str, value: Any, unit: str = "") -> None:
        text = format_value(value, unit) if unit else str(value)
        self._s.write(f"{cmd} {text}")
        if self._s.verify:
            self._s._verify(cmd, text)

    # -- raw ---------------------------------------------------------------
    def _set_raw(self, cmd: str, value: Any) -> None:
        self._s.write(f"{cmd} {value}")

    def _get(self, cmd: str) -> Optional[str]:
        return self._s.query(f"{cmd}?")

    def _get_float(self, cmd: str) -> Optional[float]:
        return parse_value(self._get(cmd))


# ===========================================================================
#  Channel  --  :CH<n>:*
# ===========================================================================

class Channel(_Node):
    """One analogue input channel.

    Vertical sensitivity is 2 mV/div to 5 V/div in a discrete 1-2-5 ladder.
    Values are referred to the BNC connector, NOT the probe tip -- with a
    x10 probe, ':CH1:SCALe 1mv' gives 10 mV/div at the tip.
    """

    #: :CH<n>:SCALe discrete tokens (default '1v')
    SCALES = ("2mv", "5mv", "10mv", "20mv", "50mv", "100mv",
              "200mv", "500mv", "1v", "2v", "5v")

    #: :CH<n>:COUPling  -- DEFAULT IS AC
    COUPLINGS = ("AC", "DC", "GND")

    #: :CH<n>:BANDwidth -- 'OFF' means full bandwidth
    BANDWIDTHS = ("OFF", "20M")

    def __init__(self, scope: "Oscilloscope", n: int):
        super().__init__(scope)
        self.n = int(n)
        self._root = f":CH{self.n}"

        #: Attenuation present in the signal path.
        #:   1.0  -> direct BNC coax (no divider)
        #:   10.0 -> supplied passive probe with its switch on X10
        #: SCPI cannot read the GUI's Probe Rate, so mirror it here.
        #: Applied to voltage measurements by Measure.item().
        self.probe_rate: float = 1.0

    def __repr__(self) -> str:
        return f"<Channel CH{self.n} probe_rate={self.probe_rate}>"

    # ---- :CH<n>:DISPlay --------------------------------------------------
    @property
    def display(self) -> Optional[bool]:
        return _is_on(self._get(f"{self._root}:DISPlay"))

    @display.setter
    def display(self, on: Union[bool, str]) -> None:
        self._set_enum(f"{self._root}:DISPlay",
                       _normalise_bool(on), ("ON", "OFF"))

    def on(self) -> "Channel":
        self.display = True
        return self

    def off(self) -> "Channel":
        self.display = False
        return self

    # ---- :CH<n>:COUPling -------------------------------------------------
    @property
    def coupling(self) -> Optional[str]:
        return self._get(f"{self._root}:COUPling")

    @coupling.setter
    def coupling(self, mode: str) -> None:
        self._set_enum(f"{self._root}:COUPling", mode, self.COUPLINGS)

    # ---- :CH<n>:SCALe (volts/div, discrete) ------------------------------
    @property
    def scale(self) -> Optional[float]:
        """Volts per division, as seen at the BNC connector."""
        return self._get_float(f"{self._root}:SCALe")

    @scale.setter
    def scale(self, volts_per_div: Union[float, str]) -> None:
        self._set_token(f"{self._root}:SCALe", volts_per_div, self.SCALES)

    @property
    def scale_at_probe(self) -> Optional[float]:
        """Volts per division referred to the probe tip (scale x probe_rate)."""
        v = self.scale
        return None if v is None else v * self.probe_rate

    # ---- :CH<n>:OFFSet ---------------------------------------------------
    @property
    def offset(self) -> Optional[float]:
        return self._get_float(f"{self._root}:OFFSet")

    @offset.setter
    def offset(self, volts: Union[float, str]) -> None:
        self._set_real(f"{self._root}:OFFSet", volts, unit="V")

    # ---- :CH<n>:BANDwidth ------------------------------------------------
    @property
    def bandwidth(self) -> Optional[str]:
        return self._get(f"{self._root}:BANDwidth")

    @bandwidth.setter
    def bandwidth(self, limit: str) -> None:
        self._set_enum(f"{self._root}:BANDwidth", limit, self.BANDWIDTHS)

    # ---- :CH<n>:INVErse  (note the spelling: INVErse, not INVert) --------
    @property
    def inverse(self) -> Optional[bool]:
        return _is_on(self._get(f"{self._root}:INVErse"))

    @inverse.setter
    def inverse(self, on: Union[bool, str]) -> None:
        self._set_enum(f"{self._root}:INVErse",
                       _normalise_bool(on), ("ON", "OFF"))

    # ---- convenience -----------------------------------------------------
    def setup(self, *, display: Optional[bool] = None,
              coupling: Optional[str] = None,
              scale: Optional[Union[float, str]] = None,
              offset: Optional[float] = None,
              bandwidth: Optional[str] = None,
              inverse: Optional[bool] = None,
              probe_rate: Optional[float] = None) -> "Channel":
        """Apply several channel settings in one call."""
        if probe_rate is not None:
            self.probe_rate = float(probe_rate)
        if display is not None:
            self.display = display
        if coupling is not None:
            self.coupling = coupling
        if scale is not None:
            self.scale = scale
        if offset is not None:
            self.offset = offset
        if bandwidth is not None:
            self.bandwidth = bandwidth
        if inverse is not None:
            self.inverse = inverse
        return self

    def state(self) -> Dict[str, Any]:
        return {
            "display": self.display,
            "coupling": self.coupling,
            "scale": self.scale,
            "offset": self.offset,
            "bandwidth": self.bandwidth,
            "inverse": self.inverse,
            "probe_rate": self.probe_rate,
        }


# ===========================================================================
#  Horizontal  --  :HORIzontal:*
# ===========================================================================

class Horizontal(_Node):
    """Timebase. :HORIzontal:SCALe is DISCRETE -- exact tokens only.

    This is why '1e-3', '0.001' and '1ms' were all silently ignored while
    '1.0ms' worked. Note the mantissa convention: decade-starting values
    carry '.0' ('1.0us', '2.0ms') while others do not ('10ns', '500us').
    """

    #: :HORIzontal:SCALe discrete tokens (default '1.0ms')
    TIMEBASES = (
        "2.0ns", "5.0ns", "10ns", "20ns", "50ns", "100ns", "200ns", "500ns",
        "1.0us", "2.0us", "5.0us", "10us", "20us", "50us", "100us", "200us",
        "500us",
        "1.0ms", "2.0ms", "5.0ms", "10ms", "20ms", "50ms", "100ms", "200ms",
        "500ms",
        "1.0s", "2.0s", "5.0s", "10s", "20s", "50s", "100s",
    )

    @property
    def scale(self) -> Optional[float]:
        """Seconds per division."""
        return self._get_float(":HORIzontal:SCALe")

    @scale.setter
    def scale(self, seconds_per_div: Union[float, str]) -> None:
        self._set_token(":HORIzontal:SCALe", seconds_per_div, self.TIMEBASES)

    @property
    def offset(self) -> Optional[float]:
        """Horizontal (trigger) position, in seconds."""
        return self._get_float(":HORIzontal:OFFSet")

    @offset.setter
    def offset(self, seconds: Union[float, str]) -> None:
        self._set_real(":HORIzontal:OFFSet", seconds, unit="s")

    def valid_scales(self) -> List[float]:
        """Every selectable timebase, in seconds."""
        return [parse_value(t) for t in self.TIMEBASES]

    def state(self) -> Dict[str, Any]:
        return {"scale": self.scale, "offset": self.offset}


# ===========================================================================
#  Acquire  --  :ACQuire:*
# ===========================================================================

class Acquire(_Node):
    """Acquisition mode and memory depth.

    Sampling rate depends on timebase, memory depth and the number of active
    channels (see 'Sampling Rate Conversion Rule' in the manual) -- some
    combinations are unreachable and will be silently refused.
    """

    MODES = ("SAMP", "PEAK", "AVER")
    AVERAGE_RANGE = (1, 128)

    @property
    def mode(self) -> Optional[str]:
        return self._get(":ACQuire:MODE")

    @mode.setter
    def mode(self, m: str) -> None:
        self._set_enum(":ACQuire:MODE", m, self.MODES)

    @property
    def depmem(self) -> Optional[str]:
        """Memory depth."""
        return self._get(":ACQuire:DEPMEM")

    @depmem.setter
    def depmem(self, depth: Union[str, int]) -> None:
        self._set_raw(":ACQuire:DEPMEM", str(depth).upper())

    def average(self, count: int) -> "Acquire":
        """Averaging mode. Valid count range is 1..128."""
        lo, hi = self.AVERAGE_RANGE
        if not lo <= int(count) <= hi:
            raise ValueError(f"Average count must be {lo}..{hi}")
        self._s.write(f":ACQuire:MODE AVER {int(count)}")
        return self

    def state(self) -> Dict[str, Any]:
        return {"mode": self.mode, "depmem": self.depmem}


# ===========================================================================
#  Trigger sub-trees
# ===========================================================================

class _EdgeTrigger(_Node):
    """:TRIGger:SINGle:EDGE:*"""
    _R = ":TRIGger:SINGle:EDGE"
    SLOPES = ("RISE", "FALL", "RFAL")
    COUPLINGS = ("AC", "DC", "HF", "LF")

    @property
    def source(self) -> Optional[str]:
        return self._get(f"{self._R}:SOURce")

    @source.setter
    def source(self, ch: Union[int, str]) -> None:
        self._set_raw(f"{self._R}:SOURce", _as_channel(ch))

    @property
    def coupling(self) -> Optional[str]:
        return self._get(f"{self._R}:COUPling")

    @coupling.setter
    def coupling(self, mode: str) -> None:
        self._set_raw(f"{self._R}:COUPling", str(mode).upper())

    @property
    def slope(self) -> Optional[str]:
        return self._get(f"{self._R}:SLOPe")

    @slope.setter
    def slope(self, s: str) -> None:
        self._set_raw(f"{self._R}:SLOPe", str(s).upper())

    @property
    def level(self) -> Optional[float]:
        return self._get_float(f"{self._R}:LEVel")

    @level.setter
    def level(self, volts: Union[float, str]) -> None:
        self._set_real(f"{self._R}:LEVel", volts, unit="V")

    def setup(self, *, source=None, slope=None, level=None,
              coupling=None) -> "_EdgeTrigger":
        if source is not None:
            self.source = source
        if coupling is not None:
            self.coupling = coupling
        if slope is not None:
            self.slope = slope
        if level is not None:
            self.level = level
        return self


class _VideoTrigger(_Node):
    """:TRIGger:SINGle:VIDeo:*"""
    _R = ":TRIGger:SINGle:VIDeo"

    @property
    def source(self) -> Optional[str]:
        return self._get(f"{self._R}:SOURce")

    @source.setter
    def source(self, ch: Union[int, str]) -> None:
        self._set_raw(f"{self._R}:SOURce", _as_channel(ch))

    @property
    def modulation(self) -> Optional[str]:
        """Video standard (e.g. PAL / NTSC)."""
        return self._get(f"{self._R}:MODU")

    @modulation.setter
    def modulation(self, m: str) -> None:
        self._set_raw(f"{self._R}:MODU", str(m).upper())

    @property
    def sync(self) -> Optional[str]:
        """Line / Field / Odd field / Even field."""
        return self._get(f"{self._R}:SYNC")

    @sync.setter
    def sync(self, s: str) -> None:
        self._set_raw(f"{self._R}:SYNC", str(s).upper())

    @property
    def line_number(self) -> Optional[float]:
        return self._get_float(f"{self._R}:LNUM")

    @line_number.setter
    def line_number(self, n: Union[int, str]) -> None:
        # Integer parameter -- a decimal point causes errors or odd results.
        self._set_raw(f"{self._R}:LNUM", str(int(n)))


class _SlopeTrigger(_Node):
    """:TRIGger:SINGle:SLOPe:*"""
    _R = ":TRIGger:SINGle:SLOPe"

    @property
    def upper_level(self) -> Optional[float]:
        return self._get_float(f"{self._R}:ULevel")

    @upper_level.setter
    def upper_level(self, volts: Union[float, str]) -> None:
        self._set_real(f"{self._R}:ULevel", volts, unit="V")

    @property
    def lower_level(self) -> Optional[float]:
        return self._get_float(f"{self._R}:LLevel")

    @lower_level.setter
    def lower_level(self, volts: Union[float, str]) -> None:
        self._set_real(f"{self._R}:LLevel", volts, unit="V")

    @property
    def source(self) -> Optional[str]:
        return self._get(f"{self._R}:SOURce")

    @source.setter
    def source(self, ch: Union[int, str]) -> None:
        self._set_raw(f"{self._R}:SOURce", _as_channel(ch))

    @property
    def time(self) -> Optional[float]:
        return self._get_float(f"{self._R}:TIME")

    @time.setter
    def time(self, seconds: Union[float, str]) -> None:
        self._set_real(f"{self._R}:TIME", seconds, unit="s")

    @property
    def when(self) -> Optional[str]:
        return self._get(f"{self._R}:WHEN")

    @when.setter
    def when(self, condition: str) -> None:
        self._set_raw(f"{self._R}:WHEN", str(condition).upper())


class _PulseTrigger(_Node):
    """:TRIGger:SINGle:PULSe:*"""
    _R = ":TRIGger:SINGle:PULSe"

    @property
    def source(self) -> Optional[str]:
        return self._get(f"{self._R}:SOURce")

    @source.setter
    def source(self, ch: Union[int, str]) -> None:
        self._set_raw(f"{self._R}:SOURce", _as_channel(ch))

    @property
    def time(self) -> Optional[float]:
        return self._get_float(f"{self._R}:TIME")

    @time.setter
    def time(self, seconds: Union[float, str]) -> None:
        self._set_real(f"{self._R}:TIME", seconds, unit="s")

    @property
    def coupling(self) -> Optional[str]:
        return self._get(f"{self._R}:COUPling")

    @coupling.setter
    def coupling(self, mode: str) -> None:
        self._set_raw(f"{self._R}:COUPling", str(mode).upper())

    @property
    def when(self) -> Optional[str]:
        """+Width / -Width condition."""
        return self._get(f"{self._R}:WHEN")

    @when.setter
    def when(self, condition: str) -> None:
        self._set_raw(f"{self._R}:WHEN", str(condition))


class Trigger(_Node):
    """:TRIGger:*

    :TRIGger:STATUS is read-only and returns one of:
        Trig'd | Scan | Stop | Error | ReSyncing | AutoSet
    """

    SWEEPS = ("AUTO", "NORMal", "SINGle")
    MODES = ("EDGE", "VIDeo", "SLOPe", "PULSe")

    def __init__(self, scope: "Oscilloscope"):
        super().__init__(scope)
        self.edge = _EdgeTrigger(scope)
        self.video = _VideoTrigger(scope)
        self.slope = _SlopeTrigger(scope)
        self.pulse = _PulseTrigger(scope)

    # ---- :TRIGger:STATUS (read-only) -------------------------------------
    @property
    def status(self) -> Optional[str]:
        return self._get(":TRIGger:STATUS")

    @property
    def is_running(self) -> bool:
        s = (self.status or "").upper()
        return s.startswith("TRIG") or s.startswith("SCAN")

    # ---- actions ---------------------------------------------------------
    def force(self) -> "Trigger":
        """Force a single trigger event."""
        self._s.write(":TRIGger:FORCe")
        return self

    def half(self) -> "Trigger":
        """Set the trigger level to the vertical midpoint of the signal."""
        self._s.write(":TRIGger:HALF")
        return self

    # ---- :TRIGger:TYPE ---------------------------------------------------
    @property
    def type(self) -> Optional[str]:
        return self._get(":TRIGger:TYPE")

    @type.setter
    def type(self, t: str) -> None:
        self._set_raw(":TRIGger:TYPE", str(t).upper())

    # ---- :TRIGger:SINGle:* ----------------------------------------------
    @property
    def mode(self) -> Optional[str]:
        """EDGE / VIDeo / SLOPe / PULSe."""
        return self._get(":TRIGger:SINGle:MODE")

    @mode.setter
    def mode(self, m: str) -> None:
        self._set_raw(":TRIGger:SINGle:MODE", str(m).upper())

    @property
    def sweep(self) -> Optional[str]:
        """AUTO / NORMal / SINGle.

        AUTO free-runs and 'could capture the signal without set trigger
        condition' -- the right choice for a DC level with no edges.
        """
        return self._get(":TRIGger:SINGle:SWEep")

    @sweep.setter
    def sweep(self, s: str) -> None:
        self._set_raw(":TRIGger:SINGle:SWEep", str(s).upper())

    @property
    def holdoff(self) -> Optional[float]:
        """Holdoff time. A Real parameter -- accepts scientific notation."""
        return self._get_float(":TRIGger:SINGle:HOLDoff")

    @holdoff.setter
    def holdoff(self, seconds: Union[float, str]) -> None:
        self._set_real(":TRIGger:SINGle:HOLDoff", seconds, unit="s")

    # ---- convenience -----------------------------------------------------
    def edge_on(self, channel: Union[int, str] = 1, level: float = 0.0,
                slope: str = "RISE", sweep: str = "AUTO") -> "Trigger":
        """Configure a standard edge trigger in one call."""
        self.mode = "EDGE"
        self.sweep = sweep
        self.edge.setup(source=channel, slope=slope, level=level)
        return self

    def free_run(self) -> "Trigger":
        """Switch to AUTO sweep -- acquires even with no trigger event.

        Use this for DC levels and other signals with no edges.
        """
        self.sweep = "AUTO"
        return self

    def state(self) -> Dict[str, Any]:
        return {
            "status": self.status,
            "type": self.type,
            "mode": self.mode,
            "sweep": self.sweep,
            "holdoff": self.holdoff,
        }


# ===========================================================================
#  Measure  --  :MEASure:*
# ===========================================================================

class Measure(_Node):
    """Automatic measurements.

    THREE NON-OBVIOUS REQUIREMENTS, all handled for you by item():

      1. :MEASure:<item>? takes NO channel argument. It returns the value for
         the CURRENT channel, which is set separately by :MEASure:SOURce.
      2. :MEASure:DISPlay defaults to OFF after *RST. Measurements read zero
         until it is turned ON.
      3. :MEASure:TIMer (refresh interval) defaults to 200 ms, so a query
         issued immediately after :RUN can catch a stale value.

    A reply of 9.900000e+36 means "not possible to be calculated" -- e.g.
    FREQuency on a flat DC level. item() maps that to None.
    """

    #: Single-channel items  :MEASure:<item>?
    ITEMS: Dict[str, str] = {
        # --- voltage ---
        "vmax": "VMAX", "vmin": "VMIN", "vpp": "VPP", "vtop": "VTOP",
        "vbase": "VBASE", "vamp": "VAMP", "vavg": "VAVG", "vrms": "VRMS",
        "crms": "CRMS",
        "overshoot": "OVERshoot", "preshoot": "PREShoot",
        # --- time ---
        "period": "PERiod", "frequency": "FREQuency",
        "rise_time": "RTIMe", "fall_time": "FTIMe",
        "pos_width": "PWIDth", "neg_width": "NWIDth",
        "pos_duty": "PDUTy", "neg_duty": "NDUTy",
        # --- area ---
        "area": "AREA", "cycle_area": "CARea",
        # --- counts ---
        "pos_pulses": "PPULsecount", "neg_pulses": "NPULsecount",
        "rising_edges": "REDGecount", "falling_edges": "FEDGecount",
    }

    #: Two-channel items  :MEASure:<item>? <cha>,<chb>  (bare digits!)
    DUAL_ITEMS: Dict[str, str] = {
        "rise_delay": "RDELay", "fall_delay": "FDELay",
        "rise_phase": "RPHase", "fall_phase": "FPHase",
        "frr_delay": "FRRDelay", "frf_delay": "FRFDelay",
        "ffr_delay": "FFRDelay", "fff_delay": "FFFDelay",
        "lrr_delay": "LRRDelay", "lrf_delay": "LRFDelay",
        "lfr_delay": "LFRDelay", "lff_delay": "LFFDelay",
    }

    #: Items whose value scales with probe attenuation
    _VOLTAGE_ITEMS = {
        "vmax", "vmin", "vpp", "vtop", "vbase", "vamp", "vavg", "vrms", "crms",
    }
    #: Ratios and counts are dimensionless -- never scaled
    _UNSCALED_ITEMS = {
        "overshoot", "preshoot", "pos_duty", "neg_duty",
        "pos_pulses", "neg_pulses", "rising_edges", "falling_edges",
    }

    def __init__(self, scope: "Oscilloscope"):
        super().__init__(scope)
        self._source_cache: Optional[str] = None
        self._display_on = False

    # ---- :MEASure:DISPlay ------------------------------------------------
    @property
    def display(self) -> Optional[bool]:
        return _is_on(self._get(":MEASure:DISPlay"))

    @display.setter
    def display(self, on: Union[bool, str]) -> None:
        self._set_raw(":MEASure:DISPlay", _normalise_bool(on))
        self._display_on = bool(_is_on(_normalise_bool(on)))

    # ---- :MEASure:TIMer --------------------------------------------------
    @property
    def timer(self) -> Optional[float]:
        """Measurement refresh interval, seconds. Default 200 ms, min 20 ms."""
        return self._get_float(":MEASure:TIMer")

    @timer.setter
    def timer(self, seconds: Union[float, str]) -> None:
        if isinstance(seconds, (int, float)) and float(seconds) < 0.02:
            raise ValueError("Measurement timer minimum is 20 ms")
        self._set_real(":MEASure:TIMer", seconds, unit="s")

    # ---- :MEASure:SOURce -------------------------------------------------
    @property
    def source(self) -> Optional[str]:
        return self._get(":MEASure:SOURce")

    @source.setter
    def source(self, ch: Union[int, str]) -> None:
        name = _as_channel(ch)
        self._set_raw(":MEASure:SOURce", name)
        self._source_cache = name

    # ---- :MEASure:OVERflow -----------------------------------------------
    @property
    def overflow(self) -> Optional[str]:
        """Whether the current measurement is out of range (signal clipped)."""
        return self._get(":MEASure:OVERflow")

    @property
    def is_overflowing(self) -> bool:
        return (self.overflow or "").strip().upper() in ("TRUE", "ON", "1")

    # ---- preparation -----------------------------------------------------
    def prepare(self, channel: Union[int, str] = 1,
                timer: float = 0.02) -> "Measure":
        """Make the measurement subsystem ready: source, display ON, timer."""
        self.source = channel
        self.display = True
        try:
            self.timer = timer
        except Exception:
            pass
        return self

    def _ensure(self, channel: Union[int, str]) -> None:
        name = _as_channel(channel)
        if self._source_cache != name:
            self.source = name
        if not self._display_on:
            self.display = True

    # ---- reading ---------------------------------------------------------
    def item(self, name: str, channel: Union[int, str] = 1, *,
             raw: bool = False) -> Optional[float]:
        """Read one measurement item.

        Sets :MEASure:SOURce and forces :MEASure:DISPlay ON automatically.
        Voltage items are multiplied by Channel.probe_rate unless raw=True.
        Returns None when the instrument reports 9.900000e+36.
        """
        key = name.lower().replace(" ", "_")
        mnemonic = self.ITEMS.get(key, name)
        self._ensure(channel)

        reply = self._s.query(f":MEASure:{mnemonic}?")
        value = parse_value(reply)

        if value is None:
            return None
        if value >= NOT_CALCULABLE_SENTINEL * 0.99:
            return None                      # not possible to calculate

        if raw or key not in self._VOLTAGE_ITEMS:
            return value
        n = int(_as_digit(channel))
        return value * self._s.ch[n].probe_rate

    def raw_item(self, name: str, channel: Union[int, str] = 1
                 ) -> Optional[float]:
        """Read an item exactly as the firmware reports it (BNC-referred)."""
        return self.item(name, channel, raw=True)

    def dual(self, name: str, cha: Union[int, str],
             chb: Union[int, str]) -> Optional[float]:
        """Read a two-channel item, e.g. delay or phase between CHa and CHb.

        Channels are passed as bare digits, per the manual's {1|2|3|4}.
        """
        key = name.lower().replace(" ", "_")
        mnemonic = self.DUAL_ITEMS.get(key, name)
        reply = self._s.query(
            f":MEASure:{mnemonic}? {_as_digit(cha)},{_as_digit(chb)}"
        )
        value = parse_value(reply)
        if value is None or value >= NOT_CALCULABLE_SENTINEL * 0.99:
            return None
        return value

    def all(self, channel: Union[int, str] = 1
            ) -> Dict[str, Optional[float]]:
        """Read every single-channel item. None = not calculable."""
        self._ensure(channel)
        return {name: self.item(name, channel) for name in self.ITEMS}

    def voltages(self, channel: Union[int, str] = 1
                 ) -> Dict[str, Optional[float]]:
        """Read only the voltage items (probe-corrected)."""
        self._ensure(channel)
        return {n: self.item(n, channel) for n in self._VOLTAGE_ITEMS}

    def discover(self, channel: Union[int, str] = 1) -> Dict[str, bool]:
        """Probe which mnemonics this firmware actually answers."""
        self._ensure(channel)
        out: Dict[str, bool] = {}
        for name, mnemonic in self.ITEMS.items():
            try:
                reply = self._s.query(f":MEASure:{mnemonic}?")
                out[name] = bool(reply and reply.strip())
            except Exception:
                out[name] = False
        return out

    # ---- named shortcuts -------------------------------------------------
    def vmax(self, ch=1):          return self.item("vmax", ch)
    def vmin(self, ch=1):          return self.item("vmin", ch)
    def vpp(self, ch=1):           return self.item("vpp", ch)
    def vtop(self, ch=1):          return self.item("vtop", ch)
    def vbase(self, ch=1):         return self.item("vbase", ch)
    def vamp(self, ch=1):          return self.item("vamp", ch)
    def vavg(self, ch=1):          return self.item("vavg", ch)
    def vrms(self, ch=1):          return self.item("vrms", ch)
    def crms(self, ch=1):          return self.item("crms", ch)
    def overshoot(self, ch=1):     return self.item("overshoot", ch)
    def preshoot(self, ch=1):      return self.item("preshoot", ch)
    def period(self, ch=1):        return self.item("period", ch)
    def frequency(self, ch=1):     return self.item("frequency", ch)
    def rise_time(self, ch=1):     return self.item("rise_time", ch)
    def fall_time(self, ch=1):     return self.item("fall_time", ch)
    def pos_width(self, ch=1):     return self.item("pos_width", ch)
    def neg_width(self, ch=1):     return self.item("neg_width", ch)
    def pos_duty(self, ch=1):      return self.item("pos_duty", ch)
    def neg_duty(self, ch=1):      return self.item("neg_duty", ch)
    def area(self, ch=1):          return self.item("area", ch)
    def cycle_area(self, ch=1):    return self.item("cycle_area", ch)
    def pos_pulses(self, ch=1):    return self.item("pos_pulses", ch)
    def neg_pulses(self, ch=1):    return self.item("neg_pulses", ch)
    def rising_edges(self, ch=1):  return self.item("rising_edges", ch)
    def falling_edges(self, ch=1): return self.item("falling_edges", ch)

    def delay(self, cha=1, chb=2, edge="rise") -> Optional[float]:
        """Delay between CHa and CHb at the rising or falling edge."""
        key = "rise_delay" if str(edge).lower().startswith("r") \
            else "fall_delay"
        return self.dual(key, cha, chb)

    def phase(self, cha=1, chb=2, edge="rise") -> Optional[float]:
        """Phase between CHa and CHb at the rising or falling edge."""
        key = "rise_phase" if str(edge).lower().startswith("r") \
            else "fall_phase"
        return self.dual(key, cha, chb)


# ===========================================================================
#  Waveform  --  :WAVeform:*
# ===========================================================================

class Waveform(_Node):
    """Raw waveform capture.

    Bulk transfer follows BEGin -> PREamble -> RANGe -> FETCh -> END.
    Like :MEASure, sample values are referred to the BNC connector, so apply
    Channel.probe_rate yourself when decoding.
    """

    def data(self, channel: Union[int, str] = 1) -> Optional[str]:
        """:WAVeform:DATA? -- single-shot read."""
        return self._s.query(f":WAVeform:DATA? {_as_channel(channel)}")

    def begin(self, channel: Union[int, str] = 1) -> None:
        self._s.write(f":WAVeform:BEGin {_as_channel(channel)}")

    def preamble(self) -> Optional[str]:
        """Acquisition metadata needed to scale the raw samples."""
        return self._s.query(":WAVeform:PREamble?")

    def range(self, start: int, count: int) -> None:
        self._s.write(f":WAVeform:RANGe {int(start)},{int(count)}")

    def fetch(self) -> Optional[str]:
        return self._s.query(":WAVeform:FETCh?")

    def end(self) -> None:
        self._s.write(":WAVeform:END")

    def capture(self, channel: Union[int, str] = 1,
                start: int = 0, count: int = 1000) -> Dict[str, Any]:
        """Run the full BEGin -> PREamble -> RANGe -> FETCh -> END sequence."""
        self.begin(channel)
        try:
            pre = self.preamble()
            self.range(start, count)
            raw = self.fetch()
        finally:
            self.end()
        return {"channel": _as_channel(channel), "preamble": pre, "raw": raw}

    @staticmethod
    def decode(codes: Sequence[int], volts_per_div: float,
               offset: float = 0.0, probe_rate: float = 1.0,
               adc_per_div: int = 25, zero_code: int = 128) -> List[float]:
        """Convert raw ADC codes to volts.

            V = (code - zero_code) / adc_per_div * volts_per_div - offset

        adc_per_div and zero_code are PLACEHOLDERS -- take the real constants
        from 'Calculation Tips Towards Waveform Data' in the manual, or from
        the preamble. volts_per_div should be the BNC-referred :CH<n>:SCALe;
        probe_rate then refers the result back to the probe tip.
        """
        return [
            ((code - zero_code) / adc_per_div * volts_per_div - offset)
            * probe_rate
            for code in codes
        ]


# ===========================================================================
#  LAN  --  :LAN:*
# ===========================================================================

class Lan(_Node):
    """Network configuration. Settable over USB as well as over LAN."""

    @property
    def device(self) -> Optional[str]:
        return self._get(":LAN:DEVice")

    @device.setter
    def device(self, v: str) -> None:
        self._set_raw(":LAN:DEVice", v)

    @property
    def protocol(self) -> Optional[str]:
        return self._get(":LAN:PROTocol")

    @protocol.setter
    def protocol(self, v: str) -> None:
        self._set_raw(":LAN:PROTocol", str(v).upper())

    @property
    def ip(self) -> Optional[str]:
        return self._get(":LAN:IPADdress")

    @ip.setter
    def ip(self, addr: str) -> None:
        self._set_raw(":LAN:IPADdress", addr)

    @property
    def mask(self) -> Optional[str]:
        return self._get(":LAN:MASK")

    @mask.setter
    def mask(self, m: str) -> None:
        self._set_raw(":LAN:MASK", m)

    @property
    def gateway(self) -> Optional[str]:
        return self._get(":LAN:GATeway")

    @gateway.setter
    def gateway(self, g: str) -> None:
        self._set_raw(":LAN:GATeway", g)

    @property
    def dns(self) -> Optional[str]:
        return self._get(":LAN:DNS")

    @dns.setter
    def dns(self, d: str) -> None:
        self._set_raw(":LAN:DNS", d)

    @property
    def mac(self) -> Optional[str]:
        return self._get(":LAN:MAC")

    @mac.setter
    def mac(self, m: str) -> None:
        self._set_raw(":LAN:MAC", m)

    @property
    def port(self) -> Optional[float]:
        return self._get_float(":LAN:PORT")

    @port.setter
    def port(self, p: int) -> None:
        if not 0 <= int(p) <= 65535:
            raise ValueError("Port must be 0..65535")
        self._set_raw(":LAN:PORT", str(int(p)))

    def configure(self, ip: str, mask: str = "255.255.255.0",
                  gateway: Optional[str] = None, port: int = 8866) -> "Lan":
        """Set up networking in one call.

        For a direct cable, the first three IP octets must match the PC.
        Via a router, mask and gateway must match the router's.
        """
        self.ip = ip
        self.mask = mask
        if gateway:
            self.gateway = gateway
        self.port = port
        return self

    def state(self) -> Dict[str, Any]:
        return {
            "device": self.device, "protocol": self.protocol,
            "ip": self.ip, "mask": self.mask, "gateway": self.gateway,
            "dns": self.dns, "mac": self.mac, "port": self.port,
        }


# ===========================================================================
#  Oscilloscope
# ===========================================================================

class Oscilloscope:
    """Multicomp Pro MP720681 PC oscilloscope.

        scope = Oscilloscope.connect()                    # auto-find USB
        scope = Oscilloscope.connect("USB0::...::INSTR")  # explicit VISA
        scope = Oscilloscope.connect_socket("192.168.1.252", 8866)
    """

    N_CHANNELS = 4

    def __init__(self, transport, *, verify: bool = False,
                 settle: float = 0.25, retries: int = 3,
                 probe_rate: float = 1.0):
        self._t = transport
        self.verify = verify          # read back after every setter
        self.settle = settle          # pause after each write
        self.retries = retries        # retries on blank replies
        self.last_write_bytes: Optional[int] = None

        self.ch: Dict[int, Channel] = {
            n: Channel(self, n) for n in range(1, self.N_CHANNELS + 1)
        }
        for c in self.ch.values():
            c.probe_rate = float(probe_rate)
        self.ch1, self.ch2 = self.ch[1], self.ch[2]
        self.ch3, self.ch4 = self.ch[3], self.ch[4]

        self.horizontal = Horizontal(self)
        self.acquire = Acquire(self)
        self.trigger = Trigger(self)
        self.measure = Measure(self)
        self.waveform = Waveform(self)
        self.lan = Lan(self)

        self._handshake()

    # ---- construction ----------------------------------------------------
    @classmethod
    def connect(cls, resource: Optional[str] = None, *,
                timeout_ms: int = 10000, **kw) -> "Oscilloscope":
        """Open over USBTMC or LXI via VISA."""
        return cls(_VisaTransport(resource, timeout_ms), **kw)

    @classmethod
    def connect_socket(cls, host: str, port: int = 8866,
                       timeout_s: float = 10.0, **kw) -> "Oscilloscope":
        """Open a raw TCP socket. No VISA driver required."""
        return cls(_SocketTransport(host, port, timeout_s), **kw)

    # ---- context manager -------------------------------------------------
    def __enter__(self) -> "Oscilloscope":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def __repr__(self) -> str:
        return f"<Oscilloscope {self._t.resource_name}>"

    # ---- low-level I/O ---------------------------------------------------
    def _handshake(self) -> None:
        """Flush stale buffer contents, then warm up.

        A leftover terminator in the output queue shifts every subsequent
        read by one, producing empty replies. This clears that condition.
        """
        self._t.clear()
        time.sleep(0.3)
        try:
            self._t.query("*IDN?")        # warm-up, result discarded
        except Exception:
            pass

    def write(self, command: str) -> int:
        """Send a raw SCPI command. Returns bytes written (incl. '\\n')."""
        self.last_write_bytes = self._t.write(command)
        if self.settle:
            time.sleep(self.settle)
        return self.last_write_bytes

    def query(self, command: str,
              retries: Optional[int] = None) -> Optional[str]:
        """Send a raw SCPI query, retrying on blank replies."""
        attempts = self.retries if retries is None else retries
        for _ in range(max(1, attempts)):
            try:
                reply = self._t.query(command)
            except Exception:
                time.sleep(0.3)
                continue
            if reply and reply.strip():
                return reply.strip()
            time.sleep(0.3)
        return None

    def _verify(self, command: str, sent: str) -> None:
        got = self.query(f"{command}?")
        want, have = parse_value(sent), parse_value(got or "")
        if want is not None and have is not None:
            if abs(have - want) > 0.02 * max(abs(want), 1e-12):
                raise VerifyError(
                    f"{command}: sent {sent!r}, read back {got!r} "
                    f"({have:.6g} != {want:.6g})"
                )
        elif (got or "").upper() != sent.upper():
            raise VerifyError(f"{command}: sent {sent!r}, read back {got!r}")

    def clear(self) -> "Oscilloscope":
        """Flush the instrument's input and output buffers."""
        self._t.clear()
        return self

    def close(self) -> None:
        self._t.close()

    # ---- IEEE488.2 -------------------------------------------------------
    @property
    def idn(self) -> Optional[str]:
        """*IDN? -- e.g. 'multicomp MP720681 25480073 V2.0.2.011'."""
        return self.query("*IDN?")

    def reset(self, wait: float = 3.0) -> "Oscilloscope":
        """*RST -- restore factory settings.

        WARNING: this also sets :MEASure:DISPlay back to OFF and :CH<n>:
        COUPling back to AC. Measure.prepare() restores a usable state.
        """
        self.write("*RST")
        time.sleep(wait)
        self.measure._source_cache = None
        self.measure._display_on = False
        return self

    # ---- Other commands --------------------------------------------------
    def autoset(self, wait: float = 4.0, warn: bool = True
                ) -> "Oscilloscope":
        """:AUToset -- auto-configure scale, timebase and trigger.

        WARNING: discards any :CH<n>:SCALe / :HORIzontal:SCALe set beforehand,
        and needs a PERIODIC signal. On a flat DC level it may leave the
        vertical scale unchanged, keeping the signal off-screen.
        """
        if warn:
            print("[autoset] overrides manual scale/timebase settings")
        self.write(":AUToset")
        time.sleep(wait)
        return self

    def calibrate(self, wait: float = 10.0) -> "Oscilloscope":
        """:CALibrate -- self-calibration."""
        self.write(":CALibrate")
        time.sleep(wait)
        return self

    def run(self) -> "Oscilloscope":
        """:RUN -- start continuous acquisition."""
        self.write(":RUN")
        return self

    def stop(self) -> "Oscilloscope":
        """:STOP -- halt acquisition."""
        self.write(":STOP")
        return self

    # ---- high-level helpers ---------------------------------------------
    def quick_setup(self, channel: int = 1, *, scale: float = 1.0,
                    timebase: float = 1e-3, coupling: str = "DC",
                    probe_rate: float = 1.0,
                    sweep: str = "AUTO") -> "Oscilloscope":
        """Get from *RST to a measurable state in one call.

        Does everything the firmware will not do for you: turns the channel
        on, forces DC coupling (default is AC), snaps scale and timebase to
        valid tokens, free-runs the trigger, starts acquisition, and enables
        the measurement subsystem with a fast refresh.
        """
        ch = self.ch[channel]
        ch.probe_rate = float(probe_rate)
        ch.display = True
        ch.coupling = coupling
        ch.scale = scale
        self.horizontal.scale = timebase
        self.trigger.sweep = sweep
        self.run()
        self.measure.prepare(channel)
        time.sleep(1.0)
        return self

    def auto_range(self, channel: int = 1, settle: float = 0.6) -> Optional[float]:
        """Step the vertical scale up until the signal stops overflowing.

        An alternative to :AUToset for signals it cannot lock onto, such as
        a flat DC level. Returns the chosen volts/div, or None on failure.
        """
        ch = self.ch[channel]
        self.measure.prepare(channel)
        for token in Channel.SCALES:
            ch.scale = token
            time.sleep(settle)
            if not self.measure.is_overflowing:
                vpp = self.measure.vpp(channel)
                if vpp is not None:
                    return ch.scale
        return None

    def state(self) -> Dict[str, Any]:
        """Snapshot every readable setting -- useful for logging."""
        return {
            "idn": self.idn,
            "horizontal": self.horizontal.state(),
            "acquire": self.acquire.state(),
            "trigger": self.trigger.state(),
            "channels": {n: c.state() for n, c in self.ch.items()},
        }

    def diagnose(self, channel: int = 1) -> Dict[str, Any]:
        """Full read-out of why a measurement might be returning zero."""
        self.measure.prepare(channel)
        time.sleep(0.5)
        ch = self.ch[channel]
        report: Dict[str, Any] = {
            "idn": self.idn,
            "ch_display": ch.display,
            "ch_coupling": ch.coupling,
            "ch_scale": ch.scale,
            "ch_offset": ch.offset,
            "probe_rate": ch.probe_rate,
            "timebase": self.horizontal.scale,
            "trigger_status": self.trigger.status,
            "trigger_sweep": self.trigger.sweep,
            "measure_source": self.measure.source,
            "measure_display": self.measure.display,
            "measure_timer": self.measure.timer,
            "overflow": self.measure.overflow,
        }
        report["measurements"] = {
            k: self.measure.item(k, channel)
            for k in ("vpp", "vmax", "vmin", "vavg", "vrms", "frequency")
        }
        vals = report["measurements"]
        if all(v in (0.0, None) for v in vals.values()):
            report["verdict"] = (
                "All items zero or not calculable -- no signal is reaching "
                f"CH{channel}. Check that BOTH the BNC centre conductor and "
                "the shield (ground return) are connected, that the source "
                "output is enabled, and that the connector is fully seated."
            )
        elif report["ch_coupling"] and "AC" in str(report["ch_coupling"]).upper():
            report["verdict"] = (
                "Coupling is AC -- the DC component is shielded, so VAVG "
                "will read ~0. Set coupling to DC to measure a DC level."
            )
        else:
            report["verdict"] = "Signal present."
        return report

    def self_test(self, channel: int = 1) -> Dict[str, Any]:
        """Four-tier function check against the 3.3 V / 1 kHz compensator.

        Probe on CH<channel> with its switch at X10 (set probe_rate=10), tip
        and ground clamp on the built-in compensation output.
        """
        report: Dict[str, Any] = {"tier1_idn": self.idn}
        self.reset()
        self.quick_setup(channel, scale=1.0, timebase=1e-3, coupling="DC",
                         probe_rate=self.ch[channel].probe_rate)

        ch = self.ch[channel]
        report["tier2_display"] = ch.display
        report["tier2_coupling"] = ch.coupling
        report["tier2_scale"] = ch.scale

        before = (ch.scale, self.horizontal.scale)
        self.autoset(warn=False)
        self.measure.prepare(channel)
        after = (ch.scale, self.horizontal.scale)
        report["tier3_before"] = before
        report["tier3_after"] = after
        report["tier3_changed"] = before != after
        report["tier3_trigger_status"] = self.trigger.status

        freq = self.measure.frequency(channel)
        vpp = self.measure.vpp(channel)
        report["tier4_frequency_hz"] = freq
        report["tier4_vpp_v"] = vpp
        report["tier4_freq_ok"] = freq is not None and abs(freq - 1000) < 50
        report["tier4_vpp_ok"] = vpp is not None and abs(vpp - 3.3) < 0.5
        return report


# ===========================================================================
#  Reference: every command line in Programming Manual v1.0.3
# ===========================================================================

COMMANDS: Dict[str, List[str]] = {
    "IEEE488.2": ["*IDN", "*RST"],
    "HORIzontal": [":HORIzontal:SCALe", ":HORIzontal:OFFSet"],
    "CH": [
        ":CH<n>:BANDwidth", ":CH<n>:DISPlay", ":CH<n>:COUPling",
        ":CH<n>:SCALe", ":CH<n>:OFFSet", ":CH<n>:INVErse",
    ],
    "ACQuire": [":ACQuire:MODE", ":ACQuire:DEPMEM"],
    "TRIGger": [
        ":TRIGger:STATUS", ":TRIGger:FORCe", ":TRIGger:HALF",
        ":TRIGger:TYPE", ":TRIGger:SINGle:MODE", ":TRIGger:SINGle:SWEep",
        ":TRIGger:SINGle:HOLDoff",
        ":TRIGger:SINGle:EDGE:SOURce", ":TRIGger:SINGle:EDGE:COUPling",
        ":TRIGger:SINGle:EDGE:SLOPe", ":TRIGger:SINGle:EDGE:LEVel",
        ":TRIGger:SINGle:VIDeo:SOURce", ":TRIGger:SINGle:VIDeo:MODU",
        ":TRIGger:SINGle:VIDeo:SYNC", ":TRIGger:SINGle:VIDeo:LNUM",
        ":TRIGger:SINGle:SLOPe:ULevel", ":TRIGger:SINGle:SLOPe:LLevel",
        ":TRIGger:SINGle:SLOPe:SOURce", ":TRIGger:SINGle:SLOPe:TIME",
        ":TRIGger:SINGle:SLOPe:WHEN",
        ":TRIGger:SINGle:PULSe:SOURce", ":TRIGger:SINGle:PULSe:TIME",
        ":TRIGger:SINGle:PULSe:COUPling", ":TRIGger:SINGle:PULSe:WHEN",
    ],
    "LAN": [
        ":LAN:DEVice", ":LAN:PROTocol", ":LAN:IPADdress", ":LAN:MASK",
        ":LAN:GATeway", ":LAN:DNS", ":LAN:MAC", ":LAN:PORT",
    ],
    "WAVeform": [
        ":WAVeform:DATA", ":WAVeform:BEGin", ":WAVeform:PREamble",
        ":WAVeform:RANGe", ":WAVeform:FETCh", ":WAVeform:END",
    ],
    "MEASure": [
        ":MEASure:DISPlay", ":MEASure:TIMer", ":MEASure:SOURce",
        ":MEASure:OVERflow", ":MEASure:<items>",
        ":MEASure:<items>? <cha>,<chb>",
    ],
    "Other": [":AUToset", ":CALibrate", ":RUN", ":STOP"],
}


# ===========================================================================
#  Demo / smoke test
# ===========================================================================

if __name__ == "__main__":
    import json

    with Oscilloscope.connect(probe_rate=1.0) as scope:
        print("Connected:", scope.idn)
        scope.reset()
        scope.quick_setup(1, scale=2.0, timebase=1e-3, coupling="DC")
        print(json.dumps(scope.diagnose(1), indent=2, default=str))
