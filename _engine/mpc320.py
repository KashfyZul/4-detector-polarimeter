"""
mpc320.py -- Pythonic driver for the Thorlabs MPC320 (3-paddle) and MPC220
(2-paddle) motorized fiber polarization controllers.

Unlike the other Thorlabs drivers in this folder (which speak SCPI text), the
MPC320 speaks the binary Thorlabs **APT protocol** ("Thorlabs Motion Controllers
Host-Controller Communications Protocol", DOC-103274 Issue 48).  This module
builds and decodes the binary messages for you, so you write Python, not hex.

    from mpc320 import PolarizationController

    with PolarizationController.connect("COM7") as pc:     # or connect() to auto-find
        print(pc.info())                      # model, serial, firmware
        pc.enable()                           # enable all paddles (needed before moving)
        pc.paddle[1].move_to(45.0)            # degrees, blocks until the move completes
        pc.paddle[2].move_to(90.0)
        pc.paddle[3].jog("+")                 # one jog step, size = paddle[3].jog_size
        print(pc.positions())                 # {1: 45.0, 2: 90.0, 3: ...}
        pc.velocity = 50                      # % of the maximum 400 deg/s
        pc.set_polarization(45, 90, 45)       # move all three at once

Transport: USB (a virtual COM port made by the FTDI chip) via pyserial,
115200 baud, 8 data bits, 1 stop bit, no parity, RTS/CTS handshake (protocol
document section 2.1 / 2.3).  The Thorlabs driver (installed with Kinesis or APT)
must be present so Windows creates the COM port.  Close Kinesis before running
this: only one program can own the port.

------------------------------------------------------------------------------
COMMANDS COVERED  (the complete MPC220/MPC320 list, protocol document p.28)
------------------------------------------------------------------------------
    MGMSG_MOD_IDENTIFY            0x0223   identify()          flash the LED
    MGMSG_MOD_SET_CHANENABLESTATE 0x0210   enable()/disable()  paddles on/off
    MGMSG_HW_DISCONNECT           0x0002   disconnect()
    MGMSG_HW_START_UPDATEMSGS     0x0011   start_updates()
    MGMSG_HW_STOP_UPDATEMSGS      0x0012   stop_updates()
    MGMSG_HW_REQ_INFO / GET_INFO  0x0005/6 info()
    MGMSG_MOT_MOVE_HOME / HOMED   0x0443/4 paddle.home()
    MGMSG_MOT_MOVE_ABSOLUTE       0x0453   paddle.move_to()
    MGMSG_MOT_MOVE_COMPLETED      0x0464   (awaited by every move)
    MGMSG_MOT_MOVE_JOG            0x046A   paddle.jog()
    MGMSG_MOT_MOVE_STOP / STOPPED 0x0465/6 paddle.stop() / stop_all()
    MGMSG_MOT_SET_EEPROMPARAMS    0x04B9   save_parameters()
    MGMSG_MOT_REQ/GET_USTATUSUPDATE 0x0490/1 paddle.status(), .position, .enabled
    MGMSG_POL_SET/REQ/GET_PARAMS  0x0530-2 velocity, home_position, jog sizes
    (MGMSG_HW_RESPONSE / HW_RICHRESPONSE 0x0080/1 -- error reports -- are
     decoded and raised as HardwareError.)

------------------------------------------------------------------------------
THINGS THAT WILL BITE YOU
------------------------------------------------------------------------------
1. NOT TESTED ON REAL HARDWARE.  Written from the protocol PDF and checked only
   against a software simulator (test_drivers.py).  Run it with the paddles
   free to move and the fiber loaded (or no fiber) and be ready to Ctrl+C.

2. DO NOT MOVE THE PADDLES BY HAND (manual, chapter 2).  It can damage the
   mechanism.  Always move them through this driver.

3. ENABLE FIRST.  Paddles power up disabled.  The protocol document says a
   channel must be enabled (MOD_SET_CHANENABLESTATE) before it will move; this
   driver refuses to move a disabled paddle (ChannelDisabledError) unless you
   pass check_enabled=False.  Use pc.enable().

4. CHANNEL NUMBERS ARE A BIT MASK.  Paddles 1, 2, 3 use channel idents
   0x01, 0x02, 0x04 (see the status example in the protocol document, which
   addresses paddle 3 as 0x04).  You never see this: use paddle numbers 1..3.
   If your unit turns out to use 1,2,3 instead, change CHANNEL_IDENT.

5. ANGLE <-> ENCODER COUNTS.  The protocol document gives "0 to 1370 counts =
   0 to 170 deg" (8.06 counts/deg) for the POL parameters, while the manual
   specifies 0.12 deg minimum step and 160 deg of travel.  The driver uses
   1370/170 counts per degree (COUNTS_PER_DEG) and limits moves to
   MAX_ANGLE_DEG = 160 deg.  Both are class attributes; override if the
   readings on your unit disagree with the Kinesis display.

6. NO REPLY TO SETTERS.  APT 'SET' messages are not acknowledged.  The driver
   reads the value back where that is cheap (verify=True is the default for
   the parameter setters).

7. HOMING IS NOT REQUIRED.  The unit knows the paddle position at power-up
   (manual 7.3).  Home() moves to the stored home position (default 79.9 deg
   per manual; the position is configurable with home_position).

8. THE DOCUMENT HAS A TYPO in MGMSG_POL_GET_PARAMS: the header shows data
   length 0x0A but the payload table is 12 bytes (and the SET example uses
   0x0C).  The parser reads whatever length the unit announces and needs >= 12
   bytes; if you get an AptError mentioning 'POL_GET_PARAMS', please report it.
------------------------------------------------------------------------------
"""

from __future__ import annotations

import struct
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, Iterable, Iterator, List, Optional, Sequence, Tuple, Union

__version__ = "1.0.0"
__all__ = [
    "PolarizationController", "MPC320", "MPC220", "Paddle",
    "Message", "PaddleStatus", "HwInfo", "PolParams",
    "AptError", "TransportError", "ProtocolError", "HardwareError",
    "ChannelDisabledError", "OutOfRangeError", "MoveTimeout",
    "build_message", "parse_message", "format_message", "decode_status_bits",
    "list_instruments", "COMMANDS", "STATUS_BITS", "MSG",
]


# ===========================================================================
#  Errors
# ===========================================================================

class AptError(RuntimeError):
    """Base class for all MPC driver errors."""


class TransportError(AptError):
    """Serial-port problem (cannot open, timeout, short read)."""


class _ReadTimeout(TransportError):
    """No (complete) message arrived within the read timeout."""


class ProtocolError(AptError):
    """A message was malformed or not the one expected."""


class HardwareError(AptError):
    """The controller sent MGMSG_HW_RESPONSE / HW_RICHRESPONSE (fault report)."""


class ChannelDisabledError(AptError):
    """A move was requested on a disabled paddle.  Call enable() first."""


class OutOfRangeError(AptError, ValueError):
    """A requested angle, speed or step is outside the allowed range."""


class MoveTimeout(AptError):
    """A move/home did not complete within the timeout."""


# ===========================================================================
#  Protocol constants  (DOC-103274 sections 4-6 and the MPC220/MPC320 pages)
# ===========================================================================

#: Message IDs used by the MPC220 / MPC320.
MSG: Dict[str, int] = {
    "MOD_IDENTIFY": 0x0223,
    "MOD_SET_CHANENABLESTATE": 0x0210,
    "MOD_REQ_CHANENABLESTATE": 0x0211,   # documented as NOT to be used on MPCx20
    "MOD_GET_CHANENABLESTATE": 0x0212,
    "HW_DISCONNECT": 0x0002,
    "HW_RESPONSE": 0x0080,
    "HW_RICHRESPONSE": 0x0081,
    "HW_START_UPDATEMSGS": 0x0011,
    "HW_STOP_UPDATEMSGS": 0x0012,
    "HW_REQ_INFO": 0x0005,
    "HW_GET_INFO": 0x0006,
    "MOT_MOVE_HOME": 0x0443,
    "MOT_MOVE_HOMED": 0x0444,
    "MOT_MOVE_ABSOLUTE": 0x0453,
    "MOT_MOVE_COMPLETED": 0x0464,
    "MOT_MOVE_JOG": 0x046A,
    "MOT_MOVE_STOP": 0x0465,
    "MOT_MOVE_STOPPED": 0x0466,
    "MOT_SET_EEPROMPARAMS": 0x04B9,
    "MOT_REQ_USTATUSUPDATE": 0x0490,
    "MOT_GET_USTATUSUPDATE": 0x0491,
    "POL_SET_PARAMS": 0x0530,
    "POL_REQ_PARAMS": 0x0531,
    "POL_GET_PARAMS": 0x0532,
}
_MSG_NAME = {v: k for k, v in MSG.items()}

DEST_HOST = 0x01          # PC
DEST_GENERIC_USB = 0x50   # a USB-attached unit such as the MPC320
DATA_FLAG = 0x80          # OR'd into the destination byte when a data packet follows

#: Paddle number -> channel ident byte (bit mask, see note 4 in the docstring).
CHANNEL_IDENT: Dict[int, int] = {1: 0x01, 2: 0x02, 3: 0x04}

#: MOT status bits (MGMSG_MOT_GET_USTATUSUPDATE).  Only a subset applies to the
#: MPC (DC motor, no limit switches exposed), but all are decoded.
STATUS_BITS: Dict[int, str] = {
    0x00000001: "CW_HARD_LIMIT",
    0x00000002: "CCW_HARD_LIMIT",
    0x00000004: "CW_SOFT_LIMIT",
    0x00000008: "CCW_SOFT_LIMIT",
    0x00000010: "IN_MOTION_CW",
    0x00000020: "IN_MOTION_CCW",
    0x00000040: "JOGGING_CW",
    0x00000080: "JOGGING_CCW",
    0x00000100: "CONNECTED",
    0x00000200: "HOMING",
    0x00000400: "HOMED",
    0x00000800: "INITIALIZING",
    0x00001000: "TRACKING",
    0x00002000: "SETTLED",
    0x00004000: "POSITION_ERROR",
    0x00008000: "INSTRUMENT_ERROR",
    0x00010000: "INTERLOCK",
    0x00020000: "OVERTEMP",
    0x00040000: "BUS_VOLTAGE_FAULT",
    0x00080000: "COMMUTATION_ERROR",
    0x00100000: "DIGITAL_IN_1",
    0x00200000: "DIGITAL_IN_2",
    0x00400000: "DIGITAL_IN_3",
    0x00800000: "DIGITAL_IN_4",
    0x01000000: "OVERLOAD",
    0x02000000: "ENCODER_FAULT",
    0x04000000: "OVERCURRENT",
    0x08000000: "BUS_CURRENT_FAULT",
    0x10000000: "POWER_OK",
    0x20000000: "ACTIVE",
    0x40000000: "ERROR",
    0x80000000: "ENABLED",
}
_SB_MOVING = 0x10 | 0x20
_SB_JOGGING = 0x40 | 0x80
_SB_HOMING = 0x200
_SB_HOMED = 0x400
_SB_ENABLED = 0x80000000
_SB_ERRORS = 0x4000 | 0x8000 | 0x20000 | 0x40000 | 0x80000 | 0x01000000 | 0x02000000 \
    | 0x04000000 | 0x08000000 | 0x40000000


def decode_status_bits(bits: int) -> List[str]:
    """Names of all status bits set in `bits`."""
    return [name for mask, name in STATUS_BITS.items() if bits & mask]


#: Command catalogue: python call -> (message, hex id, what it does)
COMMANDS: Dict[str, Tuple[str, str, str]] = {
    "identify()": ("MOD_IDENTIFY", "0x0223", "flash the ACTIVE LED"),
    "enable()/disable()": ("MOD_SET_CHANENABLESTATE", "0x0210", "switch paddle drive on/off"),
    "disconnect()": ("HW_DISCONNECT", "0x0002", "disconnect from the USB bus"),
    "start_updates()": ("HW_START_UPDATEMSGS", "0x0011", "unit streams status every 100 ms"),
    "stop_updates()": ("HW_STOP_UPDATEMSGS", "0x0012", "stop the status stream"),
    "info()": ("HW_REQ_INFO/GET_INFO", "0x0005/6", "serial, model, firmware, channels"),
    "paddle[n].home()": ("MOT_MOVE_HOME", "0x0443", "move paddle to the home position"),
    "paddle[n].move_to(deg)": ("MOT_MOVE_ABSOLUTE", "0x0453", "absolute move in degrees"),
    "paddle[n].jog(dir)": ("MOT_MOVE_JOG", "0x046A", "one jog step (size = jog_size)"),
    "paddle[n].stop()": ("MOT_MOVE_STOP", "0x0465", "stop (immediate or profiled)"),
    "save_parameters()": ("MOT_SET_EEPROMPARAMS", "0x04B9", "persist POL parameters to flash"),
    "paddle[n].status()": ("MOT_REQ/GET_USTATUSUPDATE", "0x0490/1", "position, flags"),
    "velocity / home_position / paddle[n].jog_size":
        ("POL_SET/REQ/GET_PARAMS", "0x0530-2", "global speed, home position, jog sizes"),
}


# ===========================================================================
#  Message encoding / decoding
# ===========================================================================

@dataclass
class Message:
    """One APT message, either direction."""
    msg_id: int
    param1: int = 0           # header-only messages: byte 2
    param2: int = 0           # header-only messages: byte 3
    dest: int = DEST_GENERIC_USB
    source: int = DEST_HOST
    data: Optional[bytes] = None   # None => header-only message

    @property
    def name(self) -> str:
        return _MSG_NAME.get(self.msg_id, f"0x{self.msg_id:04X}")

    def to_bytes(self) -> bytes:
        return build_message(self.msg_id, self.param1, self.param2,
                             self.dest, self.source, self.data)


def build_message(msg_id: int, param1: int = 0, param2: int = 0,
                  dest: int = DEST_GENERIC_USB, source: int = DEST_HOST,
                  data: Optional[bytes] = None) -> bytes:
    """Encode an APT message.

    Header-only:  <H msg_id> <B param1> <B param2> <B dest> <B source>
    With data:    <H msg_id> <H length> <B dest|0x80> <B source> + data
    (all multi-byte values little-endian).
    """
    if data is None:
        return struct.pack("<HBBBB", msg_id, param1 & 0xFF, param2 & 0xFF, dest, source)
    return struct.pack("<HHBB", msg_id, len(data), dest | DATA_FLAG, source) + bytes(data)


def parse_message(raw: bytes) -> Message:
    """Decode one complete message (6-byte header + optional data)."""
    if len(raw) < 6:
        raise ProtocolError(f"message shorter than 6 bytes: {raw!r}")
    msg_id, b2, b3, dest, source = struct.unpack("<HBBBB", raw[:6])
    if dest & DATA_FLAG:
        length = b2 | (b3 << 8)
        data = raw[6:6 + length]
        if len(data) != length:
            raise ProtocolError(f"truncated message 0x{msg_id:04X}: expected {length} data bytes, got {len(data)}")
        return Message(msg_id, 0, 0, dest & 0x7F, source, data)
    return Message(msg_id, b2, b3, dest, source, None)


def format_message(raw: bytes) -> str:
    """Hex text in the style of the protocol document: '53 04 01 00 50 01'."""
    return " ".join(f"{b:02X}" for b in raw)


# ===========================================================================
#  Decoded results
# ===========================================================================

@dataclass
class PaddleStatus:
    """Decoded MGMSG_MOT_GET_USTATUSUPDATE (also the payload of MOVE_COMPLETED / MOVE_STOPPED)."""
    paddle: int
    position_counts: int
    position_deg: float
    velocity_raw: int
    current_ma: int
    bits: int

    @property
    def flags(self) -> List[str]:
        return decode_status_bits(self.bits)

    @property
    def enabled(self) -> bool:
        return bool(self.bits & _SB_ENABLED)

    @property
    def homed(self) -> bool:
        return bool(self.bits & _SB_HOMED)

    @property
    def homing(self) -> bool:
        return bool(self.bits & _SB_HOMING)

    @property
    def moving(self) -> bool:
        return bool(self.bits & _SB_MOVING)

    @property
    def jogging(self) -> bool:
        return bool(self.bits & _SB_JOGGING)

    @property
    def busy(self) -> bool:
        return bool(self.bits & (_SB_MOVING | _SB_JOGGING | _SB_HOMING))

    @property
    def error(self) -> bool:
        return bool(self.bits & _SB_ERRORS)


@dataclass
class HwInfo:
    """Decoded MGMSG_HW_GET_INFO."""
    serial_number: int
    model: str
    hw_type: int
    firmware: str
    hw_version: int
    mod_state: int
    n_channels: int

    def __str__(self) -> str:
        return (f"{self.model} S/N {self.serial_number} fw {self.firmware} "
                f"hw {self.hw_version} ({self.n_channels} channels)")


@dataclass
class PolParams:
    """Decoded MGMSG_POL_GET_PARAMS.  Counts are encoder counts, degrees derived."""
    velocity_pct: int
    home_counts: int
    jog_counts: Tuple[int, int, int]
    counts_per_deg: float

    @property
    def home_deg(self) -> float:
        return self.home_counts / self.counts_per_deg

    @property
    def jog_deg(self) -> Tuple[float, float, float]:
        return tuple(c / self.counts_per_deg for c in self.jog_counts)   # type: ignore[return-value]


# ===========================================================================
#  Transport
# ===========================================================================

#: FTDI's USB vendor id, used by Thorlabs APT USB controllers.  The protocol
#: document does not list the MPC320's product id, so detection only filters by
#: vendor id (and optionally the 8-digit serial number).
USB_VID_FTDI = 0x0403


class _SerialTransport:
    """USB virtual COM port through pyserial (115200 8N1, RTS/CTS)."""

    def __init__(self, port: str, baudrate: int = 115200, timeout: float = 1.0,
                 rtscts: bool = True):
        try:
            import serial
        except ImportError as exc:                                  # pragma: no cover
            raise TransportError("pyserial is not installed.  Run:  pip install pyserial") from exc
        self.resource_name = port
        try:
            self._ser = serial.Serial(port, baudrate=baudrate, bytesize=8, parity="N",
                                      stopbits=1, timeout=timeout, xonxoff=False,
                                      rtscts=rtscts, dsrdtr=False)
            self._ser.rts = True        # protocol document 2.1: FT_SetRts
        except Exception as exc:
            raise TransportError(f"cannot open {port}: {exc}") from exc

    def write(self, data: bytes) -> None:
        self._ser.write(data)
        self._ser.flush()

    def read(self, n: int) -> bytes:
        """Read up to n bytes; returns fewer on timeout."""
        return self._ser.read(n)

    def clear(self) -> None:
        self._ser.reset_input_buffer()

    def set_timeout(self, seconds: float) -> None:
        self._ser.timeout = seconds

    def close(self) -> None:
        try:
            self._ser.close()
        except Exception:
            pass


def list_instruments() -> List[Dict[str, Any]]:
    """FTDI-based USB serial ports (Thorlabs APT controllers use FTDI chips).

    Returns dicts with 'port', 'serial' (8-digit APT serial number), 'description'.
    The list may include non-Thorlabs FTDI adapters."""
    try:
        from serial.tools import list_ports
    except ImportError as exc:                                      # pragma: no cover
        raise TransportError("pyserial is not installed.  Run:  pip install pyserial") from exc
    out = []
    for p in list_ports.comports():
        if p.vid == USB_VID_FTDI:
            out.append({"port": p.device, "serial": p.serial_number,
                        "description": p.description})
    return out


# ===========================================================================
#  A single paddle
# ===========================================================================

class Paddle:
    """One fiber paddle (a fractional wave plate).  Get it with pc.paddle[n]."""

    def __init__(self, pc: "PolarizationController", number: int):
        self._pc = pc
        self.number = number

    def __repr__(self) -> str:
        return f"<Paddle {self.number} of {self._pc!r}>"

    # ---- state ------------------------------------------------------------
    def status(self) -> PaddleStatus:
        """Position, speed and flags of this paddle (REQ/GET_USTATUSUPDATE)."""
        return self._pc._status(self.number)

    @property
    def position(self) -> float:
        """Current angle in degrees."""
        return self.status().position_deg

    @property
    def enabled(self) -> bool:
        return self.status().enabled

    @enabled.setter
    def enabled(self, value: bool) -> None:
        (self._pc.enable if value else self._pc.disable)([self.number])

    @property
    def moving(self) -> bool:
        return self.status().busy

    @property
    def jog_size(self) -> float:
        """Jog step in degrees (manual: 0.12 to 90 deg)."""
        return self._pc.get_params().jog_deg[self.number - 1]

    @jog_size.setter
    def jog_size(self, degrees: float) -> None:
        self._pc.set_jog_size(self.number, degrees)

    # ---- motion -----------------------------------------------------------
    def move_to(self, degrees: float, *, wait: bool = True, timeout: Optional[float] = None,
                check_enabled: Optional[bool] = None) -> Optional[PaddleStatus]:
        """Absolute move (MGMSG_MOT_MOVE_ABSOLUTE).  Returns the final status when wait=True."""
        return self._pc.move_to(self.number, degrees, wait=wait, timeout=timeout,
                                check_enabled=check_enabled)

    def home(self, *, wait: bool = True, timeout: Optional[float] = None,
             check_enabled: Optional[bool] = None) -> None:
        """Move to the home position (MGMSG_MOT_MOVE_HOME)."""
        self._pc.home(self.number, wait=wait, timeout=timeout, check_enabled=check_enabled)

    def jog(self, direction: Union[str, int] = "+", *, wait: bool = True,
            timeout: Optional[float] = None,
            check_enabled: Optional[bool] = None) -> Optional[PaddleStatus]:
        """One jog step forward ('+', 1, 'fwd') or reverse ('-', 2, 'rev')."""
        return self._pc.jog(self.number, direction, wait=wait, timeout=timeout,
                            check_enabled=check_enabled)

    def stop(self, *, immediate: bool = False, wait: bool = False) -> None:
        """Stop any motion.  immediate=False -> profiled (controlled) stop."""
        self._pc.stop(self.number, immediate=immediate, wait=wait)

    def wait_idle(self, timeout: Optional[float] = None, poll: float = 0.05) -> PaddleStatus:
        """Block until this paddle is no longer moving/jogging/homing."""
        return self._pc.wait_idle(self.number, timeout=timeout, poll=poll)


# ===========================================================================
#  The controller
# ===========================================================================

class PolarizationController:
    """Thorlabs MPC320 (3 paddles) / MPC220 (2 paddles) over the APT protocol.

        pc = PolarizationController.connect()          # auto-find the FTDI port
        pc = PolarizationController.connect("COM7")    # explicit port
    """

    #: Encoder counts per degree.  Protocol doc: 1370 counts = 170 deg.
    COUNTS_PER_DEG: float = 1370.0 / 170.0
    #: Largest paddle angle (manual: paddle rotation 0 to 160 deg).
    MAX_ANGLE_DEG: float = 160.0
    #: Jog step limits from the manual (deg).
    JOG_MIN_DEG: float = 0.12
    JOG_MAX_DEG: float = 90.0
    #: Parameter limits from the protocol doc (encoder counts).
    PARAM_MAX_COUNTS: int = 1370
    #: Maximum paddle speed (manual: 400 deg/s).  `velocity` is % of this.
    MAX_SPEED_DEG_S: float = 400.0

    def __init__(self, transport, *, n_paddles: int = 3, verify: bool = True,
                 check_enabled: bool = True, move_timeout: float = 20.0,
                 read_timeout: float = 1.0, trace: Optional[Callable[[str], None]] = None):
        if n_paddles not in (2, 3):
            raise ValueError("n_paddles must be 2 (MPC220) or 3 (MPC320)")
        self._t = transport
        self.n_paddles = n_paddles
        self.verify = verify                  # read parameter setters back
        self.check_enabled = check_enabled    # refuse to move disabled paddles
        self.move_timeout = move_timeout      # seconds, for move/home/jog
        self.read_timeout = read_timeout      # seconds, for a single reply
        self.trace = trace                    # e.g. trace=print shows every TX/RX frame
        self.dest = DEST_GENERIC_USB
        self.source = DEST_HOST
        self.paddle: Dict[int, Paddle] = {n: Paddle(self, n) for n in range(1, n_paddles + 1)}
        self._last_status: Dict[int, PaddleStatus] = {}

    # ---- construction ------------------------------------------------------
    @classmethod
    def connect(cls, port: Optional[str] = None, *, serial: Optional[str] = None,
                baudrate: int = 115200, timeout: float = 1.0, rtscts: bool = True,
                enable: bool = False, n_paddles: int = 3, **kw) -> "PolarizationController":
        """Open the controller.

        port    COM port.  If None the FTDI USB ports are listed and, when exactly
                one matches (optionally filtered by the 8-digit `serial`), it is used.
        enable  enable all paddles right after connecting.
        """
        if port is None:
            found = list_instruments()
            if serial:
                found = [d for d in found if (d["serial"] or "").startswith(str(serial))]
            if not found:
                raise TransportError(
                    "No Thorlabs/FTDI USB serial port found.\n"
                    "  - Is the MPC connected by USB (it is bus powered)?\n"
                    "  - Is the Thorlabs driver (Kinesis/APT) installed so Windows makes a COM port?\n"
                    "  - Pass the port explicitly: PolarizationController.connect('COM7')")
            if len(found) > 1:
                names = ", ".join(f"{d['port']} ({d['serial']})" for d in found)
                raise TransportError(f"Several FTDI ports found: {names}.  Pass port=... or serial=...")
            port = found[0]["port"]
        pc = cls(_SerialTransport(port, baudrate, timeout, rtscts),
                 n_paddles=n_paddles, read_timeout=timeout, **kw)
        pc._after_open(enable)
        return pc

    @staticmethod
    def list_instruments() -> List[Dict[str, Any]]:
        return list_instruments()

    def _after_open(self, enable: bool) -> None:
        # Start from a quiet, known state: no status streaming, empty buffers.
        self.stop_updates()
        self._t.clear()
        if enable:
            self.enable()

    # ---- context manager ---------------------------------------------------
    def __enter__(self) -> "PolarizationController":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def __repr__(self) -> str:
        return f"<{type(self).__name__} {getattr(self._t, 'resource_name', '?')}>"

    def close(self) -> None:
        """Close the serial port.  (Paddles keep their position and enable state.)"""
        try:
            self._t.close()
        except Exception:
            pass

    # ---- unit conversion ---------------------------------------------------
    def deg_to_counts(self, degrees: float) -> int:
        return int(round(degrees * self.COUNTS_PER_DEG))

    def counts_to_deg(self, counts: int) -> float:
        return counts / self.COUNTS_PER_DEG

    # ---- low level I/O -----------------------------------------------------
    def _ident(self, paddle: int) -> int:
        if paddle not in self.paddle:
            raise OutOfRangeError(f"paddle must be one of {sorted(self.paddle)}, got {paddle!r}")
        return CHANNEL_IDENT[paddle]

    def _paddle_of(self, ident: int) -> Optional[int]:
        for n, c in CHANNEL_IDENT.items():
            if c == ident:
                return n
        return None

    def _send(self, msg_id: int, param1: int = 0, param2: int = 0,
              data: Optional[bytes] = None) -> None:
        raw = build_message(msg_id, param1, param2, self.dest, self.source, data)
        if self.trace:
            self.trace(f"TX {format_message(raw)}")
        self._t.write(raw)

    def _recv(self, timeout: Optional[float] = None) -> Message:
        """Read one message.  Raises _ReadTimeout if nothing complete arrives."""
        if timeout is not None and hasattr(self._t, "set_timeout"):
            self._t.set_timeout(timeout)
        head = self._t.read(6)
        if len(head) < 6:
            raise _ReadTimeout("timeout waiting for a message from the controller")
        raw = head
        if head[4] & DATA_FLAG:
            length = head[2] | (head[3] << 8)
            body = self._t.read(length) if length else b""
            if len(body) < length:
                raise _ReadTimeout(f"timeout: message 0x{head[0] | head[1] << 8:04X} announced {length} data bytes, got {len(body)}")
            raw = head + body
        if self.trace:
            self.trace(f"RX {format_message(raw)}")
        msg = parse_message(raw)
        self._note(msg)
        return msg

    def _note(self, msg: Message) -> None:
        """Cache status payloads and raise on controller fault reports."""
        if msg.msg_id in (MSG["MOT_GET_USTATUSUPDATE"], MSG["MOT_MOVE_COMPLETED"],
                          MSG["MOT_MOVE_STOPPED"]) and msg.data is not None and len(msg.data) >= 14:
            st = self._decode_status(msg.data)
            if st is not None:
                self._last_status[st.paddle] = st
        elif msg.msg_id == MSG["HW_RICHRESPONSE"] and msg.data is not None and len(msg.data) >= 4:
            ident, code = struct.unpack_from("<HH", msg.data, 0)
            text = msg.data[4:].split(b"\0", 1)[0].decode("ascii", errors="replace")
            raise HardwareError(f"controller fault: {text or 'no text'} (code {code}, "
                                f"in reply to message 0x{ident:04X})")
        elif msg.msg_id == MSG["HW_RESPONSE"]:
            raise HardwareError(f"controller fault report HW_RESPONSE "
                                f"(params {msg.param1:#04x} {msg.param2:#04x})")

    def _decode_status(self, data: bytes) -> Optional[PaddleStatus]:
        ident, pos, vel, cur, bits = struct.unpack_from("<HlHhI", data, 0)
        paddle = self._paddle_of(ident)
        if paddle is None:
            return None
        return PaddleStatus(paddle, pos, self.counts_to_deg(pos), vel, cur, bits)

    def _expect(self, msg_id: int, timeout: Optional[float] = None,
                match: Optional[Callable[[Message], bool]] = None) -> Message:
        """Read messages until one with `msg_id` (and `match`) arrives; others are dropped
        (status updates are still cached)."""
        deadline = time.monotonic() + (timeout if timeout is not None else self.read_timeout)
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                raise _ReadTimeout(f"timeout waiting for {_MSG_NAME.get(msg_id, hex(msg_id))}")
            msg = self._recv(left)
            if msg.msg_id == msg_id and (match is None or match(msg)):
                return msg

    def _request(self, req_id: int, param1: int, reply_id: int,
                 match: Optional[Callable[[Message], bool]] = None, *, retries: int = 1) -> Message:
        last: Optional[Exception] = None
        for _ in range(retries + 1):
            self._t.clear()
            self._send(req_id, param1, 0)
            try:
                return self._expect(reply_id, match=match)
            except _ReadTimeout as exc:
                last = exc
        raise TransportError(f"no reply to {_MSG_NAME.get(req_id, hex(req_id))}: {last}")

    def raw(self, msg_id: int, param1: int = 0, param2: int = 0,
            data: Optional[bytes] = None, *, reply: Optional[int] = None,
            timeout: Optional[float] = None) -> Optional[Message]:
        """Send an arbitrary APT message; if `reply` is given, wait for that message ID."""
        self._send(msg_id, param1, param2, data)
        if reply is None:
            return None
        return self._expect(reply, timeout)

    # ---- identification / housekeeping --------------------------------------
    def identify(self) -> "PolarizationController":
        """Flash the ACTIVE LED on the unit (MGMSG_MOD_IDENTIFY)."""
        self._send(MSG["MOD_IDENTIFY"], 0x01, 0)
        return self

    def info(self) -> HwInfo:
        """Serial number, model, firmware (MGMSG_HW_REQ_INFO / GET_INFO)."""
        msg = self._request(MSG["HW_REQ_INFO"], 0, MSG["HW_GET_INFO"])
        d = msg.data or b""
        if len(d) < 84:
            raise ProtocolError(f"HW_GET_INFO payload too short ({len(d)} bytes, expected 84)")
        serial = struct.unpack_from("<i", d, 0)[0]
        model = d[4:12].split(b"\0", 1)[0].decode("ascii", errors="replace")
        hw_type = struct.unpack_from("<H", d, 12)[0]
        minor, interim, major = d[14], d[15], d[16]
        hw_version, mod_state, nchs = struct.unpack_from("<HHH", d, 78)
        return HwInfo(serial, model, hw_type, f"{major}.{interim}.{minor}", hw_version,
                      mod_state, nchs)

    @property
    def idn(self) -> str:
        """One-line identification, like the SCPI *IDN? of the other drivers."""
        return str(self.info())

    def start_updates(self) -> "PolarizationController":
        """Ask the unit to stream status every 100 ms (MGMSG_HW_START_UPDATEMSGS).

        Not needed for normal use (status() polls on demand).  If you start it,
        call stop_updates() before closing so the USB buffer does not overflow."""
        self._send(MSG["HW_START_UPDATEMSGS"], 0, 0)
        return self

    def stop_updates(self) -> "PolarizationController":
        """Stop the status stream (MGMSG_HW_STOP_UPDATEMSGS)."""
        self._send(MSG["HW_STOP_UPDATEMSGS"], 0, 0)
        return self

    def disconnect(self) -> None:
        """Tell the unit to disconnect from the USB bus (MGMSG_HW_DISCONNECT) and close."""
        self._send(MSG["HW_DISCONNECT"], 0, 0)
        self.close()

    # ---- enable / disable ----------------------------------------------------
    def _mask(self, paddles: Optional[Iterable[int]]) -> int:
        nums = list(self.paddle) if paddles is None else list(paddles)
        mask = 0
        for n in nums:
            mask |= self._ident(n)
        return mask

    def _set_enable(self, paddles: Optional[Iterable[int]], state: int) -> None:
        nums = list(self.paddle) if paddles is None else list(paddles)
        self._send(MSG["MOD_SET_CHANENABLESTATE"], self._mask(nums), state)
        if self.verify:
            time.sleep(0.05)
            for n in nums:
                got = self._status(n).enabled
                if got != (state == 0x01):
                    raise AptError(f"paddle {n} did not {'enable' if state == 1 else 'disable'}")

    def enable(self, paddles: Optional[Iterable[int]] = None) -> "PolarizationController":
        """Enable the paddle drive (all paddles by default).  Required before moving."""
        self._set_enable(paddles, 0x01)
        return self

    def disable(self, paddles: Optional[Iterable[int]] = None) -> "PolarizationController":
        """Disable the paddle drive (all by default).  The paddle holds no position torque."""
        self._set_enable(paddles, 0x02)
        return self

    def enabled(self) -> Dict[int, bool]:
        """{paddle: enabled?}.  (Uses MOT_REQ_USTATUSUPDATE, as the protocol document requires for MPCx20.)"""
        return {n: self._status(n).enabled for n in self.paddle}

    # ---- status ----------------------------------------------------------------
    def _status(self, paddle: int) -> PaddleStatus:
        ident = self._ident(paddle)
        msg = self._request(MSG["MOT_REQ_USTATUSUPDATE"], ident, MSG["MOT_GET_USTATUSUPDATE"],
                            match=lambda m: m.data is not None and len(m.data) >= 14
                            and struct.unpack_from("<H", m.data, 0)[0] == ident)
        st = self._decode_status(msg.data)       # type: ignore[arg-type]
        if st is None:
            raise ProtocolError("status reply for an unknown channel")
        return st

    def status(self, paddle: Optional[int] = None) -> Union[PaddleStatus, Dict[int, PaddleStatus]]:
        """Status of one paddle, or {paddle: status} for all."""
        if paddle is not None:
            return self._status(paddle)
        return {n: self._status(n) for n in self.paddle}

    def positions(self) -> Dict[int, float]:
        """{paddle: angle in degrees}."""
        return {n: s.position_deg for n, s in self.status().items()}      # type: ignore[union-attr]

    # ---- parameters (POL_*_PARAMS) ----------------------------------------------
    def get_params(self) -> PolParams:
        """Read velocity, home position and jog steps (MGMSG_POL_REQ/GET_PARAMS)."""
        msg = self._request(MSG["POL_REQ_PARAMS"], 0, MSG["POL_GET_PARAMS"])
        d = msg.data or b""
        if len(d) < 12:
            raise AptError(f"POL_GET_PARAMS payload is {len(d)} bytes, expected 12 "
                           f"(protocol document is inconsistent here): {d.hex(' ')}")
        _, vel, home, j1, j2, j3 = struct.unpack_from("<HHHHHH", d, 0)
        return PolParams(vel, home, (j1, j2, j3), self.COUNTS_PER_DEG)

    def _write_params(self, vel: int, home: int, jogs: Sequence[int]) -> None:
        data = struct.pack("<HHHHHH", 0, vel, home, jogs[0], jogs[1], jogs[2])
        self._send(MSG["POL_SET_PARAMS"], data=data)

    def set_params(self, *, velocity: Optional[int] = None, home_position: Optional[float] = None,
                   jog_sizes: Optional[Sequence[float]] = None) -> PolParams:
        """Change any of velocity (%), home position (deg), jog sizes (deg, one per paddle).

        Reads the current block first so the other fields are preserved."""
        cur = self.get_params()
        vel = cur.velocity_pct
        home = cur.home_counts
        jogs = list(cur.jog_counts)
        if velocity is not None:
            if not 10 <= velocity <= 100:
                raise OutOfRangeError(f"velocity must be 10..100 % of {self.MAX_SPEED_DEG_S:g} deg/s, got {velocity}")
            vel = int(round(velocity))
        if home_position is not None:
            if not 0.0 <= home_position <= self.MAX_ANGLE_DEG:
                raise OutOfRangeError(f"home position must be 0..{self.MAX_ANGLE_DEG:g} deg, got {home_position}")
            home = self.deg_to_counts(home_position)
        if jog_sizes is not None:
            if len(jog_sizes) != 3:
                raise OutOfRangeError("jog_sizes needs 3 values (one per paddle; the 3rd is ignored on an MPC220)")
            for g in jog_sizes:
                if not self.JOG_MIN_DEG * 0.99 <= g <= self.JOG_MAX_DEG:
                    raise OutOfRangeError(f"jog size must be {self.JOG_MIN_DEG}..{self.JOG_MAX_DEG} deg, got {g}")
            jogs = [min(self.PARAM_MAX_COUNTS, max(1, self.deg_to_counts(g))) for g in jog_sizes]
        self._write_params(vel, home, jogs)
        if self.verify:
            new = self.get_params()
            if (new.velocity_pct, new.home_counts, new.jog_counts) != (vel, home, tuple(jogs)):
                raise AptError(f"parameters did not take: wrote {(vel, home, tuple(jogs))}, "
                               f"read back {(new.velocity_pct, new.home_counts, new.jog_counts)}")
            return new
        return PolParams(vel, home, tuple(jogs), self.COUNTS_PER_DEG)  # type: ignore[arg-type]

    @property
    def velocity(self) -> int:
        """Move speed in % of 400 deg/s (10..100), global for all paddles."""
        return self.get_params().velocity_pct

    @velocity.setter
    def velocity(self, percent: float) -> None:
        self.set_params(velocity=percent)

    @property
    def velocity_deg_per_s(self) -> float:
        return self.velocity / 100.0 * self.MAX_SPEED_DEG_S

    @property
    def home_position(self) -> float:
        """Home position in degrees (global)."""
        return self.get_params().home_deg

    @home_position.setter
    def home_position(self, degrees: float) -> None:
        self.set_params(home_position=degrees)

    def set_jog_size(self, paddle: int, degrees: float) -> None:
        self._ident(paddle)
        sizes = list(self.get_params().jog_deg)
        sizes[paddle - 1] = degrees
        # re-quantise the unchanged entries so rounding noise cannot trip the range check
        self.set_params(jog_sizes=[max(self.JOG_MIN_DEG, s) for s in sizes])

    def save_parameters(self) -> "PolarizationController":
        """Persist the POL parameters to the unit's flash so they load at power-up
        (MGMSG_MOT_SET_EEPROMPARAMS for message 0x0530; the GUI's 'Persist Settings
        to Hardware')."""
        data = struct.pack("<HH", 0x0001, MSG["POL_SET_PARAMS"])
        self._send(MSG["MOT_SET_EEPROMPARAMS"], data=data)
        return self

    # ---- motion ------------------------------------------------------------------
    def _check_ready(self, paddles: Iterable[int], check_enabled: Optional[bool]) -> None:
        check = self.check_enabled if check_enabled is None else check_enabled
        if not check:
            return
        for n in paddles:
            st = self._status(n)
            if not st.enabled:
                raise ChannelDisabledError(
                    f"paddle {n} is disabled -- call enable() first (or pass check_enabled=False)")
            if st.error:
                raise HardwareError(f"paddle {n} reports an error state: {', '.join(st.flags)}")

    def _check_angle(self, degrees: float) -> int:
        if not 0.0 <= degrees <= self.MAX_ANGLE_DEG:
            raise OutOfRangeError(f"angle must be 0..{self.MAX_ANGLE_DEG:g} deg, got {degrees}")
        return self.deg_to_counts(degrees)

    def _wait_done(self, msg_id: int, paddles: Sequence[int], timeout: Optional[float]) -> Dict[int, PaddleStatus]:
        """Wait for MOVE_COMPLETED (or MOVE_HOMED) from each paddle in `paddles`."""
        tmo = self.move_timeout if timeout is None else timeout
        deadline = time.monotonic() + tmo
        todo = set(paddles)
        done: Dict[int, PaddleStatus] = {}
        while todo:
            left = deadline - time.monotonic()
            if left <= 0:
                raise MoveTimeout(f"paddle(s) {sorted(todo)} did not finish within {tmo:g} s")
            try:
                msg = self._recv(left)
            except _ReadTimeout:
                continue
            if msg.msg_id != msg_id:
                continue
            if msg.data is not None and len(msg.data) >= 2:
                ident = struct.unpack_from("<H", msg.data, 0)[0]
            else:
                ident = msg.param1
            n = self._paddle_of(ident)
            if n in todo:
                todo.discard(n)
                st = self._last_status.get(n)
                if st is not None:
                    done[n] = st
        return done

    def move_to(self, paddle: int, degrees: float, *, wait: bool = True,
                timeout: Optional[float] = None,
                check_enabled: Optional[bool] = None) -> Optional[PaddleStatus]:
        """Absolute move of one paddle to `degrees` (0..160)."""
        counts = self._check_angle(degrees)
        ident = self._ident(paddle)
        self._check_ready([paddle], check_enabled)
        self._t.clear()
        self._send(MSG["MOT_MOVE_ABSOLUTE"], data=struct.pack("<Hl", ident, counts))
        if not wait:
            return None
        return self._wait_done(MSG["MOT_MOVE_COMPLETED"], [paddle], timeout).get(paddle)

    def move_all(self, angles: Dict[int, float], *, wait: bool = True,
                 timeout: Optional[float] = None,
                 check_enabled: Optional[bool] = None) -> Dict[int, PaddleStatus]:
        """Start several paddles together and wait for all: move_all({1: 45, 2: 90, 3: 45})."""
        counts = {n: self._check_angle(a) for n, a in angles.items()}
        self._check_ready(counts, check_enabled)
        self._t.clear()
        for n, c in counts.items():
            self._send(MSG["MOT_MOVE_ABSOLUTE"], data=struct.pack("<Hl", self._ident(n), c))
        if not wait:
            return {}
        return self._wait_done(MSG["MOT_MOVE_COMPLETED"], list(counts), timeout)

    def set_polarization(self, *angles: float, wait: bool = True,
                         timeout: Optional[float] = None) -> Dict[int, PaddleStatus]:
        """Set all paddles at once: set_polarization(q1, h, q2) for an MPC320 (two angles for MPC220)."""
        if len(angles) != self.n_paddles:
            raise OutOfRangeError(f"expected {self.n_paddles} angles, got {len(angles)}")
        return self.move_all({i + 1: a for i, a in enumerate(angles)}, wait=wait, timeout=timeout)

    def home(self, paddle: int, *, wait: bool = True, timeout: Optional[float] = None,
             check_enabled: Optional[bool] = None) -> None:
        """Send one paddle to the home position."""
        ident = self._ident(paddle)
        self._check_ready([paddle], check_enabled)
        self._t.clear()
        self._send(MSG["MOT_MOVE_HOME"], ident, 0)
        if wait:
            self._wait_done(MSG["MOT_MOVE_HOMED"], [paddle], timeout)

    def home_all(self, *, wait: bool = True, timeout: Optional[float] = None,
                 check_enabled: Optional[bool] = None) -> None:
        """Home every paddle (they move together)."""
        self._check_ready(list(self.paddle), check_enabled)
        self._t.clear()
        for n in self.paddle:
            self._send(MSG["MOT_MOVE_HOME"], self._ident(n), 0)
        if wait:
            self._wait_done(MSG["MOT_MOVE_HOMED"], list(self.paddle), timeout)

    def jog(self, paddle: int, direction: Union[str, int] = "+", *, wait: bool = True,
            timeout: Optional[float] = None,
            check_enabled: Optional[bool] = None) -> Optional[PaddleStatus]:
        """One jog step (size = that paddle's jog size) forward or reverse."""
        d = {"+": 1, "fwd": 1, "forward": 1, 1: 1, "-": 2, "rev": 2, "reverse": 2, 2: 2}.get(
            direction.lower() if isinstance(direction, str) else direction)
        if d is None:
            raise OutOfRangeError(f"direction must be '+' or '-', got {direction!r}")
        ident = self._ident(paddle)
        self._check_ready([paddle], check_enabled)
        self._t.clear()
        self._send(MSG["MOT_MOVE_JOG"], ident, d)
        if not wait:
            return None
        return self._wait_done(MSG["MOT_MOVE_COMPLETED"], [paddle], timeout).get(paddle)

    def stop(self, paddle: int, *, immediate: bool = False, wait: bool = False) -> None:
        """Stop a paddle (MGMSG_MOT_MOVE_STOP).  immediate=True aborts abruptly;
        otherwise the unit decelerates.  wait=True waits for MOVE_STOPPED (only sent
        if the paddle was actually moving)."""
        self._send(MSG["MOT_MOVE_STOP"], self._ident(paddle), 0x01 if immediate else 0x02)
        if wait:
            self._wait_done(MSG["MOT_MOVE_STOPPED"], [paddle], 3.0)

    def stop_all(self, *, immediate: bool = True) -> None:
        """Emergency stop of every paddle."""
        for n in self.paddle:
            self.stop(n, immediate=immediate)

    def wait_idle(self, paddle: int, timeout: Optional[float] = None, poll: float = 0.05) -> PaddleStatus:
        """Poll the status until the paddle stops moving."""
        tmo = self.move_timeout if timeout is None else timeout
        deadline = time.monotonic() + tmo
        while True:
            st = self._status(paddle)
            if not st.busy:
                return st
            if time.monotonic() > deadline:
                raise MoveTimeout(f"paddle {paddle} still moving after {tmo:g} s")
            time.sleep(poll)

    def scan(self, paddle: int, angles: Iterable[float], dwell: float = 0.0) -> Iterator[float]:
        """Generator: move to each angle in turn, wait `dwell` s, yield the measured angle.

            for a in pc.scan(1, range(0, 161, 10), dwell=0.2):
                p = read_power()           # your measurement
        """
        for target in angles:
            self.move_to(paddle, target)
            if dwell:
                time.sleep(dwell)
            yield self._status(paddle).position_deg

    # ---- everything at a glance --------------------------------------------------
    def state(self) -> Dict[str, Any]:
        """Snapshot of the whole device (each item is fetched defensively)."""
        out: Dict[str, Any] = {"resource": getattr(self._t, "resource_name", "?")}

        def grab(key: str, fn: Callable[[], Any]) -> None:
            try:
                out[key] = fn()
            except Exception as exc:                          # noqa: BLE001
                out[key] = f"<error: {exc}>"

        grab("info", lambda: str(self.info()))
        grab("params", lambda: self.get_params())
        for n in self.paddle:
            grab(f"paddle{n}", lambda n=n: (lambda s: {
                "angle_deg": round(s.position_deg, 3), "enabled": s.enabled,
                "moving": s.busy, "homed": s.homed, "flags": s.flags})(self._status(n)))
        return out


class MPC320(PolarizationController):
    """3-paddle controller (alias with the default paddle count)."""


class MPC220(PolarizationController):
    """2-paddle controller."""

    def __init__(self, transport, **kw):
        kw.setdefault("n_paddles", 2)
        super().__init__(transport, **kw)

    @classmethod
    def connect(cls, port: Optional[str] = None, **kw):          # type: ignore[override]
        kw.setdefault("n_paddles", 2)
        return super().connect(port, **kw)


# ===========================================================================
#  Demo
# ===========================================================================

if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="MPC320 quick check (read-only unless --move is given)")
    ap.add_argument("port", nargs="?", help="COM port (default: auto-detect)")
    ap.add_argument("--move", action="store_true",
                    help="enable paddles and nudge paddle 1 by +10 deg and back")
    ap.add_argument("--trace", action="store_true", help="print every TX/RX frame")
    args = ap.parse_args()

    with PolarizationController.connect(args.port, trace=print if args.trace else None) as pc:
        print("Connected:", pc.idn)
        for key, val in pc.state().items():
            print(f"  {key}: {val}")
        if args.move:
            pc.enable()
            start = pc.paddle[1].position
            target = min(pc.MAX_ANGLE_DEG, start + 10.0)
            print(f"paddle 1: {start:.2f} -> {target:.2f} deg")
            pc.paddle[1].move_to(target)
            print("now", round(pc.paddle[1].position, 2))
            pc.paddle[1].move_to(start)
            print("back at", round(pc.paddle[1].position, 2))
