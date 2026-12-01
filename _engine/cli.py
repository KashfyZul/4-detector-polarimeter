"""Prompts and the measurement loop."""

import sys
import time

import config
import calibration
import session_dark
from calibration import show_calibration
from stokes import stokes
from report import report
from logger import log_row
import sphere as sphere_mod
import validate

from mp720681 import Oscilloscope, ScopeError, parse_value
from mp720681 import Channel as ScopeChannel

try:
    import pyvisa
    _VISA_ERRORS = (pyvisa.errors.VisaIOError,)
except ImportError:
    pyvisa = None
    _VISA_ERRORS = ()


BANNER = """
================================================================
  4-Detector Polarimeter  ->  S0, s1, s3  ->  Poincare sphere
  arm A = Right/Bottom (no QWP)   arm B = Top/Left (QWP)
  commands:  c = calibration   p = toggle plot
             v = validate signs    q = quit
================================================================"""

# Module-level session state.  The scope is opened ONCE per run.
_scope = None
_configured = False


# ===========================================================================
#  Connection
# ===========================================================================

def connect_scope():
    """Open the scope once and verify it is the right instrument.

    SCOPE_RESOURCE must be pinned in config.py.  With it set to None the
    driver opens the FIRST USB instrument it enumerates -- which may be a
    different device entirely.  That open succeeds, then the first
    :CHANnel write is refused and VISA reports VI_ERROR_RSRC_LOCKED, which
    looks like a lock but is actually a wrong-target error.
    """
    global _scope
    if _scope is not None:
        return _scope

    mode = getattr(config, "SCOPE_CONNECTION", "visa").lower()
    timeout_s = getattr(config, "SCOPE_TIMEOUT_S", 10.0)

    try:
        if mode == "socket":
            _scope = Oscilloscope.connect_socket(
                config.SCOPE_HOST, config.SCOPE_PORT, timeout_s=timeout_s)
        else:
            _scope = Oscilloscope.connect(
                getattr(config, "SCOPE_RESOURCE", None),
                timeout_ms=int(timeout_s * 1000))
    except _VISA_ERRORS as e:
        code = getattr(e, "error_code", None)
        if code == -1073807345:                       # VI_ERROR_RSRC_LOCKED
            raise ScopeError(
                "VISA refused the instrument (RSRC_LOCKED).\n"
                "   Most often this is NOT a lock -- auto-find opened the\n"
                "   wrong USB device.  Pin config.SCOPE_RESOURCE to the\n"
                "   scope's exact resource string.\n"
                "   Otherwise: close the vendor PC-DSO software, kill stale\n"
                "   python processes, or use SCOPE_CONNECTION = 'socket'."
            ) from e
        raise ScopeError(f"Could not open the scope ({mode}): {e}") from e
    except Exception as e:
        raise ScopeError(f"Could not open the scope ({mode}): {e}") from e

    idn = _scope.idn or ""
    expect = getattr(config, "SCOPE_IDN_CONTAINS", "")
    if expect and expect.lower() not in idn.lower():
        try:
            _scope.close()
        finally:
            _scope = None
        raise ScopeError(
            f"Connected to the WRONG INSTRUMENT.\n"
            f"   expected *IDN? to contain: {expect!r}\n"
            f"   actually got:              {idn!r}\n"
            "   Set config.SCOPE_RESOURCE to the scope's exact VISA\n"
            "   resource string (the one containing its serial number)."
        )

    print(f"\n  connected: {idn or '<no *IDN? reply>'}")
    _configure_once(_scope)
    return _scope


# The scope's ADC saturates at 127 codes = 5.08 divisions (one code = V/div / 25),
# measured on the bench: 1 V/div clips at 5.08 V, 2 V/div at 10.16 V.
ADC_POS_DIVS = 127.0 / 25.0
SCALE_HEADROOM = 1.2          # clipping level must be >= 1.2 x calibrated v_max


def pick_scale(v_max: float) -> float:
    """Smallest vertical scale (V/div) that cannot clip a channel reaching v_max.

    The old rule, max(0.2, v_max/4) snapped to the NEAREST step, chose 1 V/div
    for v_max 5.56 / 5.8 V -- which clips at 5.08 V.  This picks the smallest
    step whose clipping level is >= SCALE_HEADROOM x v_max, so it can never
    clip, while still giving the finest resolution that is safe.

    The detector calibration in 'detector calibration/' uses this same rule
    (cal_common.ScopeReader.pick_scale).  Keep the two in step: v_max/v_min
    are only valid at the scale they were measured at.
    """
    need = SCALE_HEADROOM * v_max / ADC_POS_DIVS
    for tok in ScopeChannel.SCALES:
        if parse_value(tok) >= need:
            return parse_value(tok)
    return parse_value(ScopeChannel.SCALES[-1])


def _configure_once(scope):
    """Channel setup, ONCE per session -- not once per reading.

    Vertical scale is derived from each channel's calibrated v_max (see
    pick_scale): the finest scale that cannot clip, so the small nulls (7-62 mV)
    keep usable resolution.  A flat 5 V/div would put them below one tenth of
    a division.
    """
    global _configured
    if _configured:
        return

    for key in config.ORDER:
        c = config.CH[key]
        try:
            ch = scope.ch[c.channel_num]
            ch.display  = True
            ch.coupling = "DC"            # AC would strip the DC level
            ch.scale    = pick_scale(c.v_max)       # never clips (see pick_scale)
            ch.offset   = 0.0
        except Exception as e:
            print(f"  !! could not configure CH{c.channel_num} ({key}): {e}")

    try:
        scope.measure.display = True      # required: enables measurement
    except Exception as e:
        print(f"  !! could not enable :MEASure:DISPlay: {e}")

    try:
        scope.run()
    except Exception:
        pass

    _configured = True


def close_scope():
    global _scope, _configured
    if _scope is not None:
        try:
            _scope.close()
        except Exception:
            pass
    _scope = None
    _configured = False


# ===========================================================================
#  Reading
# ===========================================================================

def _read_vavg(scope, ch: int):
    """One VAVG reading, or None.

    The manual documents :MEASure:<items>? WITHOUT a channel argument --
    the source is selected separately via :MEASure:SOURce.  Passing CH<n>
    as an argument makes every channel return the same value.  A reply of
    9.9e36 is the documented "cannot calculate" sentinel, not a reading.
    """
    try:
        scope.measure.source = ch                     # :MEASure:SOURce CHn
        value = parse_value(scope.query(":MEASure:VAVG?"))
    except Exception:
        value = None

    if value is None:                                 # fall back to driver
        try:
            value = scope.measure.vavg(ch)
        except Exception:
            value = None

    if value is not None and abs(value) >= 9.9e36:
        return None
    return value


def get_voltage(port: str, *, retries: int = 5, delay: float = 0.3) -> float:
    """Average DC voltage on the channel mapped to `port`."""
    c = config.CH[port]
    ch = c.channel_num
    scope = connect_scope()

    last_error = None
    for _ in range(retries):
        try:
            value = _read_vavg(scope, ch)
        except (ScopeError, OSError) + _VISA_ERRORS as exc:
            last_error = exc
            try:
                scope.clear()                         # flush a desynced buffer
            except Exception:
                pass
            time.sleep(delay)
            continue

        if value is None:
            last_error = ValueError("measurement not calculable")
            time.sleep(delay)
            continue

        try:
            if scope.measure.is_overflowing:
                raise ValueError(
                    f"{port}: signal exceeds the measurement window at "
                    f"{scope.ch[ch].scale} V/div -- increase the scale.")
        except AttributeError:
            pass

        return value

    raise ScopeError(
        f"{port}: no valid reading on CH{ch} after {retries} attempts "
        f"(last: {last_error})")


def ask(port: str) -> float:
    """Manual fallback -- type a voltage."""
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
            config.AUTO_PLOT = not config.AUTO_PLOT
            print(f"     -> plotting {'ON' if config.AUTO_PLOT else 'OFF'}")
            continue
        try:
            return float(raw)
        except ValueError:
            print("     -> enter a number, or 'c' / 'p' / 'v' / 'q'")


def _refresh(plot, pause: float = 0.2) -> None:
    """Let matplotlib process GUI events before we block on input()."""
    try:
        import matplotlib.pyplot as plt
        plt.pause(pause)
    except Exception:
        pass


def _raw_dump() -> None:
    """Read all four channels without computing Stokes -- diagnostic."""
    try:
        scope = connect_scope()
    except ScopeError as e:
        print(f"\n  SCOPE ERROR: {e}")
        return

    print("\n   raw channel readings (no Stokes computed)")
    print("   " + "-" * 62)
    low = []
    for key in config.ORDER:
        c = config.CH[key]
        v = _read_vavg(scope, c.channel_num)
        shown = f"{v:+9.5f} V" if v is not None else "    no reply"
        print(f"    {key:4s} {c.name:<7s}CH{c.channel_num}  {shown}   "
              f"null={c.v_min:.4f}  max={c.v_max:.3f}")
        if v is not None and v <= c.v_min:
            low.append(key)
    if low:
        print(f"\n    !! at/below null: {', '.join(low)}")
        print("       -> no light, AC coupling, or wrong channel_num")


# ===========================================================================
#  Main loop
# ===========================================================================

def run() -> None:
    print(BANNER)
    if not sphere_mod.AVAILABLE:
        print("\n  NOTE: numpy/matplotlib not found -- text report only.")
        print("        pip install numpy matplotlib   to enable plotting.")
    show_calibration()

    try:
        connect_scope()
    except ScopeError as e:
        print(f"\n  SCOPE ERROR: {e}\n")
        return

    # One quick v_dark_bg scan per program run.  Its result is subtracted from
    # the live readings only; config.CH is never modified (see session_dark.py).
    # A skip or a failure just leaves the old behaviour in place.
    try:
        if session_dark.run_startup(_scope):
            show_calibration()            # now also lists the session offsets
    except KeyboardInterrupt:
        print("\n  dark scan interrupted - continuing without it.")
        calibration.clear_session_offsets()

    plot = sphere_mod.SpherePlot() if sphere_mod.AVAILABLE else None
    shot = 0

    def finish(message: str = "done.") -> None:
        """Single cleanup path -- used by 'q', Ctrl-C and EOF alike."""
        print(f"\n\n  {message}")
        if config.LOG_CSV:
            print(f"  log written to {config.LOG_CSV}")
        close_scope()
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
                    _refresh(plot)
            except ScopeError as e:
                print(f"\n  SCOPE ERROR: {e}")
            except ValueError as e:
                print(f"\n  ERROR: {e}")

            # ---- wait for the user before the next shot ----
            try:
                answer = input("\n  [ENTER] next   [r] raw   [c] calib   "
                               "[v] validate   [q] quit > ").strip().lower()
            except EOFError:
                finish("input closed.")
                return

            if answer in ("q", "quit", "exit"):
                finish()
                return
            if answer == "r":
                _raw_dump()
                shot -= 1
            elif answer == "c":
                show_calibration()
                shot -= 1
            elif answer == "v":
                validate.run()
                shot -= 1

    except KeyboardInterrupt:
        finish()
        sys.exit(0)
