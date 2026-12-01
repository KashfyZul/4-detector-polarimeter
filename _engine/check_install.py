#!/usr/bin/env python3
"""
check_install.py -- is this PC ready to run the fiberbench polarimeter?  (no instrument needed)

Run it with CHECK_INSTALL.bat in the package folder, or:   python check_install.py

Checks, in order:
  1. Python version and the three packages the polarimeter needs (numpy, matplotlib, pyvisa)
  2. config.py loads, and shows the oscilloscope resource it will look for
  3. pax_match_cal.json loads and agrees with config.py (the calibration is only valid for that config)
  4. the maths self-test of pax_match.py passes
It prints PASS / FAIL / WARN for every line and a verdict at the end.  It never opens the scope.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

results = []


def line(status: str, text: str) -> None:
    results.append(status)
    print(f"  [{status}] {text}")


def main() -> int:
    print(f"\n  Python {sys.version.split()[0]} at {sys.executable}")
    if sys.version_info < (3, 8):
        line("FAIL", "Python 3.8 or newer is needed")
    else:
        line("PASS", "Python version")

    for mod, why in (("numpy", "maths and the sphere plot"),
                     ("matplotlib", "the live Poincare sphere window"),
                     ("pyvisa", "talking to the oscilloscope over USB")):
        try:
            m = __import__(mod)
            line("PASS", f"{mod} {getattr(m, '__version__', '')}")
        except ImportError:
            line("FAIL", f"{mod} is not installed ({why}).  Fix:  pip install {mod}")

    try:
        import pyvisa
        try:
            rm = pyvisa.ResourceManager()
            line("PASS", f"VISA backend found: {rm}")
        except Exception as exc:                                        # noqa: BLE001
            line("WARN", f"pyvisa is installed but no VISA backend could be opened ({exc}). "
                         "Install NI-VISA, or:  pip install pyvisa-py pyusb")
    except ImportError:
        pass

    try:
        import config
        line("PASS", f"config.py loads (scope resource {getattr(config, 'SCOPE_RESOURCE', None)!r}, "
                     f"connection {getattr(config, 'SCOPE_CONNECTION', '?')!r})")
    except Exception as exc:                                            # noqa: BLE001
        line("FAIL", f"config.py does not load: {exc}")
        config = None

    cal_path = HERE / "pax_match_cal.json"
    cal = None
    try:
        cal = json.loads(cal_path.read_text(encoding="utf-8"))
        line("PASS", f"pax_match_cal.json: fitted {cal.get('created', '?')} from {cal.get('source_steps', '?')} "
                     f"({cal.get('n_states', '?')} states)")
        line("PASS" if cal.get("quad") else "WARN",
             "quadratic model present" if cal.get("quad") else "no quadratic model in the calibration file "
             "(START_POLARIMETER.bat uses --model quad and will refuse to start)")
    except Exception as exc:                                            # noqa: BLE001
        line("FAIL", f"pax_match_cal.json cannot be read: {exc}")

    if cal is not None and config is not None:
        try:
            import pax_match
            bad = pax_match._cfg_mismatch(cal)
            if bad:
                line("FAIL", "config.py differs from the calibration the mapping was fitted with:")
                for b in bad:
                    print("         -", b)
                print("         The mapping is then invalid: do not trust the PAX-frame numbers until it is re-fitted.")
            else:
                line("PASS", "config.py matches the calibration the mapping was fitted with")
        except Exception as exc:                                        # noqa: BLE001
            line("FAIL", f"could not compare config.py with the calibration: {exc}")

    try:
        out = subprocess.run([sys.executable, str(HERE / "pax_match.py"), "--selftest"], capture_output=True,
                             text=True, timeout=120)
        if out.returncode == 0 and "selftest OK" in out.stdout:
            line("PASS", "pax_match.py maths self-test")
        else:
            line("FAIL", "pax_match.py self-test:\n" + (out.stdout + out.stderr)[-600:])
    except Exception as exc:                                            # noqa: BLE001
        line("FAIL", f"could not run the self-test: {exc}")

    print()
    if "FAIL" in results:
        print("  RESULT: NOT READY.  Fix the FAIL lines above (the text after each one says how).")
        return 1
    if "WARN" in results:
        print("  RESULT: probably ready, but read the WARN lines.")
        return 0
    print("  RESULT: ready.  Connect the scope and run START_POLARIMETER.bat.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
