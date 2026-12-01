"""
Offline test of the start-up dark scan (session_dark.py) against the simulated
bench.  No hardware.   python test_session_dark.py
"""
import copy
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PARENT = os.path.dirname(HERE)
sys.path[:0] = [HERE, PARENT]

import config
import calibration
import session_dark
from sim_hardware import make_sim

SHIFT = {"A_H": 0.012, "A_V": -0.006, "B_H": 0.004, "B_V": -0.010}   # zero drift since calibration


def sim_blocked():
    sim = make_sim("mpc")
    b = sim.bench
    for k in config.ORDER:                        # bench dark = config dark_bg + drift
        b.DARK = dict(b.DARK)
        b.BG = dict(b.BG)
        b.DARK[k] = config.CH[k].v_dark_tr + SHIFT[k]
        b.BG[k] = config.CH[k].v_dark_bg - config.CH[k].v_dark_tr
    b.noise_v = 0.0004
    b.dark_mode = "bg"
    return sim


def scripted(answers):
    it = iter(answers)
    return lambda prompt="": next(it)


def check(name, ok):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}")
    if not ok:
        check.failed = True


check.failed = False
config.SESSION_DARK_LOG = None
before = copy.deepcopy(config.CH)

# 1. scan, delta mode
config.SESSION_DARK_MODE = "delta"
sim = sim_blocked()
ok = session_dark.run_startup(sim.scope, input_fn=scripted([""]), sleep=sim.clock.sleep)
print()
check("scan applied", ok)
for k in config.ORDER:
    c = config.CH[k]
    off = calibration.session_offset(c)
    check(f"{k}: delta offset {off*1e3:+.2f} mV ~ drift {SHIFT[k]*1e3:+.1f} mV",
          abs(off - SHIFT[k]) < 0.0015)
check("config.CH untouched (v_max, v_min, dark_bg, dark_tr)", config.CH == before)

# 2. effect on n: a reading that is the calibrated v_min plus the zero drift must give n = 0
for k in config.ORDER:
    c = config.CH[k]
    n0 = calibration.normalise(c.v_min + SHIFT[k], c)
    check(f"{k}: null + zero-drift -> n = {n0:+.4f} (expect ~0)", abs(n0) < 0.0005)
calibration.clear_session_offsets()
n_old = calibration.normalise(config.CH["A_H"].v_min + SHIFT["A_H"], config.CH["A_H"])
check(f"without scan the same reading gives n = {n_old:+.4f} (the error being removed)", n_old > 0.001)

# 3. absolute mode
config.SESSION_DARK_MODE = "absolute"
sim = sim_blocked()
session_dark.run_startup(sim.scope, input_fn=scripted([""]), sleep=sim.clock.sleep)
c = config.CH["B_H"]
check(f"absolute mode subtracts whole dark ({calibration.session_offset(c)*1e3:.1f} mV)",
      abs(calibration.session_offset(c) - (c.v_dark_bg + SHIFT['B_H'])) < 0.0015)
config.SESSION_DARK_MODE = "delta"

# 4. skip path = old behaviour
calibration.clear_session_offsets()
ok = session_dark.run_startup(sim.scope, input_fn=scripted(["s"]), sleep=sim.clock.sleep)
check("skip -> no offsets", (not ok) and calibration.session_offset(config.CH["A_H"]) == 0.0)

# 5. disabled in config
config.SESSION_DARK_SCAN = False
ok = session_dark.run_startup(sim.scope, input_fn=scripted([]), sleep=sim.clock.sleep)
check("SESSION_DARK_SCAN=False -> nothing happens, no prompt", not ok)
config.SESSION_DARK_SCAN = True

# 6. beam not blocked -> refused, then skipped
sim = make_sim("mpc")                         # beam ON
ok = session_dark.run_startup(sim.scope, input_fn=scripted(["", "s"]), sleep=sim.clock.sleep)
check("light on detectors -> flagged, not applied when skipped",
      (not ok) and calibration.session_offset(config.CH["A_H"]) == 0.0)

# 7. total scan time (virtual)
sim = sim_blocked()
t0 = sim.clock.now()
session_dark.measure_dark(sim.scope, 10, sim.clock.sleep)
print(f"  scan time on the model: {sim.clock.now() - t0:.1f} s (default 200 ms timer)")

print("\nFAILED" if check.failed else "\nALL PASSED")
sys.exit(1 if check.failed else 0)
