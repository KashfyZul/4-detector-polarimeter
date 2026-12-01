"""Bench sign-check.  Run standalone:   python validate.py

Verifies the two conventions that CANNOT be recovered from data later:
  * arm A port assignment  -> sign of s1
  * QWP handedness         -> sign of s3
"""

import config
from stokes import stokes

CASES = [
    ("HORIZONTAL linear", "s1 ~ +1, s3 ~ 0",
     lambda r: r["s1"] > 0.8,
     "s1 came out negative -> swap the A_H and A_V entries in config.CH"),
    ("VERTICAL linear", "s1 ~ -1, s3 ~ 0",
     lambda r: r["s1"] < -0.8,
     "s1 came out positive -> swap the A_H and A_V entries in config.CH"),
    ("CIRCULAR (known handedness)", "s1 ~ 0, |s3| ~ 1",
     lambda r: abs(r["s3"]) > 0.8,
     "|s3| small -> QWP not at 45 deg, or arm B ports swapped"),
    ("45 deg linear", "s1 ~ 0, s3 ~ 0  (expected blind spot)",
     lambda r: abs(r["s1"]) < 0.2 and abs(r["s3"]) < 0.2,
     "unexpected -- check the arm A port assignment"),
]


def run():
    print("\n  VALIDATION -- inject each state, enter the four voltages.")
    print("  Press Ctrl-C to stop.\n")
    for title, expect, test, hint in CASES:
        print(f"  --- inject {title}")
        print(f"      expect: {expect}")
        try:
            readings = {k: float(input(f"       {k:4s} "
                                       f"[{config.CH[k].name}]  V = "))
                        for k in config.ORDER}
        except KeyboardInterrupt:
            print("\n  stopped.\n"); return
        except ValueError:
            print("      -> bad number, skipping this case.\n"); continue

        r = stokes(readings)
        ok = test(r)
        print(f"      got:    s1 = {r['s1']:+.4f}   s3 = {r['s3']:+.4f}   "
              f"arc = {r['arc_deg']:.1f} deg   {'PASS' if ok else 'FAIL'}")
        if not ok:
            print(f"      -> {hint}")
        if title.startswith("CIRCULAR"):
            sense = "right" if r["s3"] > 0 else "left"
            print(f"      -> with S3_SIGN = {config.S3_SIGN:+d}, this reads as "
                  f"{sense}-circular.")
            print( "         If that is wrong, flip S3_SIGN in config.py.")
        print()
    print("  Write the confirmed convention on the breadboard.\n")


if __name__ == "__main__":
    run()
