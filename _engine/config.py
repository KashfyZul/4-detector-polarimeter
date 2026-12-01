"""
=============================================================================
  POLARIMETER CONFIGURATION  --  the only file you should need to edit
=============================================================================

  Source --> NPBS --+--> [PBS] --T--> Right  (A_H)
                    |           --R--> Bottom (A_V)      arm A, no QWP
                    |
                    +--> [QWP] [PBS] --T--> Top    (B_H)
                                     --R--> Left   (B_V)  arm B

  Measures S0, s1, s3.   s2 is NOT measurable with this architecture.

  CHANGE LOG
    rev 1 : A = Top/Left,     B = Right/Bottom
    rev 2 : arms swapped.  QWP moved to the Top/Left path.
            A = Right/Bottom, B = Top/Left
    rev 3 : new calibration dataset, all channels at GAIN = 20.
            Transmitted-port extinction up ~2x (Right 2679:1, Top 1191:1).
            Stray light much reduced -- no channel now exceeds WARN_BG_SHARE.
            Mapping unchanged from rev 2.
    rev 4 : added section 0b (oscilloscope connection).  SCOPE_RESOURCE is
            now pinned by serial number -- auto-find was grabbing a
            different USB instrument whenever one was plugged in, which
            surfaced as a misleading VI_ERROR_RSRC_LOCKED on the first write.
=============================================================================
"""

from channel import Channel

# -----------------------------------------------------------------------
#  0.  ACQUISITION CONDITIONS
#      This calibration is valid ONLY at these settings.  Dark offsets and
#      full-scale spans do NOT transfer between transimpedance gains.
# -----------------------------------------------------------------------
GAIN = 20          # all four channels, rev 3 dataset

# -----------------------------------------------------------------------
#  0b.  OSCILLOSCOPE CONNECTION  (Multicomp Pro MP720681, 4 channel)
# -----------------------------------------------------------------------

# Transport:  "visa"   -> Oscilloscope.connect(SCOPE_RESOURCE)    USB / LXI
#             "socket" -> Oscilloscope.connect_socket(HOST, PORT) raw TCP
#
# Raw TCP has no VISA layer and no exclusive resource lock, so it sidesteps
# the USB enumeration and locking problems entirely.  Switch to "socket" if
# USB keeps misbehaving.
SCOPE_CONNECTION = "visa"

# Exact VISA resource string -- get it from `python list_instruments.py`.
#
# !! DO NOT LEAVE THIS AS None.  Auto-find opens the FIRST USB instrument it
#    enumerates.  With another USB device attached, that may not be the
#    scope: the open succeeds, then the first :CHANnel write is refused and
#    VISA reports VI_ERROR_RSRC_LOCKED, which looks like a lock but is not.
#    The serial number in this string makes the match unambiguous regardless
#    of plug order or hub topology.
SCOPE_RESOURCE = 'USB0::0x5345::0x1235::25480073::INSTR'

# Identity guard.  Any distinctive substring of the scope's *IDN? reply;
# connect() aborts with a clear message if it does not match.
# Set to "" to disable the check.
SCOPE_IDN_CONTAINS = "720681"

# Raw TCP settings (used when SCOPE_CONNECTION = "socket")
SCOPE_HOST = "192.168.1.252"
SCOPE_PORT = 8866

SCOPE_TIMEOUT_S = 10.0

# -----------------------------------------------------------------------
#  1.  CHANNEL CALIBRATION
#      v_max / v_min  : extremes of that port's sweep, RAW volts
#      v_dark_bg      : beam blocked, detector UNCAPPED (includes room light)
#      v_dark_tr      : detector CAPPED, room dark (electronics only)
#      channel_num    : oscilloscope input this detector is wired to
#
#      rev 3 source values (highlighted rows of the measurement table):
#        Right   max 6.427 @ HWP 122 / QWP 2     min 0.007462 @ HWP 356 / QWP 2
#        Bottom  max 6.111 @ HWP 172 / QWP 350   min 0.062     @ HWP 37  / QWP 349
#        Top     max 5.56  @ HWP 37  / QWP 351   min 0.01335   @ HWP 171 / QWP 348
#        Left    max 5.8   @ HWP 172 / QWP 350   min 0.05608   @ HWP 37  / QWP 349
# -----------------------------------------------------------------------
CH = {
    #  arm A  --  no QWP  ---------------------------------------------------
    "A_H": Channel("Right",  "transmitted",  v_max=5.2797, v_min=-0.00234375,
                   v_dark_bg=-0.027961, v_dark_tr=-0.030797, channel_num=1),   # A_H Right
                # v_dark_bg=-0.01375, v_dark_tr=-0.018383, channel_num=1),   # A_H Right
    "A_V": Channel("Bottom", "reflected",   v_max=5.5667, v_min=0.190573,
                   v_dark_bg=0.045164, v_dark_tr=0.044617, channel_num=2),   # A_V Bottom
    #  arm B  --  QWP in beam  ----------------------------------------------
    "B_H": Channel("Top",    "transmitted", v_max=4.6385, v_min=0.08, # 2.36
                   v_dark_bg=0.079875, v_dark_tr=0.079812, channel_num=3),   # B_H Top
    "B_V": Channel("Left",   "reflected",   v_max=4.9412, v_min=0.0714063, # 2.52
                   v_dark_bg=0.00078906, v_dark_tr=0.00079688, channel_num=4),   # B_V Left
}

# Fixed logical order -- do NOT reorder, the maths assumes it.
ORDER = ["A_H", "A_V", "B_H", "B_V"]
# PORT_TO_CHANNEL = ["A_H":1, "A_V":2, "B_H":3, "B_V":4]

# -----------------------------------------------------------------------
#  2.  MEASUREMENT OPTIONS
# -----------------------------------------------------------------------

# Which dark to use.
#   "background" -> v_dark_bg      "true" -> v_dark_tr
#
# IMPORTANT: span normalisation (V - Vmin)/(Vmax - Vmin) makes the dark
# offset cancel IDENTICALLY, so this setting does NOT change s1 or s3.
# It is retained because the diagnostics below do depend on it.
DARK_MODE = "background"

# -----------------------------------------------------------------------
#  2b.  SESSION DARK  (quick v_dark_bg scan once, at the start of main.py)
#
#  The scope/amplifier zero wanders by a few mV between sessions.  At start-up
#  the program can re-measure the beam-blocked dark of each detector (about
#  10 s) and subtract the result from the LIVE readings of this session only.
#  It NEVER changes v_max, v_min, v_dark_bg or v_dark_tr above -- those stay
#  exactly as entered, and the diagnostics (ER, stray-light share) still use them.
#  The session values are shown under 'c' (calibration) and written to
#  SESSION_DARK_LOG so any run can be reproduced from the raw logged volts.
# -----------------------------------------------------------------------
SESSION_DARK_SCAN = True       # False = skip the scan, behave exactly as before

# What is subtracted from each live reading V:
#   "delta"    : (session dark - v_dark_bg above).  RECOMMENDED.  v_min and v_max
#                were measured with the old dark already inside them, so only the
#                CHANGE in zero since then must be removed.
#   "absolute" : the whole session dark.  Subtracting a dark that v_min/v_max
#                already contain double-counts it (about 1-2 % of n on a channel
#                whose dark is 80 mV).  Only for comparison.
SESSION_DARK_MODE = "delta"

SESSION_DARK_SAMPLES = 10       # VAVG readings averaged per channel (~10 s in all)
SESSION_DARK_MAX_DEV_V = 0.25   # session dark further than this from v_dark_bg
                                # means light is reaching the detector: refuse it
SESSION_DARK_LOG = "session_dark_log.csv"   # None disables the log

# Sign of s3.  Determined on the bench with known circular light.
# +1 : B_V (Left) goes bright for RIGHT circular
# -1 : B_V (Left) goes bright for LEFT circular
#
# Still UNVALIDATED for the rev 2 arm arrangement.  Run `python validate.py`.
S3_SIGN = +1

# Non-perpendicularity of the two analysers (a.b), the in-phase term "p" printed by
#   detector calibration/hwp_sweep_log.py  (QWP retardance != 90 deg, PBS tilt ...).
# It lets s1^2 + s3^2 exceed 1 (rho up to sqrt(1+|p|)).  When non-zero, stokes() removes
# it:  s3 = (s3_meas + S3_SIGN*p*s1) / sqrt(1 - p^2).   0.0 = off (previous behaviour).
# Measure p with the QWP locked and the FINAL v_max/v_min in this file; average 2 sweeps.
A_DOT_B = 0.0

# -----------------------------------------------------------------------
#  3.  OUTPUT OPTIONS
# -----------------------------------------------------------------------
LOG_CSV   = "polarimeter_log.csv"   # None disables logging
AUTO_PLOT = True                    # live Poincare sphere (toggle with 'p')

# -----------------------------------------------------------------------
#  4.  WARNING THRESHOLDS
# -----------------------------------------------------------------------
WARN_ARM_MISMATCH = 0.05   # fractional disagreement between arm totals
WARN_POWER_DRIFT  = 0.10   # |S0 - 1| above this flags source drift
WARN_N_MARGIN     = 0.05   # tolerance on n outside [0, 1]
WARN_BG_SHARE     = 0.50   # flag a channel whose null is >50% stray light

# -----------------------------------------------------------------------
#  5.  PLOT APPEARANCE
# -----------------------------------------------------------------------
PLOT_FIGSIZE       = (12, 5.8)
PLOT_ELEV_AZIM     = (22, 35)
PLOT_HISTORY       = True    # trail of previous shots (drift visualisation)
PLOT_HISTORY_ARCS  = False   # also redraw every past arc (gets cluttered)
PLOT_ARC_POINTS    = 181     # resolution of the surface locus
PLOT_SHOW_CHORD    = True    # interior chord -- the TRUE locus of states
