"""Dark subtraction, span normalisation, extinction ratio, diagnostics."""

import config
from channel import Channel


def dark_of(ch: Channel) -> float:
    """Dark voltage per config.DARK_MODE.

    Note: this cancels out of normalise(), so it does not affect s1/s3.
    """
    return ch.v_dark_bg if config.DARK_MODE == "background" else ch.v_dark_tr


# ---------------------------------------------------------------------------
#  Session zero-offset  (set ONCE at start-up by session_dark.py)
#
#  Holds, per scope channel number, a voltage that is subtracted from each LIVE
#  reading and from nothing else.  config.CH (v_max, v_min, v_dark_bg, v_dark_tr)
#  is never modified, and the diagnostics below (extinction, background_share)
#  keep using the config values.  Empty dict = no correction (old behaviour).
# ---------------------------------------------------------------------------
_SESSION_OFFSET: dict = {}


def set_session_offsets(offsets: dict) -> None:
    """offsets: {scope channel number: volts to subtract from live readings}."""
    _SESSION_OFFSET.clear()
    _SESSION_OFFSET.update({int(k): float(v) for k, v in offsets.items()})


def clear_session_offsets() -> None:
    _SESSION_OFFSET.clear()


def session_offset(ch: Channel) -> float:
    return _SESSION_OFFSET.get(ch.channel_num, 0.0)


def normalise(v_raw: float, ch: Channel) -> float:
    """
        n = (V - Vmin) / (Vmax - Vmin)

    A start-up session offset (see above), if one was measured, is subtracted
    from the live reading first.  v_min / v_max are used exactly as configured.

    Removes in ONE step:
      * dark offset            -- cancels in the difference
      * PBS leakage            -- Vmin IS the leakage floor, so n=0 sits on it
      * channel gain mismatch  -- each channel divided by its own span
      * NPBS split imbalance   -- each arm self-normalises

    n = 1 -> all of this arm's light in this port
    n = 0 -> port nulled

    Because Vmin was measured WITH leakage present, no further
    1/(1 - 2/ER) correction is needed.  Applying one double-corrects.
    """
    v_raw = v_raw - session_offset(ch)        # live reading only; config untouched
    d = dark_of(ch)
    if ch.span <= 0:
        raise ValueError(f"{ch.name}: v_max must exceed v_min")
    return ((v_raw - d) - (ch.v_min - d)) / ch.span


def extinction(ch: Channel) -> float:
    """System ER = (Vmax - Vdark_true) / (Vmin - Vdark_true).

    Uses TRUE dark deliberately: folding background light into the offset
    inflates ER.  This is SYSTEM extinction (PBS + input purity + stray
    light), i.e. a LOWER BOUND on the cube's own component spec.
    """
    num = ch.v_max - ch.v_dark_tr
    den = ch.null_above_dark
    return float("inf") if den <= 0 else num / den


def extinction_optical(ch: Channel) -> float:
    """ER with stray light ALSO removed -- closer to the cube's own spec.

    Optimistic: assumes background is perfectly subtractable.  The truth
    lies between extinction() and this.
    """
    num = ch.v_max - ch.v_dark_bg
    den = ch.null_above_background
    return float("inf") if den <= 0 else num / den


def background_share(ch: Channel) -> float:
    """Fraction of the null that is stray light rather than PBS leakage."""
    den = ch.null_above_dark
    return 0.0 if den <= 0 else ch.background / den


def show_calibration() -> None:
    print(f"\n  Calibration in use      (dark mode: {config.DARK_MODE},  "
          f"S3_SIGN: {config.S3_SIGN:+d})")
    print("  " + "-" * 92)
    print(f"   {'port':<5}{'det':<8}{'pbs':<13}{'Vmax':>7}{'Vmin':>9}"
          f"{'dark_bg':>10}{'dark_tr':>10}{'ER_sys':>10}{'ER_opt':>10}"
          f"{'bg%':>8}")
    flagged = []
    for key in config.ORDER:
        c = config.CH[key]
        er, ero = extinction(c), extinction_optical(c)
        bg = background_share(c)
        er_s = "inf" if er == float("inf") else f"{er:,.0f}:1"
        ero_s = "inf" if ero == float("inf") else f"{ero:,.0f}:1"
        if bg > config.WARN_BG_SHARE:
            flagged.append((key, c.name, bg))
        print(f"   {key:<5}{c.name:<8}{c.port:<13}{c.v_max:>7.3f}"
              f"{c.v_min:>9.4f}{c.v_dark_bg:>10.5f}{c.v_dark_tr:>10.6f}"
              f"{er_s:>10}{ero_s:>10}{100*bg:>7.0f}%")
    print("  " + "-" * 92)
    print("   ER_sys : PBS + input purity + stray light   (true dark removed)")
    print("   ER_opt : stray light ALSO removed           (optimistic bound)")
    print("   bg%    : share of the null that is stray light, not leakage")
    if flagged:
        print("\n   !! STRAY-LIGHT LIMITED -- these nulls are mostly room light:")
        for key, name, bg in flagged:
            print(f"      {key} ({name}): {100*bg:.0f}% of the null is background."
                  "  Baffle / iris this detector.")
    if _SESSION_OFFSET:
        print("\n  Session dark offset (start-up scan; applied to live readings only,"
              " the table above is unchanged)")
        print(f"   {'port':<5}{'det':<8}{'subtracted from live V':>24}")
        for key in config.ORDER:
            c = config.CH[key]
            print(f"   {key:<5}{c.name:<8}{session_offset(c)*1e3:>21.2f} mV")
