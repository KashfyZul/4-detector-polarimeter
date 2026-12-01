"""Channel data container.  No dependencies -- safe to import anywhere."""

from dataclasses import dataclass


@dataclass
class Channel:
    """One detector behind one PBS port.

    name       bench label, e.g. "Top"
    port       "transmitted" (p-pol, H) or "reflected" (s-pol, V)
    v_max      max reading of that port's sweep, raw volts
    v_min      min reading / null, raw volts
    v_dark_bg  dark with background light present (beam blocked, uncapped)
    v_dark_tr  true dark (detector capped, room dark)
    channel_num range from 1 to 4 for 4 channel oscilloscope
    """
    name:      str
    port:      str
    v_max:     float
    v_min:     float
    v_dark_bg: float
    v_dark_tr: float
    channel_num: int

    @property
    def span(self) -> float:
        """Vmax - Vmin.  Dark offset cancels identically in this difference."""
        return self.v_max - self.v_min

    @property
    def background(self) -> float:
        """Stray/room light contribution, volts."""
        return self.v_dark_bg - self.v_dark_tr

    @property
    def null_above_dark(self) -> float:
        """How far the null sits above the TRUE electronics floor."""
        return self.v_min - self.v_dark_tr

    @property
    def null_above_background(self) -> float:
        """Optical leakage only -- null minus dark AND stray light."""
        return self.v_min - self.v_dark_bg
