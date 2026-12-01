#!/usr/bin/env python3
"""
sphere_viewer.py -- interactive Poincare sphere of a pax_match_verify run.

Every state of the run is drawn twice on the unit sphere:
    BLUE circle      the PAX1000 Stokes vector
    RED diamond      the fiberbench vector (the one of the two mirror candidates closest to the PAX)
A thin grey line joins the two points of a state.

    drag with the left mouse button        rotate the sphere (like main.py's sphere)
    mouse wheel / right-drag               zoom (standard matplotlib 3-D behaviour)
    hover over any point                   highlights that point AND its partner (PAX <-> fiberbench) and prints
                                           S1, S2, S3, azimuth and ellipticity of both below the sphere
    f                                      freeze / unfreeze the current selection (to rotate while reading)
    left / right arrow                     previous / next state
    t                                      TRACE MODE on/off: draws the path through all states in step order
                                           (step 1 -> last step) for BOTH instruments, PAX in blue and fiberbench in
                                           red, along great-circle arcs on the sphere; each segment is darker than
                                           the one before (pale = early, dark = late); square = first state,
                                           star = last state
    n                                      step numbers next to the points (trace mode) on/off
    q                                      quit

USAGE
    python sphere_viewer.py                                  newest  verify runs\\*_compare_with_arc.csv
    python sphere_viewer.py path\\to\\verify_..._compare_with_arc.csv
    python sphere_viewer.py file.csv --trace                           start with the trace on
    python sphere_viewer.py file.csv --save sphere.png --select 12     static picture of state 12 (no window)
    python sphere_viewer.py file.csv --save trace.png --trace          static picture of the full trace

Reads the CSV written by pax_match_verify.py (+ the closest_* columns).  If the closest_* columns are missing,
the closest candidate is worked out from the sel_* / alt_* columns.  Needs numpy and matplotlib.
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RUNS = HERE / "verify runs"

PAX_COLOR = "#1f5fbf"          # blue
FB_COLOR = "#d62728"           # red
HILITE = "#ffc400"             # gold ring on the selected pair
PICK_PX = 14                   # hover radius, pixels

_LANDMARKS = [((1, 0, 0), "H"), ((-1, 0, 0), "V"), ((0, 1, 0), "45"), ((0, -1, 0), "135"),
              ((0, 0, 1), "R"), ((0, 0, -1), "L")]


# ===========================================================================
#  Data
# ===========================================================================

def az_el(v) -> tuple:
    """Azimuth = 1/2 atan2(S2, S1), ellipticity = 1/2 asin(S3), both in degrees."""
    v = np.asarray(v, float)
    n = np.linalg.norm(v)
    v = v / n if n > 0 else v
    return (0.5 * math.degrees(math.atan2(v[1], v[0])),
            0.5 * math.degrees(math.asin(max(-1.0, min(1.0, float(v[2]))))))


def _ang(a, b) -> float:
    a, b = np.asarray(a, float), np.asarray(b, float)
    return math.degrees(math.atan2(np.linalg.norm(np.cross(a, b)), float(a @ b)))


def load(path: Path) -> list:
    with open(path, newline="", encoding="utf-8-sig") as f:
        rd = csv.DictReader(f)
        cols = rd.fieldnames or []
        rows = list(rd)
    need = ["state", "pax_s1", "pax_s2", "pax_s3"]
    miss = [c for c in need if c not in cols]
    if miss:
        raise SystemExit(f"{path.name}: missing columns {miss}: is this a pax_match_verify *_compare.csv?")
    have_closest = all(c in cols for c in ("closest_s1", "closest_s2", "closest_s3"))
    have_cand = all(c in cols for c in ("sel_s1", "sel_s2", "sel_s3", "alt_s1", "alt_s2", "alt_s3"))
    if not have_closest and not have_cand:
        raise SystemExit(f"{path.name}: neither closest_* nor sel_*/alt_* columns found")

    def num(r, c):
        v = r.get(c, "")
        return float(v) if v not in ("", None) else math.nan

    out = []
    for r in rows:
        if r.get("ok") not in ("1", "1.0"):
            continue
        pax = np.array([num(r, "pax_s1"), num(r, "pax_s2"), num(r, "pax_s3")])
        if have_closest and r.get("closest_s1") not in ("", None):
            fb = np.array([num(r, "closest_s1"), num(r, "closest_s2"), num(r, "closest_s3")])
            side = r.get("closest_side", "")
        elif have_cand:
            c = {"sel": np.array([num(r, f"sel_s{i}") for i in (1, 2, 3)]),
                 "alt": np.array([num(r, f"alt_s{i}") for i in (1, 2, 3)])}
            side = min(c, key=lambda k: _ang(c[k], pax))
            fb = c[side]
        else:
            continue
        if not (np.all(np.isfinite(pax)) and np.all(np.isfinite(fb))):
            continue
        pu, fu = pax / np.linalg.norm(pax), fb / np.linalg.norm(fb)
        out.append({
            "state": int(float(r["state"])), "kind": r.get("kind", ""),
            "pax": pax, "fb": fb, "pax_u": pu, "fb_u": fu, "side": side,
            "pax_az_el": az_el(pax), "fb_az_el": az_el(fb),
            "angle": _ang(pu, fu), "arc": math.radians(_ang(pu, fu)),
            "dop": num(r, "pax_dop"), "power": num(r, "pax_power_dbm"),
            "paddles": tuple(num(r, c) for c in ("p1_cmd", "p2_cmd", "p3_cmd")),
        })
    if not out:
        raise SystemExit("no usable states in the file")
    return out


# ===========================================================================
#  Viewer
# ===========================================================================

class Viewer:
    def __init__(self, states: list, title: str, interactive: bool = True):
        import matplotlib.pyplot as plt
        from mpl_toolkits.mplot3d import proj3d
        self.plt, self.proj3d = plt, proj3d
        self.S = states
        n = len(states)
        self.P = np.array([s["pax_u"] for s in states])
        self.F = np.array([s["fb_u"] for s in states])
        self.sel = None                     # (index, 'pax' | 'fb')
        self.frozen = False

        self.fig = plt.figure(figsize=(10.5, 9.4))
        try:
            self.fig.canvas.manager.set_window_title("Poincare sphere: PAX vs fiberbench")
        except Exception:
            pass
        self.ax = self.fig.add_axes([0.02, 0.27, 0.96, 0.71], projection="3d")
        self._frame()

        ax = self.ax
        try:
            ax.computed_zorder = False          # respect zorder: fiberbench diamonds on top of the PAX circles
        except Exception:
            pass
        # pair lines (state-wise correspondence)
        for p, f in zip(self.P, self.F):
            ax.plot([p[0], f[0]], [p[1], f[1]], [p[2], f[2]], color="0.55", lw=0.8, alpha=0.7, zorder=4)
        self.sc_pax = ax.scatter(*self.P.T, s=95, c=PAX_COLOR, edgecolors="k", linewidths=0.6,
                                 depthshade=False, label="PAX1000", zorder=6)
        self.sc_fb = ax.scatter(*self.F.T, s=36, c=FB_COLOR, marker="D", edgecolors="k", linewidths=0.6,
                                depthshade=False, label="Fiberbench (closest candidate)", zorder=7)
        # highlight artists (created once, moved on hover)
        self.h_line, = ax.plot([], [], [], color="k", lw=2.2, zorder=9)
        self.h_pax, = ax.plot([], [], [], "o", ms=20, mfc="none", mec=HILITE, mew=3.0, zorder=10)
        self.h_fb, = ax.plot([], [], [], "o", ms=17, mfc="none", mec=HILITE, mew=3.0, zorder=10)
        ax.legend(loc="upper left", fontsize=10, frameon=True)
        self._build_trace()

        self.ax_txt = self.fig.add_axes([0.03, 0.02, 0.94, 0.23])
        self.ax_txt.axis("off")
        self.txt = self.ax_txt.text(0.0, 1.0, "", va="top", ha="left", family="monospace", fontsize=10.2,
                                    transform=self.ax_txt.transAxes)
        self.title = title
        ang = np.array([s["angle"] for s in states])
        self.summary = (f"{n} states   angle PAX <-> closest fiberbench vector:  median {np.median(ang):.2f} deg,  "
                        f"95 % {np.percentile(ang, 95):.2f} deg,  max {ang.max():.2f} deg")
        self._show(None)
        if interactive:
            self.fig.canvas.mpl_connect("motion_notify_event", self._on_move)
            self.fig.canvas.mpl_connect("key_press_event", self._on_key)

    # ---- static frame (same look as main.py's sphere) ----------------------------------------------------
    def _frame(self):
        ax = self.ax
        u, v = np.linspace(0, 2 * np.pi, 70), np.linspace(0, np.pi, 35)
        ax.plot_surface(np.outer(np.cos(u), np.sin(v)), np.outer(np.sin(u), np.sin(v)),
                        np.outer(np.ones_like(u), np.cos(v)), color="steelblue", alpha=0.10, linewidth=0,
                        antialiased=True, zorder=0)
        t, z0 = np.linspace(0, 2 * np.pi, 200), np.zeros(200)
        ax.plot(np.cos(t), np.sin(t), z0, "k-", lw=1.0, alpha=0.45)
        ax.plot(np.cos(t), z0, np.sin(t), "k--", lw=0.6, alpha=0.25)
        ax.plot(z0, np.cos(t), np.sin(t), "k--", lw=0.6, alpha=0.25)
        for vec, lbl in _LANDMARKS:
            ax.plot([0, vec[0]], [0, vec[1]], [0, vec[2]], color="gray", lw=0.8, alpha=0.55)
            ax.text(1.18 * vec[0], 1.18 * vec[1], 1.18 * vec[2], lbl, fontsize=11, weight="bold", ha="center")
        ax.set_xlabel("$s_1$  (H/V)")
        ax.set_ylabel("$s_2$  (45/135)")
        ax.set_zlabel("$s_3$  (R/L)")
        ax.set_box_aspect([1, 1, 1])
        ax.set_xlim(-1.2, 1.2); ax.set_ylim(-1.2, 1.2); ax.set_zlim(-1.2, 1.2)
        ax.view_init(elev=22, azim=35)

    # ---- trace mode ----------------------------------------------------------------------------------------
    @staticmethod
    def _slerp(a, b, n=14):
        """Points of the shorter great-circle arc from unit vector a to unit vector b (n points, ends included)."""
        w = math.acos(max(-1.0, min(1.0, float(a @ b))))
        if w < 1e-9:
            return np.array([a, b])
        t = np.linspace(0.0, 1.0, n)[:, None]
        return (np.sin((1 - t) * w) * a + np.sin(t * w) * b) / math.sin(w)

    def _build_trace(self):
        """Path through the states in step order, one coloured line per instrument (arcs on the sphere surface;
        each segment darker than the one before, so the direction of travel reads from light to dark)."""
        from matplotlib import colors as mcolors
        from mpl_toolkits.mplot3d.art3d import Line3DCollection
        ax, n = self.ax, len(self.S)
        self.trace_artists, self.trace_labels = [], []
        self.trace_on, self.labels_on = False, True
        if n < 2:
            return
        for pts, base, tag, off in ((self.P, PAX_COLOR, "pax", 1.07), (self.F, FB_COLOR, "fb", 1.14)):
            segs, cols = [], []
            rgb = np.array(mcolors.to_rgb(base))
            for k in range(n - 1):
                arc = self._slerp(pts[k], pts[k + 1])
                shade = 0.25 + 0.75 * k / max(1, n - 2)                    # step 1 -> 40 : pale -> full colour
                c = (1 - shade) * np.ones(3) + shade * rgb
                for a, b in zip(arc[:-1], arc[1:]):
                    segs.append([a, b])
                    cols.append((*c, 0.95))
            lc = Line3DCollection(segs, colors=cols, linewidths=2.4, zorder=5)
            lc.set_visible(False)
            ax.add_collection3d(lc)
            self.trace_artists.append(lc)
            # start / end markers and step numbers
            st, = ax.plot([pts[0][0]], [pts[0][1]], [pts[0][2]], "s", ms=11, mfc="none", mec=base, mew=2.4, zorder=8)
            en, = ax.plot([pts[-1][0]], [pts[-1][1]], [pts[-1][2]], "*", ms=15, mfc=base, mec="k", mew=0.8, zorder=8)
            for a in (st, en):
                a.set_visible(False)
                self.trace_artists.append(a)
            for k, p in enumerate(pts):
                s = self.S[k]["state"]
                t = ax.text(p[0] * off, p[1] * off, p[2] * off, str(s), fontsize=7, color=base, ha="center",
                            va="center", zorder=11)
                t.set_visible(False)
                self.trace_labels.append(t)

    def set_trace(self, on: bool):
        """Show / hide the step-by-step trace (PAX = blue path, fiberbench = red path, step 1 -> last step)."""
        if not self.trace_artists:
            return
        self.trace_on = bool(on)
        for a in self.trace_artists:
            a.set_visible(self.trace_on)
        for t in self.trace_labels:
            t.set_visible(self.trace_on and self.labels_on)
        self._show(self.sel)

    # ---- picking -----------------------------------------------------------------------------------------
    def _screen(self, pts: np.ndarray) -> np.ndarray:
        x2, y2, _ = self.proj3d.proj_transform(pts[:, 0], pts[:, 1], pts[:, 2], self.ax.get_proj())
        return self.ax.transData.transform(np.c_[x2, y2])

    def _camera(self) -> np.ndarray:
        e, a = math.radians(self.ax.elev), math.radians(self.ax.azim)
        return np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])

    def pick(self, x: float, y: float):
        """(state index, 'pax'|'fb') of the front-most point within PICK_PX of (x, y) in display pixels."""
        cam = self._camera()
        best = None
        for kind, pts in (("pax", self.P), ("fb", self.F)):
            sc = self._screen(pts)
            d = np.hypot(sc[:, 0] - x, sc[:, 1] - y)
            depth = pts @ cam
            for i in np.where(d <= PICK_PX)[0]:
                key = (depth[i] < 0, d[i])           # front-facing first, then the nearest on screen
                if best is None or key < best[0]:
                    best = (key, int(i), kind)
        return None if best is None else (best[1], best[2])

    # ---- display -----------------------------------------------------------------------------------------
    def select(self, idx, kind="pax"):
        """Select state `idx` programmatically (also used by --select / arrow keys)."""
        self._show(None if idx is None else (idx, kind))

    def _show(self, sel):
        self.sel = sel
        if sel is None:
            for h in (self.h_line, self.h_pax, self.h_fb):
                h.set_data_3d([], [], [])
            self.txt.set_text(
                "Hover over a point to compare it with its partner.   Left-drag rotates, f freezes the selection,\n"
                "arrow keys step through states.\n\n"
                "   blue circle  = PAX1000 vector        red diamond = fiberbench vector (closest of its two candidates)\n"
                "   t = trace mode: path from step 1 to the last step, pale -> dark (square = start, star = end)\n"
                "   n = step numbers on/off in trace mode\n\n"
                f"   {self.summary}")
            self.fig.canvas.draw_idle()
            return
        i, kind = sel
        s = self.S[i]
        p, f = self.P[i], self.F[i]
        self.h_pax.set_data_3d([p[0]], [p[1]], [p[2]])
        self.h_fb.set_data_3d([f[0]], [f[1]], [f[2]])
        self.h_line.set_data_3d([p[0], f[0]], [p[1], f[1]], [p[2], f[2]])
        pa, pe = s["pax_az_el"]
        fa, fe = s["fb_az_el"]
        hov = "PAX point" if kind == "pax" else "fiberbench point"
        pad = " ".join(f"{x:6.1f}" for x in s["paddles"]) if all(np.isfinite(s["paddles"])) else "n/a"
        da = ((fa - pa + 90.0) % 180.0) - 90.0
        def row(name, v, a, e, tail=""):
            return f"  {name:<13}{v[0]:+9.4f}{v[1]:+10.4f}{v[2]:+10.4f}{a:+13.3f} deg{e:+13.3f} deg{tail}"
        lines = [
            f"State {s['state']}   hovering over the {hov}   paddles {pad}   PAX DOP {s['dop']:.3f}   "
            f"PAX power {s['power']:.2f} dBm",
            "",
            f"  {'':<13}{'S1':>9}{'S2':>10}{'S3':>10}{'azimuth':>17}{'ellipticity':>17}",
            row("PAX1000", s["pax"], pa, pe),
            row("Fiberbench", s["fb"], fa, fe, f"   (candidate {s['side'] or '?'})"),
            row("Difference", s["fb"] - s["pax"], da, fe - pe, "   (fiberbench - PAX)"),
            "",
            f"  Angle between the vectors {s['angle']:.3f} deg      arc length on the unit sphere {s['arc']:.5f}",
        ]
        if self.frozen:
            lines.append("  [selection frozen: press f to release]")
        self.txt.set_text("\n".join(lines))
        self.fig.canvas.draw_idle()

    # ---- events ------------------------------------------------------------------------------------------
    def _on_move(self, ev):
        if self.frozen or ev.inaxes is not self.ax or ev.button is not None:     # button: dragging = rotating
            if not self.frozen and ev.inaxes is not self.ax and self.sel is not None and ev.button is None:
                self._show(None)
            return
        sel = self.pick(ev.x, ev.y)
        if sel != self.sel:
            self._show(sel)

    def _on_key(self, ev):
        k = (ev.key or "").lower()
        if k == "f":
            self.frozen = not self.frozen
            self._show(self.sel)
        elif k == "t":
            self.set_trace(not self.trace_on)
        elif k == "n":
            self.labels_on = not self.labels_on
            self.set_trace(self.trace_on)
        elif k in ("right", "left") and self.S:
            cur = self.sel[0] if self.sel else -1
            nxt = (cur + (1 if k == "right" else -1)) % len(self.S)
            self.frozen = True
            self._show((nxt, "pax"))
        elif k == "q":
            self.plt.close(self.fig)


def newest_csv() -> Path | None:
    for pat in ("*_compare_with_arc.csv", "*_compare.csv"):
        c = sorted(RUNS.glob(pat), key=lambda p: p.stat().st_mtime)
        if c:
            return c[-1]
    return None


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Interactive Poincare sphere of a pax_match_verify run")
    ap.add_argument("csv", nargs="?", default=None, help="verify_*_compare_with_arc.csv (default: newest in 'verify runs')")
    ap.add_argument("--save", default=None, metavar="PNG", help="write a picture and exit (no window)")
    ap.add_argument("--select", type=int, default=None, metavar="STATE", help="state number to highlight (with --save)")
    ap.add_argument("--trace", action="store_true", help="start with the step 1 -> last step trace switched on (key t toggles)")
    ap.add_argument("--elev", type=float, default=22.0)
    ap.add_argument("--azim", type=float, default=35.0)
    a = ap.parse_args(argv)

    path = Path(a.csv) if a.csv else newest_csv()
    if path is None:
        try:
            import tkinter
            from tkinter import filedialog
            r = tkinter.Tk(); r.withdraw()
            f = filedialog.askopenfilename(title="Choose a verify *_compare_with_arc.csv", initialdir=str(RUNS),
                                           filetypes=[("CSV", "*.csv")])
            path = Path(f) if f else None
        except Exception:
            path = None
    if path is None or not path.exists():
        print("no CSV given and none found in 'verify runs'.")
        return 2

    if a.save:
        import matplotlib
        matplotlib.use("Agg")
    try:
        import matplotlib.pyplot as plt                                  # noqa: F401
    except ImportError:
        print("matplotlib is not installed:  pip install matplotlib")
        return 2

    states = load(path)
    v = Viewer(states, path.name, interactive=not a.save)
    v.ax.view_init(elev=a.elev, azim=a.azim)
    if a.trace:
        v.set_trace(True)
    v.fig.suptitle(f"{path.name}", fontsize=9, y=0.995, color="0.35")
    if a.save:
        if a.select is not None:
            idx = [s["state"] for s in states].index(a.select) if a.select in [s["state"] for s in states] else 0
            v.select(idx)
        v.fig.canvas.draw()
        v.fig.savefig(a.save, dpi=110)
        print("saved", a.save)
        return 0
    print(f"{len(states)} states from {path.name}.  Hover over a point; left-drag rotates; f freezes; q quits.")
    import matplotlib.pyplot as plt
    plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())
