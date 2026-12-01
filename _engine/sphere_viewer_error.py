#!/usr/bin/env python3
"""
sphere_viewer_error.py -- Poincare sphere with only the PAX points, coloured by how far the fiberbench is off.

Every state of a pax_match_verify run is one point (the PAX1000 Stokes vector on the unit sphere).  The colour is the
angle between that PAX vector and the closest of the two fiberbench candidate vectors:
    BLUE   smallest angle in the run (best agreement)
    RED    largest angle in the run (worst agreement)
with a colour bar giving the scale in degrees.

    drag with the left mouse button        rotate the sphere (like main.py's sphere)
    mouse wheel / right-drag               zoom
    hover over a point                     rings the point and prints S1, S2, S3, azimuth and ellipticity of the PAX
                                           AND of the fiberbench vector, their difference and the angle, below the sphere
    f                                      freeze / unfreeze the current selection (to rotate while reading)
    left / right arrow                     previous / next state
    t                                      TRACE MODE on/off: the path of the PAX points in step order (step 1 -> last
                                           step) along great-circle arcs, light grey -> black; square = first state,
                                           star = last state
    n                                      step numbers next to the points (trace mode) on/off
    q                                      quit

USAGE
    python sphere_viewer_error.py                              newest  verify runs\\*_compare_with_arc.csv
    python sphere_viewer_error.py path\\to\\verify_..._compare_with_arc.csv
    python sphere_viewer_error.py file.csv --cmap coolwarm     another colour map (default: jet-like blue->red)
    python sphere_viewer_error.py file.csv --vmin 0 --vmax 5   fix the colour scale (deg), e.g. to compare two runs
    python sphere_viewer_error.py file.csv --trace             start with the step 1 -> last step trace on
    python sphere_viewer_error.py file.csv --save err.png --select 12     static picture (no window)

Uses the loader of sphere_viewer.py (same folder), so it reads the same CSV.  Needs numpy and matplotlib.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

import sphere_viewer as sv

HILITE = "#ffc400"             # gold ring on the selected point
PICK_PX = 14                   # hover radius, pixels


class ErrorViewer:
    def __init__(self, states: list, title: str, cmap: str = "jet", vmin=None, vmax=None, interactive: bool = True):
        import matplotlib.pyplot as plt
        from matplotlib import cm, colors
        from mpl_toolkits.mplot3d import proj3d
        self.plt, self.proj3d = plt, proj3d
        self.S = states
        self.P = np.array([s["pax_u"] for s in states])
        self.ang = np.array([s["angle"] for s in states])
        self.sel = None
        self.frozen = False

        lo = float(self.ang.min()) if vmin is None else vmin
        hi = float(self.ang.max()) if vmax is None else vmax
        if hi <= lo:
            hi = lo + 1e-6
        self.norm = colors.Normalize(vmin=lo, vmax=hi)
        self.cmap = plt.get_cmap(cmap)

        self.fig = plt.figure(figsize=(11.0, 9.4))
        try:
            self.fig.canvas.manager.set_window_title("Poincare sphere: PAX points coloured by fiberbench error")
        except Exception:
            pass
        self.ax = self.fig.add_axes([0.02, 0.27, 0.88, 0.71], projection="3d")
        self._frame()
        ax = self.ax
        try:
            ax.computed_zorder = False
        except Exception:
            pass
        self.sc = ax.scatter(*self.P.T, s=110, c=self.ang, cmap=self.cmap, norm=self.norm, edgecolors="k",
                             linewidths=0.6, depthshade=False, zorder=6)
        cax = self.fig.add_axes([0.915, 0.32, 0.018, 0.58])
        cb = self.fig.colorbar(cm.ScalarMappable(norm=self.norm, cmap=self.cmap), cax=cax)
        cb.set_label("angle PAX <-> closest fiberbench vector (deg)", fontsize=10)

        self.h_pax, = ax.plot([], [], [], "o", ms=21, mfc="none", mec=HILITE, mew=3.0, zorder=10)
        self._build_trace()

        self.ax_txt = self.fig.add_axes([0.03, 0.02, 0.94, 0.23])
        self.ax_txt.axis("off")
        self.txt = self.ax_txt.text(0.0, 1.0, "", va="top", ha="left", family="monospace", fontsize=10.2,
                                    transform=self.ax_txt.transAxes)
        a = self.ang
        self.summary = (f"{len(states)} states   angle PAX <-> closest fiberbench vector:  min {a.min():.2f} deg,  "
                        f"median {np.median(a):.2f} deg,  95 % {np.percentile(a, 95):.2f} deg,  max {a.max():.2f} deg")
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
        for vec, lbl in sv._LANDMARKS:
            ax.plot([0, vec[0]], [0, vec[1]], [0, vec[2]], color="gray", lw=0.8, alpha=0.55)
            ax.text(1.18 * vec[0], 1.18 * vec[1], 1.18 * vec[2], lbl, fontsize=11, weight="bold", ha="center")
        ax.set_xlabel("$s_1$  (H/V)")
        ax.set_ylabel("$s_2$  (45/135)")
        ax.set_zlabel("$s_3$  (R/L)")
        ax.set_box_aspect([1, 1, 1])
        ax.set_xlim(-1.2, 1.2); ax.set_ylim(-1.2, 1.2); ax.set_zlim(-1.2, 1.2)
        ax.view_init(elev=22, azim=35)

    # ---- trace mode ----------------------------------------------------------------------------------------
    def _build_trace(self):
        """Path of the PAX points in step order (step 1 -> last step) as great-circle arcs on the sphere.  The path is
        grey, pale at the start and dark at the end, so it does not compete with the blue -> red error colours."""
        from mpl_toolkits.mplot3d.art3d import Line3DCollection
        ax, n = self.ax, len(self.S)
        self.trace_artists, self.trace_labels = [], []
        self.trace_on, self.labels_on = False, True
        if n < 2:
            return
        segs, cols = [], []
        for k in range(n - 1):
            arc = sv.Viewer._slerp(self.P[k], self.P[k + 1])
            g = 0.80 - 0.80 * k / max(1, n - 2)                    # step 1 -> last : light grey -> black
            for a, b in zip(arc[:-1], arc[1:]):
                segs.append([a, b])
                cols.append((g, g, g, 0.95))
        lc = Line3DCollection(segs, colors=cols, linewidths=2.4, zorder=5)
        lc.set_visible(False)
        ax.add_collection3d(lc)
        self.trace_artists.append(lc)
        st, = ax.plot([self.P[0][0]], [self.P[0][1]], [self.P[0][2]], "s", ms=15, mfc="none", mec="k", mew=2.4, zorder=8)
        en, = ax.plot([self.P[-1][0]], [self.P[-1][1]], [self.P[-1][2]], "*", ms=17, mfc="none", mec="k", mew=1.6, zorder=8)
        for a in (st, en):
            a.set_visible(False)
            self.trace_artists.append(a)
        for k, p in enumerate(self.P):
            t = ax.text(p[0] * 1.09, p[1] * 1.09, p[2] * 1.09, str(self.S[k]["state"]), fontsize=7, color="0.15",
                        ha="center", va="center", zorder=11)
            t.set_visible(False)
            self.trace_labels.append(t)

    def set_trace(self, on: bool):
        """Show / hide the step-by-step trace of the PAX points (step 1 -> last step)."""
        if not self.trace_artists:
            return
        self.trace_on = bool(on)
        for a in self.trace_artists:
            a.set_visible(self.trace_on)
        for t in self.trace_labels:
            t.set_visible(self.trace_on and self.labels_on)
        self._show(self.sel)

    # ---- picking -----------------------------------------------------------------------------------------
    def _screen(self, pts):
        x2, y2, _ = self.proj3d.proj_transform(pts[:, 0], pts[:, 1], pts[:, 2], self.ax.get_proj())
        return self.ax.transData.transform(np.c_[x2, y2])

    def _camera(self):
        e, a = math.radians(self.ax.elev), math.radians(self.ax.azim)
        return np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])

    def pick(self, x, y):
        """Index of the front-most point within PICK_PX of (x, y) in display pixels, or None."""
        sc = self._screen(self.P)
        d = np.hypot(sc[:, 0] - x, sc[:, 1] - y)
        depth = self.P @ self._camera()
        best = None
        for i in np.where(d <= PICK_PX)[0]:
            key = (depth[i] < 0, d[i])               # front-facing first, then the nearest on screen
            if best is None or key < best[0]:
                best = (key, int(i))
        return None if best is None else best[1]

    # ---- display -----------------------------------------------------------------------------------------
    def select(self, idx):
        self._show(idx)

    def _show(self, i):
        self.sel = i
        if i is None:
            self.h_pax.set_data_3d([], [], [])
            self.txt.set_text(
                "Hover over a point to read its values.   Left-drag rotates, f freezes the selection,\n"
                "arrow keys step through states.\n\n"
                "   each point = PAX1000 vector;  colour = angle to the closest fiberbench vector "
                "(blue = smallest, red = largest)\n"
                "   t = trace mode: PAX path from step 1 to the last step, light grey -> black (square = start, "
                "star = end);  n = step numbers on/off\n\n"
                f"   {self.summary}")
            self.fig.canvas.draw_idle()
            return
        s = self.S[i]
        p = self.P[i]
        self.h_pax.set_data_3d([p[0]], [p[1]], [p[2]])
        pa, pe = s["pax_az_el"]
        fa, fe = s["fb_az_el"]
        pad = " ".join(f"{x:6.1f}" for x in s["paddles"]) if all(np.isfinite(s["paddles"])) else "n/a"
        da = ((fa - pa + 90.0) % 180.0) - 90.0

        def row(name, v, a, e, tail=""):
            return f"  {name:<13}{v[0]:+9.4f}{v[1]:+10.4f}{v[2]:+10.4f}{a:+13.3f} deg{e:+13.3f} deg{tail}"
        rank = int((self.ang < s["angle"]).sum()) + 1
        lines = [
            f"State {s['state']}   paddles {pad}   PAX DOP {s['dop']:.3f}   PAX power {s['power']:.2f} dBm",
            "",
            f"  {'':<13}{'S1':>9}{'S2':>10}{'S3':>10}{'azimuth':>17}{'ellipticity':>17}",
            row("PAX1000", s["pax"], pa, pe),
            row("Fiberbench", s["fb"], fa, fe, f"   (candidate {s['side'] or '?'})"),
            row("Difference", s["fb"] - s["pax"], da, fe - pe, "   (fiberbench - PAX)"),
            "",
            f"  Angle between the vectors {s['angle']:.3f} deg      arc length on the unit sphere {s['arc']:.5f}"
            f"      rank {rank} of {len(self.S)} (1 = smallest angle)",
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
            cur = self.sel if self.sel is not None else -1
            self.frozen = True
            self._show((cur + (1 if k == "right" else -1)) % len(self.S))
        elif k == "q":
            self.plt.close(self.fig)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Poincare sphere of the PAX points coloured by the fiberbench error")
    ap.add_argument("csv", nargs="?", default=None, help="verify_*_compare_with_arc.csv (default: newest in 'verify runs')")
    ap.add_argument("--cmap", default="jet", help="matplotlib colour map, low = blue ... high = red (default jet)")
    ap.add_argument("--vmin", type=float, default=None, help="angle (deg) at the blue end (default: smallest in the run)")
    ap.add_argument("--vmax", type=float, default=None, help="angle (deg) at the red end (default: largest in the run)")
    ap.add_argument("--save", default=None, metavar="PNG", help="write a picture and exit (no window)")
    ap.add_argument("--select", type=int, default=None, metavar="STATE", help="state number to highlight (with --save)")
    ap.add_argument("--trace", action="store_true", help="start with the step 1 -> last step trace switched on (key t toggles)")
    ap.add_argument("--elev", type=float, default=22.0)
    ap.add_argument("--azim", type=float, default=35.0)
    a = ap.parse_args(argv)

    path = Path(a.csv) if a.csv else sv.newest_csv()
    if path is None:
        try:
            import tkinter
            from tkinter import filedialog
            r = tkinter.Tk(); r.withdraw()
            f = filedialog.askopenfilename(title="Choose a verify *_compare_with_arc.csv", initialdir=str(sv.RUNS),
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
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib is not installed:  pip install matplotlib")
        return 2

    states = sv.load(path)
    v = ErrorViewer(states, path.name, cmap=a.cmap, vmin=a.vmin, vmax=a.vmax, interactive=not a.save)
    v.ax.view_init(elev=a.elev, azim=a.azim)
    if a.trace:
        v.set_trace(True)
    v.fig.suptitle(path.name, fontsize=9, y=0.995, color="0.35")
    if a.save:
        if a.select is not None:
            nums = [s["state"] for s in states]
            v.select(nums.index(a.select) if a.select in nums else 0)
        v.fig.canvas.draw()
        v.fig.savefig(a.save, dpi=110)
        print("saved", a.save)
        return 0
    print(f"{len(states)} states from {path.name}.  Hover over a point; left-drag rotates; f freezes; q quits.")
    plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())
