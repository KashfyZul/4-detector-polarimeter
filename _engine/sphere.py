"""Live Poincare sphere + s1-s3 polar plot.

Because s2 is unmeasurable, each shot is drawn as a GREAT-CIRCLE ARC on the
sphere SURFACE -- the radial projection of the chord (s1, y, s3), y free.

    e_hat   = (s1, 0, s3) / rho          rho = sqrt(s1^2 + s3^2)
    s(a)    = cos(a) * e_hat + sin(a) * y_hat
    a       in [-arccos(rho), +arccos(rho)]

Arc endpoints are exactly (s1, +/- y_max, s3): the two DOP = 1 candidates.
The arc midpoint is the s2 = 0 direction.

Degrades gracefully: if numpy/matplotlib are missing, AVAILABLE is False
and SpherePlot becomes a no-op.
"""

import math

import config

try:
    import numpy as np
    import matplotlib.pyplot as plt
    AVAILABLE = True
except ImportError:
    AVAILABLE = False

_LANDMARKS = [((1, 0, 0), "H"), ((-1, 0, 0), "V"),
              ((0, 1, 0), "45"), ((0, -1, 0), "135"),
              ((0, 0, 1), "R"), ((0, 0, -1), "L")]

_Y_HAT = (0.0, 1.0, 0.0)


def arc_points(s1: float, s3: float, n: int = None):
    """Great-circle arc of all SOP directions consistent with (s1, s3).

    Returns (x, y, z) arrays on the unit sphere, or None if s1 = s3 = 0
    (degenerate: the only DOP=1 solutions are the two poles at s2 = +/-1).
    """
    n = n or config.PLOT_ARC_POINTS
    rho = math.hypot(s1, s3)
    if rho < 1e-9:
        return None
    e = np.array([s1, 0.0, s3]) / rho
    y = np.array(_Y_HAT)
    a_max = math.acos(max(-1.0, min(1.0, rho)))
    a = np.linspace(-a_max, a_max, n)
    pts = np.cos(a)[:, None] * e[None, :] + np.sin(a)[:, None] * y[None, :]
    return pts[:, 0], pts[:, 1], pts[:, 2]


class SpherePlot:
    """Accumulates every shot of the session.

    Dynamic artists are tracked in self._dynamic and removed by reference,
    so the static frame is never disturbed.
    """

    def __init__(self):
        self.ok = AVAILABLE
        if not self.ok:
            return
        plt.ion()
        self.fig = plt.figure(figsize=config.PLOT_FIGSIZE)
        self.ax3 = self.fig.add_subplot(121, projection="3d")
        self.ax2 = self.fig.add_subplot(122, projection="polar")
        self.history = []        # list of (s1, s3)
        self._dynamic = []
        self._draw_sphere_frame()
        self._draw_polar_frame()
        self.fig.tight_layout()

    # ---- static frames ---------------------------------------------------
    def _draw_sphere_frame(self):
        ax = self.ax3
        u = np.linspace(0, 2 * np.pi, 70)
        v = np.linspace(0, np.pi, 35)
        ax.plot_surface(np.outer(np.cos(u), np.sin(v)),
                        np.outer(np.sin(u), np.sin(v)),
                        np.outer(np.ones_like(u), np.cos(v)),
                        color="steelblue", alpha=0.10,
                        linewidth=0, antialiased=True, zorder=0)
        t, z0 = np.linspace(0, 2 * np.pi, 200), np.zeros(200)
        ax.plot(np.cos(t), np.sin(t), z0, "k-",  lw=1.0, alpha=0.45)
        ax.plot(np.cos(t), z0, np.sin(t), "k--", lw=0.6, alpha=0.25)
        ax.plot(z0, np.cos(t), np.sin(t), "k--", lw=0.6, alpha=0.25)
        for vec, lbl in _LANDMARKS:
            ax.plot([0, vec[0]], [0, vec[1]], [0, vec[2]],
                    color="gray", lw=0.8, alpha=0.55)
            ax.text(1.18 * vec[0], 1.18 * vec[1], 1.18 * vec[2], lbl,
                    fontsize=11, weight="bold", ha="center")
        ax.set_xlabel("$s_1$  (H/V)")
        ax.set_ylabel("$s_2$  (45/135)")
        ax.set_zlabel("$s_3$  (R/L)")
        ax.set_box_aspect([1, 1, 1])
        ax.set_xlim(-1.2, 1.2); ax.set_ylim(-1.2, 1.2); ax.set_zlim(-1.2, 1.2)
        ax.view_init(*config.PLOT_ELEV_AZIM)
        ax.set_title("Poincare sphere\nred arc = all SOPs consistent with "
                     "(s1, s3)", fontsize=10)

    def _draw_polar_frame(self):
        ax = self.ax2
        ax.set_ylim(0, 1.0)
        ax.set_xticks(np.deg2rad([0, 90, 180, 270]))
        ax.set_xticklabels(["H", "R", "V", "L"], fontsize=11, weight="bold")
        ax.set_rlabel_position(45)
        ax.grid(alpha=0.3)
        ax.set_title("$s_1$–$s_3$ plane (what you actually measure)\n"
                     "radius = DOP lower bound", fontsize=10)

    # ---- per measurement -------------------------------------------------
    def add(self, r: dict) -> None:
        if not self.ok:
            return
        s1, s3, y, rho = r["s1"], r["s3"], r["y_max"], r["rho"]
        self.history.append((s1, s3))
        self._clear_dynamic()

        # --- 1. the surface locus: great-circle arc -----------------------
        arc = arc_points(s1, s3)
        if arc is not None:
            ax_, ay_, az_ = arc
            self._keep(self.ax3.plot(ax_, ay_, az_, color="crimson",
                                     lw=3.0, alpha=0.95, zorder=7)[0])
        else:
            # s1 = s3 = 0 : only the two s2 poles survive
            self._keep(self.ax3.scatter([0, 0], [-1, 1], [0, 0], s=70,
                                        c="crimson", edgecolor="k",
                                        depthshade=False, zorder=7))

        # --- 2. DOP = 1 endpoints -----------------------------------------
        self._keep(self.ax3.scatter([s1, s1], [-y, y], [s3, s3], s=70,
                                    c="crimson", edgecolor="k",
                                    depthshade=False, zorder=8))

        # --- 3. s2 = 0 direction, on the surface --------------------------
        if rho > 1e-9:
            self._keep(self.ax3.scatter([s1 / rho], [0.0], [s3 / rho], s=55,
                                        marker="x", c="darkgreen", zorder=8))

        # --- 4. interior chord: states with DOP < 1 -----------------------
        if config.PLOT_SHOW_CHORD:
            self._keep(self.ax3.plot([s1, s1], [-y, y], [s3, s3],
                                     color="crimson", lw=1.2, ls="--",
                                     alpha=0.45, zorder=5)[0])
            self._keep(self.ax3.scatter([s1], [0], [s3], s=30, marker="o",
                                        c="crimson", alpha=0.5,
                                        depthshade=False, zorder=5))

        # --- 5. history ----------------------------------------------------
        if config.PLOT_HISTORY and len(self.history) > 1:
            if config.PLOT_HISTORY_ARCS:
                for h1, h3 in self.history[:-1]:
                    past = arc_points(h1, h3, n=60)
                    if past is not None:
                        self._keep(self.ax3.plot(*past, color="gray", lw=0.8,
                                                 alpha=0.30, zorder=3)[0])
            hx, hy, hz = [], [], []
            for h1, h3 in self.history[:-1]:
                hr = math.hypot(h1, h3)
                if hr > 1e-9:
                    hx.append(h1 / hr); hy.append(0.0); hz.append(h3 / hr)
            if hx:
                self._keep(self.ax3.plot(hx, hy, hz, "o-", ms=3, lw=0.8,
                                         color="gray", alpha=0.45,
                                         zorder=4)[0])

        # --- 6. 2D polar: session trajectory ------------------------------
        th = [math.atan2(b, a) for a, b in self.history]
        rr = [math.hypot(a, b) for a, b in self.history]
        if config.PLOT_HISTORY and len(th) > 1:
            self._keep(self.ax2.plot(th, rr, "o-", ms=4, lw=0.9,
                                     color="gray", alpha=0.55)[0])
        self._keep(self.ax2.plot(th[-1], rr[-1], "o", ms=11, color="crimson",
                                 markeredgecolor="k", zorder=5)[0])

        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()
        plt.pause(0.001)

    def _keep(self, artist):
        self._dynamic.append(artist)

    def _clear_dynamic(self):
        for artist in self._dynamic:
            try:
                artist.remove()
            except (ValueError, NotImplementedError):
                pass
        self._dynamic.clear()

    def finish(self):
        """Block on the final figure so it stays open after quitting."""
        if not self.ok:
            return
        plt.ioff()
        try:
            plt.show()
        except Exception:
            pass
