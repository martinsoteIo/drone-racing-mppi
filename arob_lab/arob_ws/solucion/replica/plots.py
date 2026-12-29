"""Figures of the replica, drawn like those of the paper so that they can be compared side by side."""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                                 # noqa: E402
from matplotlib.collections import LineCollection               # noqa: E402

from .circuits import HALF, circuit                             # noqa: E402
from .quadrotor import PAPER, g                                 # noqa: E402
from .time_optimal import load                                  # noqa: E402

NAMES = {'circle': 'Circle', 'figure8': 'Figure-8', 'split_s': 'Split-S'}


def fig3(flights, path):
    """Gate progress column of Fig. 3: top view, colour = speed (m/s), dashed = minimum-time reference, bars = gates.
    flights is a list of (metrics, table), the table with the columns t, x, y, z, speed, thrust."""
    fig, axes = plt.subplots(1, len(flights), figsize=(5.6 * len(flights), 4.9), squeeze=False)
    for ax, (r, F) in zip(axes[0], flights):
        _, W, _ = circuit(r['track'])
        ref = load(r['track'])
        ax.plot(ref[:, 2], ref[:, 1], 'k--', lw=1.4, zorder=1)
        P = np.stack([F[:, 2], F[:, 1]], axis=1)                # Y to the right and X upwards, as in the paper
        lines = LineCollection(np.stack([P[:-1], P[1:]], axis=1), cmap='cool', lw=2.6, zorder=2, capstyle='round')
        lines.set_array(F[1:, 4])
        lines.set_clim(0, F[:, 4].max())
        ax.add_collection(lines)
        for x, y, _, yaw in W:
            side = HALF * np.array([-np.sin(yaw), np.cos(yaw)])
            ax.plot([y - side[1], y + side[1]], [x - side[0], x + side[0]], 'k', lw=5, solid_capstyle='round', zorder=3)
        ax.set_aspect('equal')
        ax.autoscale()
        ax.margins(0.06)
        ax.set_xlabel('Y [m]')
        ax.set_ylabel('X [m]')
        ax.grid(ls=':', lw=0.6)
        ax.set_title(f"{NAMES[r['track']]}: {r['time']:.2f} s")
        fig.colorbar(lines, ax=ax, fraction=0.04, pad=0.02, label='speed [m/s]')
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def thrust(flights, path):
    """Total thrust along the flight, as in Fig. 4, with its limit and the weight."""
    fig, axes = plt.subplots(len(flights), 1, figsize=(8, 2.0 * len(flights) + 0.6), squeeze=False, sharey=True)
    for ax, (r, F) in zip(axes[:, 0], flights):
        ax.plot(F[:, 0], F[:, 5], color='#2563c9', lw=1.6)
        for y, ls, name in ((4 * PAPER.T_max, '--', 'limit'), (PAPER.m * g, ':', 'weight')):
            ax.axhline(y, color='k', lw=1, ls=ls)
            ax.text(F[-1, 0] * 1.01, y, name, va='center')
        ax.set_xlim(0, F[-1, 0])
        ax.set_ylim(0, 44)
        ax.set_ylabel('thrust [N]')
        ax.set_title(NAMES[r['track']], loc='left', fontsize=11)
    axes[-1, 0].set_xlabel('time [s]')
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)
