"""The figures of the replica, drawn like those of the paper to compare them side by side. Each flight is a pair: its summary
and its table, with the columns t, x, y, z, speed, thrust and attitude."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                                     # noqa: E402
import numpy as np                                                  # noqa: E402

from .circuits import HALF, NAMES, circuit                          # noqa: E402
from .drone import PAPER                                            # noqa: E402
from .quadrotor import g                                            # noqa: E402
from .time_optimal import load                                      # noqa: E402


def fig3(flights, path):
    """The gate progress column of Fig. 3: each circuit from above, with the speed as the colour. The bars are the gates and
    the dashed line is the fastest trajectory possible."""
    fig, axes = plt.subplots(1, len(flights), figsize=(5.6 * len(flights), 4.9), squeeze=False)
    for ax, (summary, table) in zip(axes[0], flights):
        reference = load(summary['track'])
        ax.plot(reference[:, 2], reference[:, 1], 'k--', lw=1.4, zorder=1)
        x, y, speed = table[:, 1], table[:, 2], table[:, 4]
        colors = plt.get_cmap('cool')
        for k in range(len(table) - 1):                             # Y to the right and X upwards, as in the paper
            ax.plot(y[k:k + 2], x[k:k + 2], color=colors(speed[k] / speed.max()), lw=2.6, solid_capstyle='round', zorder=2)
        _, gates, _ = circuit(summary['track'])
        for gate_x, gate_y, _, yaw in gates:
            side_x, side_y = -HALF * np.sin(yaw), HALF * np.cos(yaw)
            ax.plot([gate_y - side_y, gate_y + side_y], [gate_x - side_x, gate_x + side_x], 'k', lw=5,
                    solid_capstyle='round', zorder=3)
        ax.set_aspect('equal')
        ax.set_xlabel('Y [m]')
        ax.set_ylabel('X [m]')
        ax.grid(ls=':', lw=0.6)
        ax.set_title(f"{NAMES[summary['track']]}: {summary['time']:.2f} s")
        scale = plt.cm.ScalarMappable(plt.Normalize(0, speed.max()), colors)
        fig.colorbar(scale, ax=ax, fraction=0.04, pad=0.02, label='speed [m/s]')
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def thrust(flights, path):
    """The total thrust during the flight, as in Fig. 4, with its limit and the weight of the drone."""
    fig, axes = plt.subplots(len(flights), 1, figsize=(8, 2.0 * len(flights) + 0.6), squeeze=False)
    for ax, (summary, table) in zip(axes[:, 0], flights):
        t, total = table[:, 0], table[:, 5]
        ax.plot(t, total, color='#2563c9', lw=1.6)
        for value, style, name in ((4 * PAPER.T_max, '--', 'limit'), (PAPER.m * g, ':', 'weight')):
            ax.axhline(value, color='k', lw=1, ls=style)
            ax.text(t[-1] * 1.01, value, name, va='center')
        ax.set_xlim(0, t[-1])
        ax.set_ylim(0, 44)
        ax.set_ylabel('thrust [N]')
        ax.set_title(NAMES[summary['track']], loc='left', fontsize=11)
    axes[-1, 0].set_xlabel('time [s]')
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)
