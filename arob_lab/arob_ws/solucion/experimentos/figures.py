"""Draws the figures of the experiments."""
import os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                                     # noqa: E402
import numpy as np                                                  # noqa: E402

from comparacion.reference import Reference                         # noqa: E402
from lab.gates import HALF, START, read_gates                       # noqa: E402
from .results import values                                         # noqa: E402

# Each controller has the same colour in all the figures
BLUE, ORANGE, GREEN, YELLOW = '#257de0', '#f47230', '#00b894', '#f2a600'
BLACK, GREY, LIGHT = '#191919', '#666666', '#c2c2c2'
COLORS = {'progress': BLUE, 'tracking': ORANGE, 'contour': GREEN}
NAMES = {'progress': 'Gate progress', 'tracking': 'Tracking', 'contour': 'Contouring'}
DASHED = (0, (6, 4))

plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.edgecolor': LIGHT,
                     'axes.labelcolor': GREY, 'xtick.color': GREY, 'ytick.color': GREY, 'axes.titlelocation': 'left',
                     'axes.titlesize': 11, 'legend.frameon': False, 'savefig.dpi': 180, 'savefig.bbox': 'tight'})


def races_of(flown, experiment, name):
    """The races of the configuration with that name."""
    for config, races in flown.get(experiment, []):
        if config['name'] == name:
            return races
    return []


# ------------------------------------------------------------------------------------------------ races from above
def draw_gate(ax, gate, color):
    """The gate, with a small arrow in the direction in which it is crossed."""
    x, y, _, yaw = gate
    side = HALF * np.array([-np.sin(yaw), np.cos(yaw)])
    ax.plot([x - side[0], x + side[0]], [y - side[1], y + side[1]], color=color, lw=4, solid_capstyle='butt', zorder=4)
    ax.annotate('', (x + 0.6 * np.cos(yaw), y + 0.6 * np.sin(yaw)), (x, y), zorder=4,
                arrowprops={'arrowstyle': '-|>', 'color': color, 'lw': 1.2, 'shrinkA': 0, 'shrinkB': 0})


def write_number(ax, gate, text):
    """The number of the gate, next to its upper end."""
    x, y, _, yaw = gate
    side = HALF * np.array([-np.sin(yaw), np.cos(yaw)])
    if side[1] < 0 or (side[1] == 0 and side[0] < 0):
        side = -side
    ax.annotate(text, (x + side[0], y + side[1]), xytext=(5, 3), textcoords='offset points', color=BLACK, zorder=5)


def draw_race(ax, race, cost):
    """The path of a race, with a cross where it missed a gate."""
    log = race['log']
    label = NAMES[cost] if race['complete'] else NAMES[cost] + ' (misses a gate)'
    ax.plot(log['x'], log['y'], color=COLORS[cost], lw=1.8, label=label, zorder=3)
    for _, t, _ in race['misses']:
        row = np.argmin(np.abs(log['t'] - t))
        ax.plot(log['x'][row], log['y'][row], 'X', color=COLORS[cost], ms=10, mec='white', zorder=6)


def draw_circuit(ax, circuit, moved=None):
    """The gates, the take-off point and the reference trajectory. moved = (gate, by) also draws that gate where it goes."""
    gates = read_gates(circuit)
    path = Reference(gates).path
    ax.plot(path[:, 0], path[:, 1], color=GREY, lw=1.2, ls=DASHED, label='Reference (minimum snap)', zorder=2)
    if moved is not None:
        number, by = moved
        x, y, z, yaw = gates[number - 1]
        draw_gate(ax, [x, y, z, yaw], LIGHT)
        ax.annotate('before', (x, y - HALF), xytext=(-6, -4), textcoords='offset points', color=GREY, ha='right')
        gates[number - 1] = [x + by[0], y + by[1], z + by[2], yaw]
    numbers = {}                                                    # gates 2 and 3 of gates_2.txt are one above the other
    for i, gate in enumerate(gates):
        draw_gate(ax, gate, BLACK)
        numbers.setdefault((gate[0], gate[1]), []).append(i)
    for same_place in numbers.values():
        write_number(ax, gates[same_place[0]], ', '.join(str(i + 1) for i in same_place))
    ax.plot(START[0], START[1], 'o', color=BLACK, ms=7, mec='white', zorder=6)
    ax.annotate('start/finish', START[:2], xytext=(12, 8), textcoords='offset points', color=GREY)
    ax.set_xlim(-1.6, 6.3)
    ax.set_ylim(-5.0, 5.2)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')


def paths(flown, folder):
    """E1: one race of each cost on each circuit."""
    fig, axes = plt.subplots(1, 2, figsize=(11, 5))
    for ax, circuit in zip(axes, ('gates', 'gates_2')):
        draw_circuit(ax, circuit + '.txt')
        for cost in COLORS:
            for race in races_of(flown, 'E1', f'{cost}_{circuit}')[:1]:
                draw_race(ax, race, cost)
        ax.set_title(circuit + '.txt, seen from above')
    axes[0].legend(loc='upper left', bbox_to_anchor=(0, -0.13), ncol=4)
    fig.savefig(os.path.join(folder, 'E1_paths.png'))
    plt.close(fig)


def moved_gate(flown, folder):
    """E6: one race of each cost when gate 2 moves."""
    fig, ax = plt.subplots(figsize=(6, 5.4))
    draw_circuit(ax, 'gates.txt', moved=(2, (0.0, 1.0, 0.0)))
    for cost in COLORS:
        for race in races_of(flown, 'E6', f'{cost}_moved')[:1]:
            draw_race(ax, race, cost)
    ax.set_title('Gate 2 moves 1 m after 1 s of race')
    ax.legend(loc='upper left', bbox_to_anchor=(0, -0.12), ncol=2)
    fig.savefig(os.path.join(folder, 'E6_moved_gate.png'))
    plt.close(fig)


# -------------------------------------------------------------------------------------------------- lap times
def bars(groups, title, path):
    """Lap times on both circuits, one bar per controller. groups is a list of (label, color, races on each circuit)."""
    fig, ax = plt.subplots(figsize=(7, 3.8))
    width = 0.8 / len(groups)
    for j, (label, color, both) in enumerate(groups):
        for i, races in enumerate(both):
            laps = values(races, 'lap_time')
            x = i + (j - (len(groups) - 1) / 2) * width
            if laps:
                mean = np.mean(laps)
                ax.bar(x, mean, width * 0.92, color=color, label=label if i == 0 else None)
                ax.plot([x, x], [min(laps), max(laps)], color=BLACK, lw=1.2)
                ax.annotate(f'{mean:.1f}', (x, max(laps)), xytext=(0, 3), textcoords='offset points', ha='center')
            elif races:
                ax.annotate('misses\na gate', (x, 0), xytext=(0, 4), textcoords='offset points', ha='center', color=GREY)
    ax.set_xlim(-0.5, 1.5)
    ax.set_xticks([0, 1])
    ax.set_xticklabels(['gates.txt', 'gates_2.txt'])
    ax.set_ylabel('lap time (s)')
    ax.set_ylim(0, ax.get_ylim()[1] * 1.1)
    ax.set_title(title)
    ax.legend(loc='upper left', bbox_to_anchor=(0, -0.1), ncol=3)
    fig.savefig(path)
    plt.close(fig)


def on_both(flown, experiment, name):
    return [races_of(flown, experiment, f'{name}_{circuit}') for circuit in ('gates', 'gates_2')]


def lap_times(flown, folder):
    """E1, E2 and E9."""
    bars([(NAMES[cost], COLORS[cost], on_both(flown, 'E1', cost)) for cost in COLORS],
         'The three costs of the paper', os.path.join(folder, 'E1_lap_times.png'))
    progress = on_both(flown, 'E1', 'progress')
    if 'E2' in flown:
        bars([('MPPI, gate progress', BLUE, progress), ('Lab 3, tuned', YELLOW, on_both(flown, 'E2', 'lab3_tuned')),
              ('Lab 3, 0.9 m/s', '#f7d48a', on_both(flown, 'E2', 'lab3_simple'))],
             'The MPPI against lab 3', os.path.join(folder, 'E2_lab3.png'))
    if 'E9' in flown:
        bars([('Eq. 2 with the velocity controller', BLUE, progress),
              ('First model, fitted to the logs', '#9cc4f2', on_both(flown, 'E9', 'fitted'))],
             'The model of the drone in the rollouts', os.path.join(folder, 'E9_models.png'))


# ------------------------------------------------------------------------------------------- one parameter at a time
def curve(ax, points, default=None):
    """Mean lap time, with its range, for each value of a parameter. points is a list of (value, races)."""
    points = [(value, races) for value, races in points if races]
    complete = [(value, values(races, 'lap_time')) for value, races in points if values(races, 'lap_time')]
    ax.plot([value for value, _ in complete], [np.mean(laps) for _, laps in complete], 'o-', color=BLUE, lw=1.8, ms=6)
    for value, laps in complete:
        ax.plot([value, value], [min(laps), max(laps)], color=BLUE, lw=1.2)
    for value, races in points:
        if not all(race['complete'] for race in races):
            text = f"{sum(race['complete'] for race in races)} of {len(races)}"
            ax.annotate(text, (value, 0.02), xycoords=('data', 'axes fraction'), ha='center', color=GREY, fontsize=8.5)
    if default is not None:
        ax.axvline(default, color=LIGHT, lw=1.2, ls=DASHED, zorder=0)


def samples(flown, folder):
    """E3: lap time and computing time for each number of samples."""
    M = [128, 256, 512, 1024, 2048]
    points = [(m, races_of(flown, 'E3', 'progress_gates' if m == 1024 else f'M{m}')) for m in M]
    points = [(m, races) for m, races in points if races]
    fig, (left, right) = plt.subplots(1, 2, figsize=(10, 3.5))
    curve(left, points)
    left.set_ylabel('lap time (s)')
    left.set_ylim(0, left.get_ylim()[1] * 1.15)
    left.set_title('Lap time')
    right.plot([m for m, _ in points], [np.mean(values(races, 'ms_median')) for _, races in points], 'o-', color=BLUE, lw=1.8)
    right.axhline(50, color=GREY, lw=1.2, ls=DASHED)
    right.annotate('one cycle of the control, 50 ms', (128, 50), xytext=(0, 4), textcoords='offset points', color=GREY)
    right.set_ylabel('one iteration of the MPPI (ms)')
    right.set_ylim(0, 58)
    right.set_title('Computing time')
    for ax in (left, right):
        ax.set_xscale('log', base=2)
        ax.set_xticks(M)
        ax.set_xticklabels(M)
        ax.set_xlabel('number of samples M')
    fig.savefig(os.path.join(folder, 'E3_samples.png'))
    plt.close(fig)


def parameters(flown, folder):
    """E4: lap time for each value of lambda, sigma and K."""
    default = races_of(flown, 'E4', 'progress_gates')
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.4), sharey=True)
    for ax, name, label, default_value, others in (
            (axes[0], 'lambda', 'temperature $\\lambda$', 0.5, (0.1, 0.25, 1.0, 2.0)),
            (axes[1], 'sigma', 'noise $\\sigma$ (m/s)', 1.2, (0.6, 0.9, 1.6, 2.4)),
            (axes[2], 'K', 'horizon $K$ (steps of 0.05 s)', 20, (10, 30, 40, 60))):
        points = [(value, races_of(flown, 'E4', f'{name}{value}')) for value in others] + [(default_value, default)]
        curve(ax, sorted(points, key=lambda point: point[0]), default_value)
        ax.set_xlabel(label)
    axes[0].set_ylabel('lap time (s)')
    axes[0].set_title('One parameter at a time (dashed line: default value)')
    fig.savefig(os.path.join(folder, 'E4_parameters.png'))
    plt.close(fig)


def aggressive(flown, folder):
    """E7: lap time against the worst crossing, for tracking and contouring."""
    fig, ax = plt.subplots(figsize=(6.4, 4))
    curves = {'tracking': [('tracking_gates', '$a_{max}$ = 1.5'), ('tracking_a2.0', '2.0'), ('tracking_a3.0', '3.0')],
              'contour': [('contour_mu32', '$\\mu$ = 32'), ('contour_gates', '64'), ('contour_mu128', '128')]}
    for cost, configurations in curves.items():
        points = [(races_of(flown, 'E7', name), label) for name, label in configurations]
        points = [(np.mean(values(races, 'lap_time')), max(values(races, 'error_max')), label)
                  for races, label in points if values(races, 'lap_time')]
        ax.plot([x for x, _, _ in points], [y for _, y, _ in points], 'o-', color=COLORS[cost], lw=1.8, ms=7, label=NAMES[cost])
        for x, y, label in points:
            ax.annotate(label, (x, y), xytext=(6, 5), textcoords='offset points')
    ax.axhline(HALF, color=GREY, lw=1.2, ls=DASHED)
    ax.annotate('frame of the gate', (0.99, HALF), xycoords=('axes fraction', 'data'), xytext=(0, 4),
                textcoords='offset points', ha='right', color=GREY)
    ax.set_ylim(0, 0.9)
    ax.set_xlabel('lap time (s)')
    ax.set_ylabel('worst distance to the centre of a gate (m)')
    ax.legend(loc='upper left', bbox_to_anchor=(0, -0.17), ncol=2)
    fig.savefig(os.path.join(folder, 'E7_aggressive.png'))
    plt.close(fig)


def draw_all(flown, folder):
    """The figures of the experiments that have been flown."""
    for needs, draw in (('E1', paths), ('E1', lap_times), ('E3', samples), ('E4', parameters), ('E6', moved_gate),
                        ('E7', aggressive)):
        if needs in flown:
            draw(flown, folder)
