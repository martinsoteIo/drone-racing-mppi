#!/usr/bin/env python3
"""How well does each model of the drone predict what the drone did in Gazebo?

From many instants of the races saved in resultados/, each model predicts the next 1.5 s, the horizon of the MPPI in those
races, with the velocity commands that were really sent. The prediction is compared with the positions of the log. The models:

  command      the drone does exactly what it is told: velocity = command
  fitted       the first model, fitted to these logs (comparacion/fitted_model.py)
  controller   the model of the MPPI: Eq. (2) with the velocity controller of the drone inside (mppi_core/model.py)
  whole        the whole of Eq. (2), with the attitude, the four rotors and that controller (lab_drone.py)

  python3 check_model.py             writes the table and the figures in resultados/modelo/ (some minutes)
  python3 check_model.py --races     flies the same races again in sim_offline.py and compares the lap times with Gazebo
  python3 check_model.py results     the same with other races
"""
import argparse, csv, glob, json, os, re, sys
from multiprocessing import Pool
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_offline                                                  # noqa: E402
from comparacion.fitted_model import FittedModel                    # noqa: E402
from lab_drone import LabDrone                                      # noqa: E402
from mppi_core.gates import GATES, START                            # noqa: E402
from mppi_core.model import Model, acceleration, rotation           # noqa: E402

HORIZON, DELTA_T, DELAY = 1.5, 0.05, 0.1            # s
AHEAD = np.arange(1, int(HORIZON / DELTA_T) + 1) * DELTA_T
MODELS = {'command': 'Velocity = command', 'fitted': 'First model, fitted to the logs',
          'controller': 'Eq. (2) + velocity controller, as the MPPI uses it', 'whole': 'Eq. (2) + velocity controller, whole'}


class Log:
    """One race in Gazebo: time, position, velocity and command, one row per control step."""
    def __init__(self, path):
        with open(path) as f:
            rows = list(csv.DictReader(f))
        cols = lambda *names: np.array([[float(r[c]) for c in names] for r in rows])
        self.t, self.p = cols('t')[:, 0], cols('x', 'y', 'z')
        self.v, self.u = cols('vx', 'vy', 'vz'), cols('ux', 'uy', 'uz')
        with open(path[:-4] + '.json') as f:
            self.info = json.load(f)
        self.name = os.path.basename(path)[:-4]
        self.body_axes = 'model' not in self.info   # the races of December saved the velocity in the axes of the drone

    def command(self, t):
        """The command in force at the instants t."""
        return self.u[np.clip(np.searchsorted(self.t, t + 1e-6) - 1, 0, len(self.t) - 1)]

    def position(self, t):
        return np.stack([np.interp(t, self.t, self.p[:, c]) for c in range(3)], axis=1)

    def states(self):
        """State of Eq. (2) in every row, (17, rows). The log has the position and the velocity; the attitude, the body
        rates and the rotors are those that the controller gives while the drone follows the log."""
        drone, X = LabDrone(self.p[0], noise=False), []
        for k in range(len(self.t)):
            drone.x[:3, 0] = self.p[k]
            drone.x[3:6, 0] = rotation(drone.q[:, 0]) @ self.v[k] if self.body_axes else self.v[k]
            X.append(drone.x[:, 0].copy())
            if k + 1 < len(self.t):
                for i in range(min(int(round((self.t[k + 1] - self.t[k]) / drone.h)), 60)):
                    drone.step(self.command(np.array([self.t[k] + i * drone.h - DELAY])))
        return np.array(X).T


def predict(log, X, rows, model):
    """Positions predicted from the given rows, (rows, steps, 3)."""
    t, P = log.t[rows], []
    if model == 'whole':
        drone = LabDrone(np.zeros((len(rows), 3)), noise=False)
        drone.x = X[:, rows].copy()
        for i in range(int(round(HORIZON / drone.h))):
            if len(P) < len(AHEAD) and i * drone.h >= AHEAD[len(P)] - 1e-9:
                P.append(drone.p.copy())
            drone.step(log.command(t + i * drone.h - DELAY))
        P += [drone.p.copy()] * (len(AHEAD) - len(P))
        return np.stack(P, axis=1)
    p, v = log.p[rows], X[3:6, rows].T
    a = np.array([acceleration(X[6:10, k]) for k in rows])
    f = {'fitted': FittedModel(), 'controller': Model(DELAY)}.get(model)
    if model == 'fitted':
        v = log.v[rows]                             # as the node read it
    for k in range(len(AHEAD)):
        if model == 'command':
            p = p + log.command(t + k * DELTA_T) * DELTA_T
        else:
            p, v, a = f.step(p, v, a, log.command(t + k * DELTA_T - f.delay), DELTA_T)
        P.append(p)
    return np.stack(P, axis=1)


def errors(path):
    """Distance between prediction and log for every model, (starts, steps), one start every 0.15 s."""
    log = Log(path)
    rows = np.arange(2, len(log.t) - len(AHEAD) - 2, 3)
    if len(rows) < 5:
        return None
    X = log.states()
    truth = np.stack([log.position(log.t[rows] + s) for s in AHEAD], axis=1)
    return {m: np.linalg.norm(predict(log, X, rows, m) - truth, axis=2) for m in MODELS}


def pyplot():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True,
                         'grid.color': '#e7e7e7', 'axes.axisbelow': True})
    return plt


def figures(rms, log, out):
    plt = pyplot()
    colors = {'fitted': '#f47230', 'controller': '#257de0', 'whole': '#191919'}      # velocity = command is out of the scale
    fig, ax = plt.subplots(figsize=(8.2, 4.2))
    for m in colors:
        ax.plot(np.r_[0, AHEAD], np.r_[0, 100 * rms[m]], color=colors[m], lw=2, ls=(0, (4, 2)) if m == 'whole' else '-')
        ax.annotate(f'{100 * rms[m][-1]:.0f} cm', (AHEAD[-1], 100 * rms[m][-1]), va='center',
                    xytext=(6, {'controller': 6, 'whole': -6}.get(m, 0)), textcoords='offset points')
    ax.legend([MODELS[m] for m in colors], frameon=False, loc='upper left')
    ax.set_xlim(0, HORIZON + 0.1)
    ax.set_xticks(np.arange(0, HORIZON + 0.1, 0.25))
    ax.set_ylim(0, None)
    ax.set_xlabel('time ahead (s)')
    ax.set_ylabel('error of the predicted position (cm, rms)')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'prediction_error.png'), dpi=170)
    plt.close(fig)

    # one race from above: what each model expected, from an instant every 0.5 s
    X, rows = log.states(), np.arange(4, len(log.t) - len(AHEAD) - 2, 10)
    fig, axes = plt.subplots(1, 2, figsize=(10.6, 5.0), sharex=True, sharey=True)
    for ax, m in zip(axes, ('fitted', 'controller')):
        ax.plot(log.p[:, 0], log.p[:, 1], color='#b9b9b9', lw=5, solid_capstyle='round', label='flown in Gazebo')
        for k, P in zip(rows, predict(log, X, rows, m)):
            line = np.vstack([log.p[k], P])
            ax.plot(line[:, 0], line[:, 1], color=colors[m], lw=1.4, label='predicted, 1.5 s ahead' if k == rows[0] else None)
            ax.plot(*line[-1, :2], 'o', ms=3.5, color=colors[m])
        for x, y, _, yaw in GATES[log.info['gates_file']]:
            side = 0.75 * np.array([-np.sin(yaw), np.cos(yaw)])
            ax.plot([x - side[0], x + side[0]], [y - side[1], y + side[1]], color='#191919', lw=3)
        ax.plot(*START[:2], 'o', color='#191919', ms=6)
        ax.set_aspect('equal')
        ax.set_title(MODELS[m], loc='left', fontsize=10)
        ax.set_xlabel('x (m)')
        ax.legend(frameon=False, loc='center', bbox_to_anchor=(0.475, 0.56), fontsize=9, handlelength=1.4)
    axes[0].set_ylabel('y (m)')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'predicted_paths.png'), dpi=170)
    plt.close(fig)


def fly_again(path):
    """One race of Gazebo in the offline simulator, with the same options and seed."""
    with open(path[:-4] + '.json') as f:
        info = json.load(f)
    options = ['--gates', info['gates_file'], '--cost', info['cost'], '--M', info['samples'], '--K', info['horizon'],
               '--lambda', info['lam'], '--sigma', info['sigma'], '--seed', info['seed'], '--ref-amax', info['ref_amax']]
    mu = info.get('mu') or (re.findall(r'wprog(\d+)', path) or [None])[-1]      # in December it was only in the name
    if mu:
        options += ['--mu', mu]
    if info.get('move_gate'):
        options += ['--move-gate', info['move_gate'], '--move-offset', *info['move_offset'], '--move-at', info['move_at']]
    if 'model' in info:
        options += ['--model', info['model'], '--margin', info['margin']]
    else:                                           # the races of December
        options += ['--model', 'fitted', '--body-velocity']
    return info, sim_offline.main([str(o) for o in options] + ['--quiet'])


def compare_races(pairs, out):
    """Lap time in Gazebo against lap time in the simulator, one point per race."""
    same = sum(a['ok'] == b['ok'] for a, b in pairs)
    done = [(a, b) for a, b in pairs if a['ok'] and b['ok']]
    x, y = (np.array([r[i]['lap_time_exit'] for r in done]) for i in (0, 1))
    diff = np.abs(y - x)
    text = (f'{len(pairs)} races. The simulator gives the same verdict (all the gates or not) in {same}. In the {len(done)} '
            f'that are complete in both, the lap times differ {np.mean(diff):.2f} s on average ({100 * np.mean(diff / x):.1f} %).')
    print(text)

    def cell(r):
        return f"{r['lap_time_exit']:.2f} s, {r['gate_err_mean']:.2f} m" if r['ok'] else f"{r['gates_ok']} of {r['n_gates']} gates"
    lines = ['# The races of Gazebo, again in the offline simulator', '', text, '', 'Lap time and mean gate error:', '',
             '| Race | Gazebo | Simulator |', '|---|---|---|'] + [f"| {a['tag']} | {cell(a)} | {cell(b)} |" for a, b in pairs]
    with open(os.path.join(out, 'races.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    plt = pyplot()
    fig, ax = plt.subplots(figsize=(5.4, 5.0))
    ax.plot([10, 27], [10, 27], color='#8a8a8a', lw=1.2, zorder=1)
    ax.annotate('same time', (25.6, 25.6), xytext=(-4, 6), textcoords='offset points', ha='right', color='#666666')
    for cost, name, color, marker in (('progress', 'Gate progress', '#257de0', 'o'), ('tracking', 'Tracking', '#f47230', 's'),
                                      ('contour', 'Contouring', '#00b894', '^')):
        k = [i for i, (a, _) in enumerate(done) if a['cost'] == cost]
        ax.plot(x[k], y[k], marker, color=color, ms=7, mec='white', mew=0.8, label=name, zorder=2)
    ax.set_xlim(10, 27)
    ax.set_ylim(10, 27)
    ax.set_aspect('equal')
    ax.set_xlabel('lap time in Gazebo (s)')
    ax.set_ylabel('lap time in the simulator (s)')
    ax.legend(frameon=False, loc='upper left')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'gazebo_vs_simulator.png'), dpi=170)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('results', nargs='?', default=os.path.join(HERE, 'resultados'), help='folder with the races')
    ap.add_argument('--race', default='progress_gates_2_s1', help='race of the figure seen from above')
    ap.add_argument('--races', action='store_true', help='compare the lap times of Gazebo with those of sim_offline.py')
    ap.add_argument('--out', default=None, help='output folder (default <results>/modelo)')
    args = ap.parse_args()
    out = args.out or os.path.join(args.results, 'modelo')
    paths = []
    for path in sorted(glob.glob(os.path.join(args.results, 'E*', '*.json'))):
        with open(path) as f:
            info = json.load(f)
        if info.get('simulator') == 'gazebo' and info.get('cost') != 'watch':      # watch: the MPPI sent nothing
            paths.append(path[:-5] + '.csv')
    if not paths:
        sys.exit(f'no races of the MPPI in Gazebo in {args.results}')
    os.makedirs(out, exist_ok=True)
    if args.races:
        with Pool() as pool:
            compare_races(pool.map(fly_again, paths, chunksize=1), out)
        return
    with Pool() as pool:
        E = [e for e in pool.imap(errors, paths) if e]
    rms = {m: np.sqrt(np.mean(np.vstack([e[m] for e in E]) ** 2, axis=0)) for m in MODELS}
    at = [int(round(s / DELTA_T)) - 1 for s in (0.5, 1.0, 1.5)]
    lines = ['| Model | 0.5 s ahead | 1.0 s | 1.5 s |', '|---|---|---|---|']
    lines += [f'| {name} | ' + ' | '.join(f'{100 * rms[m][k]:.1f} cm' for k in at) + ' |' for m, name in MODELS.items()]
    text = '\n'.join(lines)
    n = f'{len(E)} races of the MPPI in Gazebo, {sum(len(e["whole"]) for e in E)} predictions with the commands that were sent.'
    print(f'{n}\n\n{text}')
    with open(os.path.join(out, 'model.md'), 'w') as f:
        f.write(f'# Error of the predicted position (rms)\n\n{n}\n\n{text}\n')
    figures(rms, Log(next((p for p in paths if args.race in p), paths[0])), out)
    print('\nTable and figures in', out)


if __name__ == '__main__':
    main()
