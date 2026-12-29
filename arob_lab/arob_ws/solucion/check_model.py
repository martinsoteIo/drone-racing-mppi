#!/usr/bin/env python3
"""Is the model of the MPPI right? From many instants of the races in Gazebo, each model predicts where the drone will be in the
next 1.5 s, with the commands that were really sent. Then the prediction is compared with what the drone did.

  python3 check_model.py            with the races of resultados/ (one or two minutes)
  python3 check_model.py results    with other races

It writes model/table.md and two figures in that folder. The models:

  fitted   our first model, fitted to the logs of Gazebo (comparacion/fitted_model.py)
  lab      the model of the MPPI, Eq. 2 reduced to 9 numbers (lab/lab_model.py)
  whole    the whole of Eq. 2, with the attitude, the rotors and the controller that flies the drone (modelo/lab_drone.py)"""
import glob
import json
import os
import sys
from multiprocessing import Pool

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                                     # noqa: E402
import numpy as np                                                  # noqa: E402

from comparacion.fitted_model import FittedModel                    # noqa: E402
from lab.gates import HALF, START, read_gates                       # noqa: E402
from lab.lab_model import LabModel, acceleration                    # noqa: E402
from modelo.lab_drone import LabDrone                               # noqa: E402
from modelo.race_log import RaceLog                                 # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
DELAY = 0.1                                     # s, until a command acts
DELTA_T = 0.05                                  # s, step of the MPPI
STEPS = 30                                      # 1.5 s ahead
AHEAD = DELTA_T * np.arange(1, STEPS + 1)
EVERY = 10                                      # one prediction every 10 rows of the log: every 0.5 s
MODELS = {'fitted': 'First model, fitted to the logs', 'lab': 'Eq. 2 as the MPPI uses it: x = [p, v, a]',
          'whole': 'The whole of Eq. 2 with the velocity controller'}
COLORS = {'fitted': '#f47230', 'lab': '#257de0', 'whole': '#191919'}


def predict(log, row, name):
    """Positions of the drone in the next 1.5 s, from that row of the log."""
    t_0, path = log.t[row], []
    if name == 'whole':
        drone = LabDrone(log.p[row], log.v[row], log.q[row])
        for i in range(round(AHEAD[-1] / drone.h)):
            drone.step(log.command(t_0 + i * drone.h - DELAY))
            path.append(drone.x[0:3])
        times = drone.h * np.arange(1, len(path) + 1)
        path = np.array(path)
        return np.column_stack([np.interp(AHEAD, times, path[:, axis]) for axis in range(3)])
    model, delay = (FittedModel(), 0.0) if name == 'fitted' else (LabModel(), DELAY)
    x = np.concatenate([log.p[row], log.v[row], acceleration(log.q[row])])
    for k in range(STEPS):
        x = model.step(x, log.command(t_0 + k * DELTA_T - delay), DELTA_T)
        path.append(x[0:3])
    return np.array(path)


def errors(path):
    """Distance between each prediction and what the drone did, in one race: {model: [prediction, step]}."""
    log = RaceLog(path)
    rows = range(4, len(log.t) - STEPS - 2, EVERY)
    real = [[log.position(log.t[row] + ahead) for ahead in AHEAD] for row in rows]
    return {name: np.array([np.linalg.norm(predict(log, row, name) - r, axis=1) for row, r in zip(rows, real)])
            for name in MODELS}


def draw_errors(error, path):
    fig, ax = plt.subplots(figsize=(8, 4.2))
    for name in MODELS:
        ax.plot([0, *AHEAD], [0, *100 * error[name]], color=COLORS[name], lw=2, ls='--' if name == 'whole' else '-',
                label=f'{MODELS[name]}: {100 * error[name][-1]:.0f} cm')
    ax.legend(frameon=False, loc='upper left')
    ax.set_xlim(0, AHEAD[-1])
    ax.set_ylim(0, None)
    ax.set_xlabel('time ahead (s)')
    ax.set_ylabel('error of the position (cm, rms)')
    ax.grid(color='#e7e7e7')
    fig.savefig(path, dpi=170, bbox_inches='tight')
    plt.close(fig)


def draw_race(path, picture):
    """One race from above, and what two of the models expected from an instant every 0.5 s."""
    log = RaceLog(path)
    with open(path[:-4] + '.json') as file:
        gates = read_gates(json.load(file)['options']['gates'])
    fig, axes = plt.subplots(1, 2, figsize=(11, 5), sharey=True)
    for ax, name in zip(axes, ('fitted', 'lab')):
        ax.plot(log.p[:, 0], log.p[:, 1], color='#b9b9b9', lw=5, label='the drone')
        for row in range(4, len(log.t) - STEPS - 2, EVERY):
            prediction = np.vstack([log.p[row], predict(log, row, name)])
            ax.plot(prediction[:, 0], prediction[:, 1], color=COLORS[name], lw=1.5,
                    label='what the model expected' if row == 4 else None)
            ax.plot(prediction[-1, 0], prediction[-1, 1], 'o', color=COLORS[name], ms=3.5)
        for x, y, _, yaw in gates:
            side_x, side_y = -HALF * np.sin(yaw), HALF * np.cos(yaw)
            ax.plot([x - side_x, x + side_x], [y - side_y, y + side_y], color='#191919', lw=3)
        ax.plot(START[0], START[1], 'o', color='#191919', ms=6)
        ax.set_aspect('equal')
        ax.set_title(MODELS[name], loc='left', fontsize=11)
        ax.set_xlabel('x (m)')
        ax.legend(frameon=False, loc='upper left', bbox_to_anchor=(0, -0.12), ncol=2)
    axes[0].set_ylabel('y (m)')
    fig.savefig(picture, dpi=170, bbox_inches='tight')
    plt.close(fig)


def main():
    folder = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'resultados')
    races = [path for path in sorted(glob.glob(os.path.join(folder, 'E*', '*.csv'))) if 'lab3' not in path]
    if not races:
        sys.exit(f'There are no races of the MPPI in {folder}')
    out = os.path.join(folder, 'model')
    os.makedirs(out, exist_ok=True)
    with Pool() as pool:
        parts = pool.map(errors, races, chunksize=1)
    error = {name: np.sqrt(np.mean(np.vstack([part[name] for part in parts])**2, axis=0)) for name in MODELS}      # rms

    predictions = sum(len(part['lab']) for part in parts)
    lines = [f'Error of the predicted position (rms): {predictions} predictions in {len(races)} races of Gazebo.', '',
             '| Model | 0.5 s ahead | 1.0 s | 1.5 s |', '|---|---|---|---|']
    for name in MODELS:
        cells = [f'{100 * error[name][step - 1]:.1f} cm' for step in (10, 20, 30)]
        lines.append(f'| {MODELS[name]} | ' + ' | '.join(cells) + ' |')
    print('\n'.join(lines))
    with open(os.path.join(out, 'table.md'), 'w') as file:
        file.write('\n'.join(lines) + '\n')
    draw_errors(error, os.path.join(out, 'prediction_error.png'))
    draw_race(next((path for path in races if 'progress_gates_2_race1' in path), races[0]), os.path.join(out, 'one_race.png'))
    print('\nTable and figures in', out)


if __name__ == '__main__':
    main()
