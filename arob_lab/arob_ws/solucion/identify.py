#!/usr/bin/env python3
"""Fits the first model of the drone (comparacion/fitted_model.py) to the log of one MPPI race in Gazebo: a point mass whose
velocity follows the command with a first-order lag (time constant tau), an acceleration limit a_max
and a delay. It compares the commanded velocity (ux, uy, uz) with the velocity measured by
Aerostack2 (vx, vy, vz): every 1 s window is predicted from its measured start, and the grid point
with the smallest error wins. Use the .csv of an MPPI race (not of E2: the watch mode sends nothing).

  python3 identify.py results/E1/progress_gates_s1.csv [more .csv ...]

Then race with the fitted values: --model fitted --tau <tau> --amax <a_max>.
"""
import argparse, csv, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from comparacion.fitted_model import step_model  # noqa: E402

TAUS = np.round(np.arange(0.3, 1.61, 0.1), 2)
AMAXS = (1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0)
DELAYS = tuple(np.round(np.arange(0.0, 0.41, 0.05), 2))


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    if not rows or 'ux' not in rows[0]:
        sys.exit(f'{path}: no es el .csv de una carrera de drone_race_mppi.py')

    def cols(*names):
        return np.array([[float(r[c]) for c in names] for r in rows])
    return cols('t')[:, 0], cols('vx', 'vy', 'vz'), cols('ux', 'uy', 'uz')


def windows(t, v, u, delay, window):
    """Starts, commands and measured velocities of the overlapping windows, stacked for numpy."""
    dt = float(np.median(np.diff(t)))
    lag, n = int(round(delay / dt)), max(2, int(round(window / dt)))
    starts = np.arange(lag, len(t) - n - 1, max(1, n // 2))
    U = np.stack([u[starts + k - lag] for k in range(n)])          # n x W x 3
    V = np.stack([v[starts + k + 1] for k in range(n)])            # n x W x 3
    return dt, v[starts], U, V


def rms_error(data, tau, amax):
    dt, v0, U, V = data
    vm, p, err = v0.copy(), np.zeros_like(v0), 0.0
    for k in range(len(U)):
        p, vm = step_model(p, vm, U[k], dt, tau, amax)
        err += np.sum((vm - V[k]) ** 2)
    return float(np.sqrt(err / (len(U) * len(v0))))


def main():
    ap = argparse.ArgumentParser(description='Fit tau, a_max and the delay of the MPPI model to race logs')
    ap.add_argument('csv', nargs='+', help='.csv of one or more MPPI races in Gazebo')
    ap.add_argument('--window', type=float, default=1.0, help='prediction window (s)')
    args = ap.parse_args()
    logs = [load(p) for p in args.csv]
    if sum(np.abs(u).sum() for _, _, u in logs) == 0:
        sys.exit('Los comandos son todos cero: ¿es una carrera de E2 (modo watch)? Usa una de E1.')

    results = []
    for delay in DELAYS:
        data = [windows(t, v, u, delay, args.window) for t, v, u in logs]
        for tau in TAUS:
            for amax in AMAXS:
                e = np.sqrt(np.mean([rms_error(d, tau, amax) ** 2 for d in data]))
                results.append((e, tau, amax, delay))
    results.sort()

    def err_of(tau, amax, delay=0.0):
        return next(e for e, t_, a_, d_ in results if abs(t_ - tau) < 1e-6 and a_ == amax and d_ == delay)

    print(f'{len(args.csv)} carrera(s), ventanas de {args.window:.1f} s. Error RMS de la velocidad predicha:')
    for e, tau, amax, delay in results[:5]:
        print(f'  tau = {tau:.1f} s, a_max = {amax:.2f} m/s², retraso = {1000 * delay:.0f} ms: {e:.3f} m/s')
    print(f'  (modelo por defecto, tau = 1.0 s y a_max = 1.5 m/s² sin retraso: {err_of(1.0, 1.5):.3f} m/s;'
          f' primera suposición, tau = 0.3 s y a_max = 4: {err_of(0.3, 4.0):.3f} m/s)')
    e, tau, amax, delay = results[0]
    print(f'Para correr con el mejor: --model fitted --tau {tau:.1f} --amax {amax:g}')


if __name__ == '__main__':
    main()
