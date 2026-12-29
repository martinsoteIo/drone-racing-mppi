#!/usr/bin/env python3
"""Replica of Fig. 3 and Table II of the paper for gate progress, without ROS or Gazebo.

The drone is the full quadrotor of Eq. (2) and the MPPI has the parameters of Table I (8192 samples, 20 steps of 0.03 s,
lambda = 0.01). Every circuit is flown for three laps with several seeds, all with the same settings.

  python3 replicate_paper.py                            the three circuits, 10 seeds (some minutes)
  python3 replicate_paper.py --tracks circle --seeds 1  one flight of the circle
  python3 replicate_paper.py --plots                    only the table and the figures, from the saved flights

It writes in results/replica/, so our results, in resultados/replica/, stay as they are. replica_rviz.py shows the flights
in RViz.
"""
import argparse
import csv
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from replica.simulate import simulate                # noqa: E402
from replica.time_optimal import load                # noqa: E402

TRACKS = ('circle', 'figure8', 'split_s')
# Table II of the paper: CPC reference time (s), and waypoint distance (m) and total flight time (s) of gate progress
PAPER = {'circle': (7.29, 0.429, 7.47), 'figure8': (10.72, 0.380, 11.16), 'split_s': (16.52, 0.527, 17.16)}


def fly(job):
    track, seed, options = job
    r, X = simulate(track, seed=seed, **options)
    t, speed, thrust = 0.03 * np.arange(len(X)), np.linalg.norm(X[:, 3:6], axis=1), X[:, 13:].sum(axis=1)
    return r, np.column_stack([t, X[:, :3], speed, thrust, X[:, 6:10]])


def table2(flights):
    """Table II for gate progress, ours against the paper's."""
    rows = ['| Track | | Reference time (s) | Waypoint distance (m) | Total flight time (s) | Flights completed |',
            '|---|---|---|---|---|---|']
    for track in TRACKS:
        R = [r for r, _ in flights if r['track'] == track]
        ok = [r for r in R if r['ok']]
        if not R:
            continue
        ref, dist, time = PAPER[track]
        name = {'circle': 'Circle', 'figure8': 'Figure-8', 'split_s': 'Split-S'}[track]

        def span(key, d):
            values = [r[key] for r in ok]
            return f'{np.mean(values):.{d}f} [{min(values):.{d}f}–{max(values):.{d}f}]' if ok else '–'
        rows.append(f'| {name} | paper | {ref:.2f} | {dist:.3f} | {time:.2f} | |')
        rows.append(f'| | ours | {load(track)[-1, 0]:.2f} | {span("waypoint", 3)} | {span("time", 2)} | {len(ok)} of {len(R)} |')
    return '\n'.join(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tracks', nargs='+', choices=TRACKS, default=list(TRACKS))
    ap.add_argument('--seeds', type=int, default=10, help='flights of each circuit')
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) // 2), help='flights computed at the same time')
    ap.add_argument('--M', type=int, default=8192)
    ap.add_argument('--sigma', type=float, default=4.0, help='std of the noise on dT/dt, N/s (not given in the paper)')
    ap.add_argument('--opening', type=float, default=0.5, help='how close to the centre of the gate a rollout has to cross it, m')
    ap.add_argument('--out', default=os.path.join(HERE, 'results', 'replica'), help='folder of the results')
    ap.add_argument('--plots', action='store_true', help='do not fly, use the saved flights')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    summary = os.path.join(args.out, 'flights.json')
    if args.plots:
        with open(summary) as f:
            saved = json.load(f)
        flights = [(r, np.loadtxt(os.path.join(args.out, f"{r['track']}_s{r['seed']}.csv"), delimiter=',', skiprows=1)) for r in saved]
    else:
        options = dict(M=args.M, sigma=args.sigma, opening=args.opening)
        jobs = [(t, s, options) for t in args.tracks for s in range(1, args.seeds + 1)]
        flights = []
        with Pool(min(args.jobs, len(jobs))) as pool:
            for r, F in pool.imap(fly, jobs):
                flights.append((r, F))
                print(f"{r['track']:8s} seed {r['seed']}: {'OK  ' if r['ok'] else 'FAIL'} {r['time']:6.2f} s, "
                      f"gates {r['gates']}/{r['n_gates']}, waypoint distance {r['waypoint']} m, top speed {r['speed_max']} m/s", flush=True)
                with open(os.path.join(args.out, f"{r['track']}_s{r['seed']}.csv"), 'w', newline='') as f:
                    w = csv.writer(f)
                    w.writerow(['t', 'x', 'y', 'z', 'speed', 'thrust', 'qw', 'qx', 'qy', 'qz'])
                    w.writerows([[f'{v:.3f}' for v in row] for row in F])
        with open(summary, 'w') as f:
            json.dump([r for r, _ in flights], f, indent=1)
    text = table2(flights)
    with open(os.path.join(args.out, 'table2.md'), 'w') as f:
        f.write('# Table II, gate progress\n\nMean of the flights completed [min–max].\n\n' + text + '\n')
    print('\n' + text)
    # the figures show the flight of median time of each circuit
    shown = []
    for t in TRACKS:
        ok = sorted([x for x in flights if x[0]['track'] == t and x[0]['ok']], key=lambda x: x[0]['time'])
        if ok:
            shown.append(ok[len(ok) // 2])
    if shown:
        from replica import plots
        plots.fig3(shown, os.path.join(args.out, 'fig3.png'))
        plots.thrust(shown, os.path.join(args.out, 'thrust.png'))
        print('\nFigures and table in', args.out)


if __name__ == '__main__':
    main()
