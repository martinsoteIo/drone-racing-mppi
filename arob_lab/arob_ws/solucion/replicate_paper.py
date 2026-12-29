#!/usr/bin/env python3
"""Repeats the simulations of the paper for gate progress, Fig. 3 and Table II, without ROS or Gazebo: the whole quadrotor of
Eq. 2, with the parameters of Table I, flies three laps of each circuit.

  python3 replicate_paper.py                             the three circuits, 10 flights of each one (some minutes)
  python3 replicate_paper.py --tracks circle --seeds 1   only one flight of the circle

It writes the flights, the table and the figures in results/replica/. Ours are in resultados/replica/. replica_rviz.py shows
them in RViz."""
import argparse
import csv
import json
import os
from multiprocessing import Pool

import numpy as np

from replica import plots
from replica.circuits import NAMES
from replica.simulate import DELTA_T, simulate
from replica.time_optimal import load

HERE = os.path.dirname(os.path.abspath(__file__))
COLUMNS = ['t', 'x', 'y', 'z', 'speed', 'thrust', 'qw', 'qx', 'qy', 'qz']
# Table II of the paper: time of the reference (s), and waypoint distance (m) and total flight time (s) of gate progress
PAPER_TABLE = {'circle': (7.29, 0.429, 7.47), 'figure8': (10.72, 0.380, 11.16), 'split_s': (16.52, 0.527, 17.16)}


def fly(job):
    """One flight: its summary, and its table with the columns of COLUMNS."""
    track, seed = job
    summary, states = simulate(track, seed)
    t = DELTA_T * np.arange(len(states))
    speed = np.linalg.norm(states[:, 3:6], axis=1)
    thrust = np.sum(states[:, 13:17], axis=1)
    return summary, np.column_stack([t, states[:, 0:3], speed, thrust, states[:, 6:10]])


def save(folder, summary, table):
    with open(os.path.join(folder, f"{summary['track']}_s{summary['seed']}.csv"), 'w', newline='') as file:
        writer = csv.writer(file, lineterminator='\n')
        writer.writerow(COLUMNS)
        writer.writerows([[f'{number:.3f}' for number in row] for row in table])


def table2(summaries):
    """Table II for gate progress: the numbers of the paper and ours."""
    lines = ['| Track | | Reference time (s) | Waypoint distance (m) | Total flight time (s) | Flights completed |',
             '|---|---|---|---|---|---|']
    for track, (reference, distance, time) in PAPER_TABLE.items():
        flights = [summary for summary in summaries if summary['track'] == track]
        complete = [summary for summary in flights if summary['complete']]
        if complete:
            distances = [summary['waypoint_distance'] for summary in complete]
            times = [summary['time'] for summary in complete]
            lines.append(f'| {NAMES[track]} | paper | {reference:.2f} | {distance:.3f} | {time:.2f} | |')
            lines.append(f'| | ours | {load(track)[-1, 0]:.2f} '
                         f'| {np.mean(distances):.3f} [{min(distances):.3f}–{max(distances):.3f}] '
                         f'| {np.mean(times):.2f} [{min(times):.2f}–{max(times):.2f}] | {len(complete)} of {len(flights)} |')
    return '\n'.join(lines)


def typical_flights(flights):
    """The complete flight of median time of each circuit, for the figures."""
    typical = []
    for track in PAPER_TABLE:
        complete = [flight for flight in flights if flight[0]['track'] == track and flight[0]['complete']]
        complete.sort(key=lambda flight: flight[0]['time'])
        if complete:
            typical.append(complete[len(complete) // 2])
    return typical


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--tracks', nargs='+', choices=list(PAPER_TABLE), default=list(PAPER_TABLE), help='circuits')
    parser.add_argument('--seeds', type=int, default=10, help='flights of each circuit')
    parser.add_argument('--out', default=os.path.join(HERE, 'results', 'replica'), help='folder of the results')
    options = parser.parse_args()
    os.makedirs(options.out, exist_ok=True)

    jobs = [(track, seed) for track in options.tracks for seed in range(1, options.seeds + 1)]
    flights = []
    with Pool(max(1, (os.cpu_count() or 2) // 2)) as pool:                      # several flights at the same time
        for summary, table in pool.imap(fly, jobs):
            save(options.out, summary, table)
            flights.append((summary, table))
            print(f"{NAMES[summary['track']]}, flight {summary['seed']}: {summary['time']:.2f} s, {summary['gates']} of "
                  f"{summary['n_gates']} gates, {summary['waypoint_distance']} m from their centres", flush=True)
    summaries = [summary for summary, _ in flights]
    with open(os.path.join(options.out, 'flights.json'), 'w') as file:
        json.dump(summaries, file, indent=1)
    with open(os.path.join(options.out, 'table2.md'), 'w') as file:
        file.write('# Table II, gate progress\n\nMean of the complete flights [min–max].\n\n' + table2(summaries) + '\n')
    print('\n' + table2(summaries))
    typical = typical_flights(flights)
    if typical:
        plots.fig3(typical, os.path.join(options.out, 'fig3.png'))
        plots.thrust(typical, os.path.join(options.out, 'thrust.png'))
    print('\nTable and figures in', options.out)


if __name__ == '__main__':
    main()
