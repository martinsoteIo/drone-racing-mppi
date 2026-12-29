"""class Race: referee and stopwatch of a race, the same for every controller."""
import csv
import json
import os
import numpy as np

from .gates import START


class Race:
    """The gates count when the drone crosses them through the opening, in order and in the right direction (Track.cross). The
    lap starts when the drone leaves the take-off point (0.3 m) and ends when it comes back there after the last gate.

    If the drone passes by outside a gate, with skip_missed the race goes on with the next one, because a controller that
    follows a trajectory does not come back. Without it, the drone has to come back, as gate progress does by itself."""
    RADIUS = 0.3                                # m
    COLUMNS = ['t', 'x', 'y', 'z', 'vx', 'vy', 'vz', 'qw', 'qx', 'qy', 'qz', 'ux', 'uy', 'uz', 'gate', 'ms']

    def __init__(self, track, time_limit, skip_missed, move=None):
        self.track = track
        self.time_limit = time_limit
        self.skip_missed = skip_missed
        self.move = move                        # (gate, by, time): the gate that moves during the race
        self.i_gate = 0                         # gate that the drone is heading for, from 0
        self.ready = False                      # has the drone been behind that gate, so that it can cross it?
        self.p = None
        self.t_start = self.t_end = None        # of the lap
        self.finished = False
        self.gates = []                         # (gate, time, distance to its centre) of each crossing
        self.missed = []
        self.rows = []

    def update(self, t, p):
        """The drone is in p at the time t."""
        p_k, p_k1 = self.p, p
        self.p = p
        if p_k is None or self.finished:
            return
        if self.move is not None and t >= self.move[2]:
            gate, by, _ = self.move
            self.track.p_gate[gate - 1] += by
            self.move = None
            print(f'Gate {gate} moves {by} m at {t:.2f} s', flush=True)
        if self.t_start is None and np.linalg.norm(p - START) > self.RADIUS:
            self.t_start = t

        passed, missed, distance, self.ready = self.track.cross(self.i_gate, self.ready, p_k, p_k1, self.track.half)
        if passed:
            self.gates.append((self.i_gate + 1, round(t, 3), round(float(distance), 3)))
            print(f'Gate {self.i_gate + 1} of {self.track.N}: {t:.2f} s, {distance:.2f} m from its centre', flush=True)
        if missed:
            self.missed.append((self.i_gate + 1, round(t, 3), round(float(distance), 3)))
            print(f'Gate {self.i_gate + 1} of {self.track.N}: MISSED at {t:.2f} s', flush=True)
        if passed or (missed and self.skip_missed):
            self.i_gate += 1
            self.ready = False

        if self.i_gate == self.track.N and np.linalg.norm(p - START) < self.RADIUS:
            self.t_end = t
            self.finished = True
        elif t > self.time_limit:
            self.finished = True

    def record(self, t, p, v, q, u, ms):
        """One row of the log: state of the drone, command, gate, and milliseconds that the controller has needed."""
        self.rows.append([round(float(value), 4) for value in [t, *p, *v, *q, *u]] + [self.i_gate, round(ms, 2)])

    def summary(self, cycle_ms=50.0):
        """The result of the race."""
        complete = self.t_end is not None and len(self.gates) == self.track.N
        distances = [distance for _, _, distance in self.gates]
        rows = np.array(self.rows, float).reshape(-1, len(self.COLUMNS))
        speed = np.linalg.norm(rows[:, 4:7], axis=1)
        ms = rows[:, -1]
        return {
            'complete': complete,
            'lap_time': round(self.t_end - self.t_start, 3) if complete else None,
            'gates': len(self.gates),
            'n_gates': self.track.N,
            'missed': len(self.missed),
            'error_mean': round(float(np.mean(distances)), 3) if distances else None,
            'error_max': round(float(np.max(distances)), 3) if distances else None,
            'speed_max': round(float(speed.max()), 2) if len(rows) else None,
            'ms_median': round(float(np.median(ms)), 1) if len(rows) else None,
            'ms_p95': round(float(np.percentile(ms, 95)), 1) if len(rows) else None,
            'late': round(float(np.mean(ms > cycle_ms)), 3) if len(rows) else None,     # iterations longer than the cycle
            'crossings': self.gates,
            'misses': self.missed,
        }

    def save(self, out, options):
        """Writes <out>.json with the summary and the options of the race, and <out>.csv with the log."""
        os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
        options = {name: value for name, value in vars(options).items() if name not in ('out', 'node')}
        with open(out + '.csv', 'w', newline='') as file:
            writer = csv.writer(file, lineterminator='\n')
            writer.writerow(self.COLUMNS)
            writer.writerows(self.rows)
        with open(out + '.json', 'w') as file:
            json.dump({**self.summary(), 'options': options}, file, indent=1)


def result(summary):
    """One line with the result of a race."""
    if not summary['complete']:
        return f"NOT COMPLETE: {summary['gates']} of {summary['n_gates']} gates, {summary['missed']} missed"
    line = (f"lap of {summary['lap_time']:.2f} s, {summary['gates']} of {summary['n_gates']} gates, "
            f"{summary['error_mean']:.2f} m from their centres (worst {summary['error_max']:.2f} m)")
    if summary['ms_median']:
        line += f", {summary['ms_median']:.0f} ms per iteration"
    if (summary['late'] or 0) > 0.05:
        line += f" (LATE in {100 * summary['late']:.0f} % of them: close other programs, or use fewer samples)"
    return line
