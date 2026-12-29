"""class Flight: one flight saved by replicate_paper.py, to show it in RViz."""
import json
import os
import sys
import numpy as np

from mppi_core.track import Track
from .circuits import HALF, LAPS, NAMES, circuit


class Flight:
    def __init__(self, folder, track, seed=None):
        """The flight with that seed or, without it, the one of median time, which is that of the figures."""
        with open(os.path.join(folder, 'flights.json')) as file:
            flights = [flight for flight in json.load(file) if flight['track'] == track]
        if seed is not None:
            flights = [flight for flight in flights if flight['seed'] == seed]
        flights = sorted([flight for flight in flights if flight['complete']], key=lambda flight: flight['time'])
        if not flights:
            sys.exit(f'There is no complete flight like that in {folder}. Fly it with replicate_paper.py')
        self.summary = flights[len(flights) // 2]

        table = np.loadtxt(os.path.join(folder, f"{track}_s{self.summary['seed']}.csv"), delimiter=',', skiprows=1)
        self.p = table[:, 1:4]                                      # one row every 0.03 s
        self.speed = table[:, 4]
        self.thrust = table[:, 5]
        self.q = table[:, 6:10]

        _, gates, end = circuit(track)
        self.track = Track(gates, end, HALF)                        # the gates of the three laps, one after another
        self.gates_per_lap = len(np.unique(gates, axis=0))
        self.i_gate, ready = [0], False                             # the gate that the drone is heading for in each row
        for p_k, p_k1 in zip(self.p[:-1], self.p[1:]):
            passed, _, _, ready = self.track.cross(self.i_gate[-1], ready, p_k, p_k1, HALF)
            self.i_gate.append(self.i_gate[-1] + int(passed))

    def text(self, row, delta_t):
        """What RViz says in that instant."""
        lap = min(self.i_gate[row] // self.gates_per_lap + 1, LAPS)
        return (f"{NAMES[self.summary['track']]}, lap {lap} of {LAPS}: {row * delta_t:.1f} s, "
                f"{self.speed[row]:.0f} m/s")
