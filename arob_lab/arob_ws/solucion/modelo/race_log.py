"""class RaceLog: what the drone did in one race of the MPPI in Gazebo, from its .csv file."""
import numpy as np


class RaceLog:
    """Time, position, velocity, attitude and command, one row per iteration of the MPPI (every 0.05 s)."""

    def __init__(self, path):
        table = np.genfromtxt(path, delimiter=',', names=True)
        self.t = table['t']
        self.p = np.column_stack([table['x'], table['y'], table['z']])
        self.v = np.column_stack([table['vx'], table['vy'], table['vz']])
        self.q = np.column_stack([table['qw'], table['qx'], table['qy'], table['qz']])
        self.u = np.column_stack([table['ux'], table['uy'], table['uz']])

    def command(self, t):
        """The last command that was sent before the time t."""
        row = np.searchsorted(self.t, t + 1e-6) - 1
        return self.u[max(row, 0)]

    def position(self, t):
        """Where the drone was at the time t."""
        return np.array([np.interp(t, self.t, self.p[:, axis]) for axis in range(3)])
