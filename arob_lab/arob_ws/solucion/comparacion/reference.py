"""class Reference: the trajectory that tracking and contour follow, tau_ref in the paper. It is computed before the race."""
import os
import sys
import numpy as np

from lab.gates import START

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.append(os.path.join(HERE, '..', '..', 'src', 'arob_lab_drones'))
from arob_lab_drones.trajectory_generator import TrajectoryGenerator            # noqa: E402  (that of lab 3)


class Reference:
    """Minimum snap, as in lab 3, through a point before each gate, its centre and a point after it. The paper uses a
    time-optimal trajectory; here the duration of each segment is adjusted to make the race as short as possible with the
    limits v_max and a_max."""
    dt = 0.01                                   # s, between two points of the trajectory
    ds = 0.05                                   # m, between two points of the path

    def __init__(self, gates, v_max=3.0, a_max=1.5, approach=0.6):
        self.v_max = v_max
        self.a_max = a_max
        self.points = [np.array(START)]
        for x, y, z, yaw in gates:
            centre = np.array([x, y, z])
            forward = np.array([np.cos(yaw), np.sin(yaw), 0.0])
            self.points += [centre - approach * forward, centre, centre + approach * forward]
        self.points.append(np.array(START))

        s = self.minimum_snap(self.best_durations()).sample_trajectory(self.dt)
        self.p_ref = np.column_stack([s['x'], s['y'], s['z']])                  # one row every dt
        self.v_ref = np.column_stack([s['vx'], s['vy'], s['vz']])
        self.duration = (len(self.p_ref) - 1) * self.dt

        # the same path, with one point every ds metres (P_arc in the paper)
        steps = np.linalg.norm(np.diff(self.p_ref, axis=0), axis=1)
        length = np.concatenate([[0.0], np.cumsum(steps)])                      # length of the path until each point
        at = np.arange(0.0, length[-1], self.ds)
        self.path = np.column_stack([np.interp(at, length, self.p_ref[:, axis]) for axis in range(3)])

    def minimum_snap(self, durations):
        """The trajectory of lab 3 through the points, with that duration for each segment, at rest at both ends."""
        trajectory = TrajectoryGenerator()
        times = np.concatenate([[0.0], np.cumsum(durations)])
        for point, time in zip(self.points, times):
            trajectory.add_waypoint(point, time)
        for derivative in (1, 2, 3):                                            # velocity, acceleration and jerk
            trajectory.add_waypoint_constraint(derivative, 0, [0, 0, 0])
            trajectory.add_waypoint_constraint(derivative, len(times) - 1, [0, 0, 0])
        trajectory.generate_trajectory(dict(trajectory_type='minimum_snap'))
        return trajectory

    def fit(self, durations):
        """Multiplies all the durations by the same number, so that the trajectory reaches v_max or a_max but not more. The
        path does not change."""
        s = self.minimum_snap(durations).sample_trajectory(0.02)
        speed = np.sqrt(s['vx']**2 + s['vy']**2 + s['vz']**2).max()
        acceleration = np.sqrt(s['ax']**2 + s['ay']**2 + s['az']**2).max()
        return durations * max(speed / self.v_max, np.sqrt(acceleration / self.a_max))

    def best_durations(self):
        """Makes one segment shorter or longer, fits all of them to the limits, and keeps the change if the race is shorter."""
        distances = np.linalg.norm(np.diff(self.points, axis=0), axis=1)
        best = np.maximum(distances / self.v_max, 0.2)
        best[0] *= 2                                                            # the drone starts and ends at rest
        best[-1] *= 2
        best = self.fit(best)
        improved = True
        while improved:
            improved = False
            for i in range(len(best)):
                for factor in (0.8, 1.25):
                    trial = best.copy()
                    trial[i] *= factor
                    trial = self.fit(trial)
                    if trial.sum() < best.sum() - 1e-3:
                        best, improved = trial, True
        return best

    def at(self, t):
        """Reference state, p_ref and v_ref, at the time t. After the end, the last one."""
        i = min(round(t / self.dt), len(self.p_ref) - 1)
        return self.p_ref[i], self.v_ref[i]

    def closest(self, p, first, ahead=80):
        """Index of the point of the path that is closest to p, from the point `first` onwards."""
        distances = np.linalg.norm(self.path[first:first + ahead] - p, axis=1)
        return first + int(np.argmin(distances))
