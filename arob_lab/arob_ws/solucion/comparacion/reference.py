"""Reference trajectory of the tracking and contour costs, tau_ref and P_arc in the paper. It is computed
before the race. Gate progress does not use it."""
import math
import numpy as np

from mppi_core.gates import START
from .min_snap import min_snap, sample_poly


class Reference:
    """Reference trajectory x_ref(t) = [p_ref, v_ref] through the gates, and its path P_arc as a function of
    the arc length theta. The paper uses a time-optimal trajectory; this one is minimum snap, as in
    lab 3: take-off point -> (a point `approach` metres before each gate, its centre, a point after it)
    -> back to the take-off point. Segment times start at distance / v_max and, with optimize=True, are
    tuned to minimise the total time while every segment stays inside v_max and a_max (uniform time
    scaling keeps the shape)."""
    def __init__(self, track, v_max=2.5, a_max=1.2, approach=0.6, p_start=START, optimize=True,
                 dt=0.01, ds=0.05):
        W = [np.asarray(p_start, float)]
        for p_gate, n in zip(track.p_gate, track.n):
            W += [p_gate - approach * n, p_gate.copy(), p_gate + approach * n]
        W.append(track.p_finish.copy())
        self.W = np.array(W)                                    # waypoints
        dist = np.linalg.norm(np.diff(self.W, axis=0), axis=1)
        T = np.maximum(dist / v_max, 0.2)                       # duration of each segment
        T[0] *= 2.0; T[-1] *= 2.0
        self.v_max, self.a_max, self.dt = v_max, a_max, dt
        T = self._fit(T)
        if optimize:
            T = self._optimise(T)
        self.T = T
        self.t, self.p_ref, self.v_ref, self.a_ref = sample_poly(min_snap(self.W, T), T, dt)
        self.duration = float(self.t[-1])
        # the same path, sampled every ds metres of arc length
        step = np.linalg.norm(np.diff(self.p_ref, axis=0), axis=1)
        theta_t = np.concatenate([[0.0], np.cumsum(step)])      # arc length at each time
        self.length = float(theta_t[-1])
        self.ds = ds
        self.theta = np.arange(0.0, self.length + 1e-9, ds)
        self.P_arc = np.stack([np.interp(self.theta, theta_t, self.p_ref[:, d]) for d in range(3)], axis=1)

    def _peaks(self, T):
        _, _, v, a = sample_poly(min_snap(self.W, T), T, 0.02)
        return np.linalg.norm(v, axis=1).max(), np.linalg.norm(a, axis=1).max()

    def _fit(self, T):
        v, a = self._peaks(T)
        return T * max(v / self.v_max, math.sqrt(a / self.a_max))

    def _optimise(self, T, iters=8):
        best = T
        for _ in range(iters):
            improved = False
            for j in range(len(T)):
                for factor in (0.8, 1.25):
                    cand = best.copy(); cand[j] *= factor
                    cand = self._fit(cand)
                    if cand.sum() < best.sum() - 1e-3:
                        best, improved = cand, True
            if not improved:
                break
        return best

    def x_ref(self, t):
        """Reference state [p_ref, v_ref] at the time t (at the end, the last one)."""
        i = np.clip(np.rint(np.asarray(t) / self.dt).astype(int), 0, len(self.t) - 1)
        return self.p_ref[i], self.v_ref[i]

    def project(self, p, i_theta, back=10, ahead=80):
        """Progress of the point p: index in P_arc of the closest point of the path, searched from
        i_theta - back to i_theta + ahead, and the distance to it."""
        first, last = max(i_theta - back, 0), min(i_theta + ahead, len(self.P_arc) - 1)
        dist = np.linalg.norm(self.P_arc[first:last + 1] - p, axis=1)
        j = int(np.argmin(dist))
        return first + j, float(dist[j])
