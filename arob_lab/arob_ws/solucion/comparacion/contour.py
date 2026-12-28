"""Contouring control inside the same MPPI, to compare it with gate progress."""
import numpy as np

from mppi_core.mppi import MPPI


class MPPIContour(MPPI):
    """Notation of the paper: P_arc is the path of the reference, theta the progress along it (arc
    length), e_c the contouring error, q_c its weight and mu the reward for progress. window (ours) is
    how many points of the path ahead are searched at each step."""
    def __init__(self, track, ref, q_c=20.0, mu=64.0, window=12, **options):
        super().__init__(track, **options)
        self.ref, self.q_c, self.mu, self.window = ref, q_c, mu, window
        self.i_theta = 0                 # progress theta of the drone, as an index of P_arc

    def control(self, p_0, v_0, i_gate, t=0.0):
        """Same iteration, but the rollouts start from the progress of the drone along the path."""
        self.i_theta = max(self.i_theta, self.ref.project(p_0, self.i_theta)[0])
        return super().control(p_0, v_0, self.i_theta, t)

    def J_contour(self, p_k, p_k1, v_k1, t_k1, i_theta):
        """Contouring, Eq. 9: squared distance e_c to the path, minus mu for each metre of progress. The
        progress theta is the closest point of the path among the next `window` ones, so there is no
        lag error e_l, and v_theta * Delta_t is the advance Delta_theta."""
        ahead = np.minimum(i_theta[:, None] + np.arange(self.window), len(self.ref.P_arc) - 1)
        dist2 = np.sum((self.ref.P_arc[ahead] - p_k1[:, None]) ** 2, axis=2)
        closest = np.argmin(dist2, axis=1)
        sample = np.arange(self.M)
        e_c2 = dist2[sample, closest]
        i_theta_k1 = ahead[sample, closest]
        Delta_theta = (i_theta_k1 - i_theta) * self.ref.ds
        return self.q_c * e_c2 - self.mu * Delta_theta, i_theta_k1

    step_cost = J_contour
