"""class Tracking: the trajectory tracking cost of the paper, J_track (Eq. 8), to compare gate progress with it."""
import numpy as np


class Tracking:
    """Squared error to the reference state of each instant, [p_ref, v_ref], with the weights Q = diag(Q_p, Q_v)."""

    def __init__(self, reference, Q_p=4.0, Q_v=0.5):
        self.reference = reference
        self.Q_p = Q_p
        self.Q_v = Q_v

    def start(self, x_0, i_gate, ready, M):
        """Nothing to prepare: the reference only depends on the time."""

    def J(self, x_k, x_k1, t_k1):
        """Cost of one step, for all the rollouts."""
        p_k1, v_k1 = x_k1[:, 0:3], x_k1[:, 3:6]
        p_ref, v_ref = self.reference.at(t_k1)
        return self.Q_p * np.sum((p_k1 - p_ref)**2, axis=1) + self.Q_v * np.sum((v_k1 - v_ref)**2, axis=1)
