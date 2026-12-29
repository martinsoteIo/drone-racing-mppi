"""class GateProgress: the cost of the paper, J_gate (Eq. 6). There is no reference trajectory: only the gates."""
import numpy as np


class GateProgress:
    """Each step of a rollout costs what the squared distance to its gate changes: it is negative if the drone gets closer.
    When a rollout passes its gate, it heads for the next one.

    The paper adds a weight near the gate, Q_near (Eq. 7), so that the drone passes through its centre. Its value is not
    in the paper, and with it the drone stopped in front of the gates. Instead of it, w_miss penalises the rollouts that
    pass by outside the gate."""

    def __init__(self, track, w_miss=200.0):
        self.track = track
        self.w_miss = w_miss

    def start(self, x_0, i_gate, ready, M):
        """All the rollouts start like the drone: heading for the same gate, and ready to cross it or not."""
        self.i_gate = np.full(M, i_gate)
        self.ready = np.full(M, ready)

    def J(self, x_k, x_k1, t_k1):
        """Cost of one step, for all the rollouts."""
        p_k, p_k1 = x_k[:, 0:3], x_k1[:, 0:3]
        p_gate = self.track.target(self.i_gate, self.ready)         # where each rollout is heading for
        distance2_k = np.sum((p_k - p_gate)**2, axis=1)
        distance2_k1 = np.sum((p_k1 - p_gate)**2, axis=1)
        passed, missed, _, self.ready = self.track.cross(self.i_gate, self.ready, p_k, p_k1, self.track.half_safe)
        self.i_gate = self.i_gate + passed                          # those that have passed head for the next gate
        return distance2_k1 - distance2_k + self.w_miss * missed
