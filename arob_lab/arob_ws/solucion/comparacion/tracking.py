"""Trajectory tracking inside the same MPPI, to compare it with gate progress."""
import numpy as np

from mppi_core.mppi import MPPI


class MPPITracking(MPPI):
    """Notation of the paper: p_ref and v_ref are the reference state x_ref, with the weights
    Q = diag(Q_p, Q_v)."""
    def __init__(self, track, ref, Q_p=4.0, Q_v=0.5, **options):
        super().__init__(track, **options)
        self.ref, self.Q_p, self.Q_v = ref, Q_p, Q_v

    def J_track(self, p_k, p_k1, v_k1, t_k1, i_k):
        """Trajectory tracking, Eq. 8: squared error to the reference state x_ref of that instant."""
        p_ref, v_ref = self.ref.x_ref(t_k1)
        J_k = (self.Q_p * np.sum((p_k1 - p_ref) ** 2, axis=1)
               + self.Q_v * np.sum((v_k1 - v_ref) ** 2, axis=1))
        return J_k, i_k

    step_cost = J_track
