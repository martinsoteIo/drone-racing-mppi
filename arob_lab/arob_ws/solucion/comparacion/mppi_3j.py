"""The three costs of the paper added up in the same MPPI. The paper does not do this: it flies with one
cost at a time, to compare them."""
import numpy as np

from mppi_core.mppi import MPPI
from .contour import MPPIContour
from .tracking import MPPITracking


class MPPI3J(MPPI):
    """J = alpha_gate J_gate + alpha_track J_track + alpha_contour J_contour. The weights alpha are ours; with
    0, that cost does not count.

    The default ones come from a sweep with sim_offline.py. J_track and J_contour need small weights because
    they add up in every step of the horizon, while the steps of J_gate cancel out and only the distance to
    the gate at the end counts. From alpha_track = 0.001 the drone slows down towards the pace of the
    reference, and from alpha_contour = 0.005 it sticks to the path and can miss a gate that moves."""
    J_track = MPPITracking.J_track              # the same functions as in tracking.py and contour.py
    J_contour = MPPIContour.J_contour

    def __init__(self, track, ref, alpha=(1.0, 0.0001, 0.003), Q_p=4.0, Q_v=0.5, q_c=20.0, mu=64.0,
                 window=12, **options):
        super().__init__(track, **options)
        self.ref = ref
        self.alpha_gate, self.alpha_track, self.alpha_contour = alpha
        self.Q_p, self.Q_v = Q_p, Q_v                           # used by J_track
        self.q_c, self.mu, self.window = q_c, mu, window        # used by J_contour
        self.i_theta = 0                                        # progress of the drone, as an index of P_arc

    def control(self, p_0, v_0, i_gate, t=0.0):
        """Same iteration, but each rollout has two counters: the gate it is heading for, for J_gate, and
        its progress along the path, for J_contour."""
        self.i_theta = max(self.i_theta, self.ref.project(p_0, self.i_theta)[0])
        self.i_theta_k = np.full(self.M, self.i_theta)
        return super().control(p_0, v_0, i_gate, t)

    def J_sum(self, p_k, p_k1, v_k1, t_k1, i_gate):
        """The weighted sum of the three costs of one step."""
        J_gate, i_gate_k1 = self.J_gate(p_k, p_k1, v_k1, t_k1, i_gate)
        J_track, _ = self.J_track(p_k, p_k1, v_k1, t_k1, i_gate)
        J_contour, self.i_theta_k = self.J_contour(p_k, p_k1, v_k1, t_k1, self.i_theta_k)
        J_k = self.alpha_gate * J_gate + self.alpha_track * J_track + self.alpha_contour * J_contour
        return J_k, i_gate_k1

    step_cost = J_sum
