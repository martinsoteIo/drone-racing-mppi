"""The first model of the drone, fitted to the logs of Gazebo with identify.py. It flew the races of 17-18 December
2026 (--model fitted), and it is here to compare it with the one of mppi_core/model.py."""
import numpy as np


def step_model(p_k, v_k, u_k, Delta_t, tau, a_max):
    """Point mass whose velocity follows the command with a first-order lag (time constant tau, not
    the torque of the paper) and an acceleration limit: the response of the speed controller."""
    a_k = (u_k - v_k) / tau
    norm = np.linalg.norm(a_k, axis=-1, keepdims=True)
    a_k = a_k * np.minimum(1.0, a_max / np.maximum(norm, 1e-9))
    v_k1 = v_k + a_k * Delta_t
    p_k1 = p_k + v_k1 * Delta_t
    return p_k1, v_k1


class FittedModel:
    """x = [p, v], without the tilt of the drone or the delay of the command."""
    delay = 0.0

    def __init__(self, tau=1.0, a_max=1.5):
        self.tau, self.a_max = tau, a_max

    def step(self, p_k, v_k, a_k, u_k, Delta_t):
        p_k1, v_k1 = step_model(p_k, v_k, u_k, Delta_t, self.tau, self.a_max)
        return p_k1, v_k1, a_k
