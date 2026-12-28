"""Model of the drone, x_{k+1} = f(x_k, u_k) in Eq. 1 of the paper. It is used in the rollouts of the
MPPI and as the plant of the offline simulator.

The paper uses a full quadrotor (Eq. 2). Here the state is x = [p, v] and the input u is the velocity
command, because in the lab the drone is flown through the speed controller of Aerostack2."""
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
