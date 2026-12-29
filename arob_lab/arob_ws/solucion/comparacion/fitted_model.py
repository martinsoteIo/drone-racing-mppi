"""class FittedModel: our first model of the drone, fitted to what it did in Gazebo. Experiment E9 compares it with LabModel."""
import numpy as np

from lab.lab_model import LabModel


class FittedModel(LabModel):
    """The velocity goes to the command with a time constant tau and a limit of acceleration, the same in every direction.
    It does not know that the drone has to tilt."""
    tau = 1.0                               # s
    a_max = 1.5                             # m/s2

    def step(self, x_k, u_k, Delta_t):
        p_k, v_k, a_k = np.split(x_k, 3, axis=-1)
        a_k1 = (u_k - v_k) / self.tau
        size = np.linalg.norm(a_k1, axis=-1, keepdims=True)
        a_k1 = a_k1 * np.minimum(1.0, self.a_max / np.maximum(size, 1e-9))
        v_k1 = v_k + a_k1 * Delta_t
        p_k1 = p_k + v_k1 * Delta_t
        return np.concatenate([p_k1, v_k1, a_k1], axis=-1)
