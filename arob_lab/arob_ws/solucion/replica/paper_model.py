"""class PaperModel: the drone of the paper for the rollouts of the MPPI. It does the same as LabModel (lab/lab_model.py), but
with the whole of Eq. 2: the input is the derivative of the thrust of each rotor."""
import numpy as np

from .drone import PAPER
from .quadrotor import step


class PaperModel:
    n_u = 4                                     # one input per rotor
    dT_max = 10.0                               # largest input (N/s), Table I
    omega_max = 10.0                            # largest body rate (rad/s), Table I
    z_min = 0.3                                 # the drone must not fly lower (m); ours

    def limit(self, U):
        return np.clip(U, -self.dT_max, self.dT_max)

    def step(self, x_k, u_k, Delta_t):
        """x_{k+1} = f(x_k, u_k), for one drone or for many, one per row. Single precision is enough, and twice as fast."""
        x = np.ascontiguousarray(x_k.T, np.float32)         # quadrotor.py wants one row per number, not per sample
        u = np.ascontiguousarray(u_k.T, np.float32)
        return step(x, u, Delta_t, PAPER).T

    def penalty(self, x):
        """Cost of turning faster than the limit and of flying too close to the ground. The paper has a cost like this one for
        the states that the drone must not reach, without its values: these are ours."""
        too_fast = np.maximum(np.abs(x[:, 10:13]) - self.omega_max, 0)
        return 10.0 * np.sum(too_fast, axis=1) + 200.0 * (x[:, 2] < self.z_min)
