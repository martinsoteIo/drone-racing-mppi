"""The MPPI of the paper with its own drone, the full quadrotor of Eq. (2). It is the class MPPI of mppi_core/ with
the same gate progress cost (J_gate is inherited as it is); only the model and its input change."""
import numpy as np

from mppi_core.mppi import MPPI
from .quadrotor import dT_max, omega_max, step


class MPPIQuad(MPPI):
    """x_0 is the state of the quadrotor (17) and the input u the thrust derivative of each rotor (4). M, K, Delta_t and
    lambda_ are those of Table I. The paper does not give sigma; w_omega, w_z and z_min are its "external cost" for
    infeasible states, also without numbers there."""
    def __init__(self, track, M=8192, K=20, Delta_t=0.03, lambda_=0.01, sigma=4.0, w_omega=10.0, **options):
        super().__init__(track, M=M, K=K, Delta_t=Delta_t, lambda_=lambda_, **options)
        self.sigma, self.w_omega = sigma, w_omega
        self.U_star = np.zeros((K, 4), np.float32)

    def control(self, x_0, i_gate):
        """One iteration (Algorithm 1) from the state x_0, heading for the gate i_gate."""
        U_m = self.U_star[:, :, None] + self.sample_delta_U()               # Eq. 3
        U_m = np.clip(U_m, -dT_max, dT_max)                                 # input limit
        J = self.rollout(x_0, i_gate, U_m)
        w = np.exp(-(J - J.min()) / self.lambda_)                           # Eq. 4 (J.min() cancels out)
        w = w / np.sum(w)
        self.U_star = np.sum(w * U_m, axis=2).astype(np.float32)            # Eq. 5
        self.n_eff = float(1.0 / np.sum(w ** 2))
        u_0 = self.U_star[0].copy()
        self.U_star = np.vstack([self.U_star[1:], np.zeros((1, 4), np.float32)])     # shifted for the next iteration
        return u_0

    def sample_delta_U(self):
        """Perturbations of Eq. 3, delta_u ~ N(0, Sigma), independent in every step as in the paper."""
        delta_U = self.sigma * self.rng.standard_normal((self.K, 4, self.M), np.float32)
        delta_U[:, :, 0] = 0.0                                              # keeps U* as a candidate
        return delta_U

    def rollout(self, x_0, i_0, U_m):
        """Simulates every candidate with the quadrotor model and adds up its cost."""
        x_k = np.repeat(x_0[:, None], self.M, axis=1)
        i_k = np.full(self.M, i_0)
        J = np.zeros(self.M)
        for k in range(self.K):
            x_k1 = step(x_k, U_m[k], self.Delta_t)                                       # x_{k+1} = f(x_k, u_k)
            J_k, i_k = self.J_gate(x_k[:3].T, x_k1[:3].T, None, None, i_k)
            J += J_k
            J += self.w_omega * np.sum(np.maximum(np.abs(x_k1[10:13]) - omega_max, 0), axis=0)
            J += self.w_z * (x_k1[2] < self.z_min)                                       # stay above the ground
            x_k = x_k1
        return J
