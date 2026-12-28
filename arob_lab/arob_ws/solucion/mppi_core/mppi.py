"""The method: MPPI with the gate progress cost, as in Zhao, Guan and Li (ICRA 2026). It only needs the
gates: there is no reference trajectory. The notation is that of the paper:

  M, K              number of samples and horizon (steps)
  Delta_t           time step
  lambda_           temperature (lambda is a reserved word in Python)
  Sigma             covariance of the noise
  x = [p, v]        state (the paper also has the attitude q and the body rates omega)
  u                 input: here the velocity command, in the paper the thrust derivative of each rotor
  U_star            nominal input sequence U*
  delta_U, U_m      perturbations and candidate sequences, one per sample (Eq. 3)
  J                 cost of each sample; J_gate is the gate progress (Eq. 6)
  w                 weight of each sample (Eq. 4)
  p_gate            gate that each rollout is heading for

A name that ends in _k is the value at step k of the horizon, and _k1 the value at step k+1.
Not in the paper, added by us: beta, w_miss, w_z, z_min and R_Delta_u."""
import math
import numpy as np

from .model import step_model


class MPPI:
    def __init__(self, track, M=1024, K=30, Delta_t=0.05, lambda_=0.5, sigma=1.2, tau=1.0, a_max=1.5,
                 v_max=3.0, w_miss=200.0, w_z=200.0, z_min=0.3, R_Delta_u=0.05, beta=0.8, seed=None):
        self.track = track
        self.M, self.K, self.Delta_t, self.lambda_ = M, K, Delta_t, lambda_
        self.Sigma = sigma ** 2 * np.eye(3)
        self.tau, self.a_max, self.v_max = tau, a_max, v_max        # model of the drone and input limit
        self.w_miss, self.w_z, self.z_min, self.R_Delta_u, self.beta = w_miss, w_z, z_min, R_Delta_u, beta
        self.rng = np.random.default_rng(seed)
        self.U_star = np.zeros((K, 3))
        self.u_prev = np.zeros(3)        # input applied in the previous iteration
        self.best_path = None
        self.n_eff = float(M)            # effective number of samples

    def control(self, p_0, v_0, i_gate, t=0.0):
        """One iteration (Algorithm 1) from the state x_0 = [p_0, v_0], heading for the gate i_gate.
        Returns the input u_0 to apply."""
        U_m = self.U_star + self.sample_delta_U()                           # Eq. 3
        norm = np.linalg.norm(U_m, axis=2, keepdims=True)
        U_m = U_m * np.minimum(1.0, self.v_max / np.maximum(norm, 1e-9))    # input limit

        J, p_m = self.rollout(p_0, v_0, i_gate, t, U_m)

        w = np.exp(-(J - J.min()) / self.lambda_)                           # Eq. 4 (J.min() cancels out)
        w = w / np.sum(w)
        self.U_star = np.sum(w[:, None, None] * U_m, axis=0)                # Eq. 5

        self.n_eff = float(1.0 / np.sum(w ** 2))
        self.best_path = p_m[int(np.argmin(J))]
        u_0 = self.U_star[0].copy()
        self.U_star = np.vstack([self.U_star[1:], self.U_star[-1:]])        # shifted for the next iteration
        self.u_prev = u_0
        return u_0

    def sample_delta_U(self):
        """Perturbations of Eq. 3, delta_u ~ N(0, Sigma). They are correlated along the horizon (beta) so
        that the velocity commands are smooth, and the first one is zero to keep U* as a candidate."""
        noise = self.rng.normal(0.0, np.sqrt(np.diag(self.Sigma)), (self.M, self.K, 3))
        delta_U = np.empty_like(noise)
        delta_U[:, 0] = noise[:, 0]
        for k in range(1, self.K):
            delta_U[:, k] = self.beta * delta_U[:, k - 1] + math.sqrt(1 - self.beta ** 2) * noise[:, k]
        delta_U[0] = 0.0
        return delta_U

    def rollout(self, p_0, v_0, i_0, t, U_m):
        """Simulates every candidate from x_0 with the model and adds up its cost. Returns the costs J (M)
        and the predicted positions (M, K+1, 3). i_k is where each rollout has got to: here, the gate
        it is heading for."""
        p_k = np.repeat(p_0[None], self.M, axis=0)
        v_k = np.repeat(v_0[None], self.M, axis=0)
        i_k = np.full(self.M, i_0)
        J = np.zeros(self.M)
        p_m = np.empty((self.M, self.K + 1, 3))
        p_m[:, 0] = p_k
        for k in range(self.K):
            u_k = U_m[:, k]
            p_k1, v_k1 = step_model(p_k, v_k, u_k, self.Delta_t, self.tau, self.a_max)   # x_{k+1} = f(x_k, u_k)
            J_k, i_k = self.step_cost(p_k, p_k1, v_k1, t + (k + 1) * self.Delta_t, i_k)
            J += J_k
            J += self.w_z * (p_k1[:, 2] < self.z_min)                                    # stay above the ground
            if k == 0:                                                                   # no sudden changes of input
                J += self.R_Delta_u * np.sum((u_k - self.u_prev) ** 2, axis=1)
            p_k, v_k = p_k1, v_k1
            p_m[:, k + 1] = p_k
        return J, p_m

    def J_gate(self, p_k, p_k1, v_k1, t_k1, i_gate):
        """Gate progress, Eq. 6: how much closer to p_gate each rollout is after the step. A rollout that
        passes its gate heads for the next one. Without Q_near (Eq. 7), which made local minima here;
        w_miss penalises crossing the plane of the gate outside its frame instead."""
        p_gate = self.track.target(i_gate)
        J_k = np.sum((p_k1 - p_gate) ** 2, axis=1) - np.sum((p_k - p_gate) ** 2, axis=1)
        passed, outside, _ = self.track.cross(i_gate, p_k, p_k1)
        return J_k + self.w_miss * outside, i_gate + passed

    step_cost = J_gate       # the controllers of comparacion/ only change this line
