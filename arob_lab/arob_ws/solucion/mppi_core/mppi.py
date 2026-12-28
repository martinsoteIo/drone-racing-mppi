"""The controller: MPPI as in Algorithm 1 of Zhao, Guan and Li (ICRA 2026), with the notation of the paper.

  M, K              number of samples and horizon (steps)
  Delta_t           time step
  lambda_           temperature (lambda is a reserved word in Python)
  Sigma             covariance of the noise
  x = [p, v]        state (the paper also has the attitude q and the body rates omega)
  u                 input: here the velocity command, in the paper the thrust derivative of each rotor
  U_star            nominal input sequence U*
  delta_U, U_m      perturbations and candidate sequences, one per sample (Eq. 3)
  J                 cost of each sample: J_gate (Eq. 6), J_track (Eq. 8) or J_contour (Eq. 9)
  w                 weight of each sample (Eq. 4)
  p_gate            gate that each rollout is heading for
  p_ref, v_ref      reference state x_ref, with the weights Q = diag(Q_p, Q_v)
  P_arc, theta      path of the reference and progress along it (arc length)
  e_c, q_c, mu      contouring error, its weight and the reward for progress

A name that ends in _k is the value at step k of the horizon, and _k1 the value at step k+1.
Not in the paper, added by us: beta, w_miss, w_z, z_min, R_Delta_u and window."""
import math
import numpy as np

from .model import step_model

COSTS = ('progress', 'tracking', 'contour')


class MPPI:
    def __init__(self, track, cost='progress', ref=None, M=1024, K=30, Delta_t=0.05, lambda_=0.5, sigma=1.2,
                 tau=1.0, a_max=1.5, v_max=3.0, Q_p=4.0, Q_v=0.5, q_c=20.0, mu=64.0, w_miss=200.0,
                 w_z=200.0, z_min=0.3, R_Delta_u=0.05, beta=0.8, window=12, seed=None):
        assert cost in COSTS, cost
        if cost != 'progress' and ref is None:
            raise ValueError('the tracking and contour costs need a reference')
        self.track, self.cost, self.ref = track, cost, ref
        self.M, self.K, self.Delta_t, self.lambda_ = M, K, Delta_t, lambda_
        self.Sigma = sigma ** 2 * np.eye(3)
        self.tau, self.a_max, self.v_max = tau, a_max, v_max        # model of the drone and input limit
        self.Q_p, self.Q_v = Q_p, Q_v
        self.q_c, self.mu, self.window = q_c, mu, window
        self.w_miss, self.w_z, self.z_min, self.R_Delta_u, self.beta = w_miss, w_z, z_min, R_Delta_u, beta
        self.rng = np.random.default_rng(seed)
        self.U_star = np.zeros((K, 3))
        self.u_prev = np.zeros(3)        # input applied in the previous iteration
        self.i_theta = 0                 # progress theta of the drone, as an index of P_arc
        self.best_path = None
        self.n_eff = float(M)            # effective number of samples

    def control(self, p_0, v_0, gate, t=0.0):
        """One iteration from the state x_0 = [p_0, v_0], heading for the gate number `gate`. Returns the
        input u_0 to apply."""
        if self.cost == 'contour':
            self.i_theta = max(self.i_theta, self.ref.project(p_0, self.i_theta)[0])

        U_m = self.U_star + self.sample_delta_U()                           # Eq. 3
        norm = np.linalg.norm(U_m, axis=2, keepdims=True)
        U_m = U_m * np.minimum(1.0, self.v_max / np.maximum(norm, 1e-9))    # input limit

        J, p_m = self.rollout(p_0, v_0, gate, t, U_m)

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

    def rollout(self, p_0, v_0, gate, t, U_m):
        """Simulates every candidate from x_0 with the model and adds up its cost. Returns the costs J (M)
        and the predicted positions (M, K+1, 3)."""
        p_k = np.repeat(p_0[None], self.M, axis=0)
        v_k = np.repeat(v_0[None], self.M, axis=0)
        i_gate = np.full(self.M, gate)               # gate that each rollout is heading for
        i_theta = np.full(self.M, self.i_theta)      # progress of each rollout, as an index of P_arc
        J = np.zeros(self.M)
        p_m = np.empty((self.M, self.K + 1, 3))
        p_m[:, 0] = p_k
        for k in range(self.K):
            u_k = U_m[:, k]
            p_k1, v_k1 = step_model(p_k, v_k, u_k, self.Delta_t, self.tau, self.a_max)   # x_{k+1} = f(x_k, u_k)
            if self.cost == 'progress':
                J_k, i_gate = self.J_gate(p_k, p_k1, i_gate)
            elif self.cost == 'tracking':
                J_k = self.J_track(p_k1, v_k1, t + (k + 1) * self.Delta_t)
            else:
                J_k, i_theta = self.J_contour(p_k1, i_theta)
            J += J_k
            J += self.w_z * (p_k1[:, 2] < self.z_min)                                    # stay above the ground
            if k == 0:                                                                   # no sudden changes of input
                J += self.R_Delta_u * np.sum((u_k - self.u_prev) ** 2, axis=1)
            p_k, v_k = p_k1, v_k1
            p_m[:, k + 1] = p_k
        return J, p_m

    def J_gate(self, p_k, p_k1, i_gate):
        """Gate progress, Eq. 6: how much closer to p_gate each rollout is after the step. A rollout that
        passes its gate heads for the next one. Without Q_near (Eq. 7), which made local minima here;
        w_miss penalises crossing the plane of the gate outside its frame instead."""
        p_gate = self.track.target(i_gate)
        J_k = np.sum((p_k1 - p_gate) ** 2, axis=1) - np.sum((p_k - p_gate) ** 2, axis=1)
        passed, outside, _ = self.track.cross(i_gate, p_k, p_k1)
        return J_k + self.w_miss * outside, i_gate + passed

    def J_track(self, p_k1, v_k1, t_k1):
        """Trajectory tracking, Eq. 8: squared error to the reference state x_ref of that instant."""
        p_ref, v_ref = self.ref.x_ref(t_k1)
        return (self.Q_p * np.sum((p_k1 - p_ref) ** 2, axis=1)
                + self.Q_v * np.sum((v_k1 - v_ref) ** 2, axis=1))

    def J_contour(self, p_k1, i_theta):
        """Contouring, Eq. 9: squared distance e_c to the path, minus mu for each metre of progress. The
        progress theta is the closest point of the path among the next `window` ones, so there is no
        lag error e_l, and v_theta * Delta_t is the advance Delta_theta."""
        ahead = np.minimum(i_theta[:, None] + np.arange(self.window), len(self.ref.P_arc) - 1)
        dist2 = np.sum((self.ref.P_arc[ahead] - p_k1[:, None]) ** 2, axis=2)
        closest = np.argmin(dist2, axis=1)
        sample = np.arange(self.M)
        e_c2 = dist2[sample, closest]
        i_theta_k1 = ahead[sample, closest]
        Delta_theta = (i_theta_k1 - i_theta) * self.ref.ds
        return self.q_c * e_c2 - self.mu * Delta_theta, i_theta_k1
