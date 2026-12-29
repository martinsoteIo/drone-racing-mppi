"""class MPPI: the controller of the paper, Algorithm 1. It does not know what drone it flies or what the race is like:

  model   the drone of the rollouts. LabModel (lab/lab_model.py) in the lab, PaperModel (replica/paper_model.py) in the
          simulations of the paper
  costs   what a good flight is: a list of pairs (weight, cost). The method of the paper has only one, GateProgress

The names are those of the paper:

  M, K, Delta_t   number of samples, steps of the horizon and duration of a step (s)
  lambda_         temperature (lambda is a reserved word in Python)
  sigma           standard deviation of the noise: Sigma = sigma^2 I
  x, u            state and input of the drone
  U_star          U*, the best sequence of inputs until now
  delta_U, U_m    noise and candidate sequences, one per sample
  J, w            cost and weight of each sample

A name that ends in _k is the value in the step k of the horizon, and in _k1, the value in the step k+1.

Two things are ours, to get smooth commands in the lab. In the simulations of the paper both are zero:

  beta            how much each step of the noise looks like the one before (0: nothing, as in the paper)
  R_Delta_u       cost of changing the input suddenly, between one iteration and the next"""
import numpy as np


class MPPI:
    def __init__(self, model, costs, M, K, Delta_t, lambda_, sigma, beta=0.0, R_Delta_u=0.0, seed=None):
        self.model = model
        self.costs = costs
        self.M = M
        self.K = K
        self.Delta_t = Delta_t
        self.lambda_ = lambda_
        self.sigma = sigma
        self.beta = beta
        self.R_Delta_u = R_Delta_u
        self.random = np.random.default_rng(seed)
        self.U_star = np.zeros((K, model.n_u))                      # one row per step of the horizon
        self.u_before = np.zeros(model.n_u)                         # input of the previous iteration

    def control(self, x_0, i_gate, ready, t=0.0):
        """One iteration. The drone is in the state x_0 at the time t, heading for the gate i_gate, and ready says if it can
        already cross it (see Track.cross). Returns its input u_0."""
        U_m = self.model.limit(self.U_star + self.noise())          # Eq. 3: M candidates around U*
        J = self.rollout(x_0, i_gate, ready, t, U_m)                # the cost of each one
        w = np.exp(-(J - J.min()) / self.lambda_)                   # Eq. 4: the lower the cost, the larger the weight
        self.U_star = np.average(U_m, axis=0, weights=w)            # Eq. 5: weighted average of the candidates

        u_0 = self.U_star[0]                                        # the drone gets the first input,
        self.U_star = np.vstack([self.U_star[1:], 0 * u_0])         # and the next iteration starts from the others
        self.u_before = u_0
        return u_0

    def noise(self):
        """delta_U of Eq. 3: M samples of K steps."""
        delta_U = self.random.normal(0.0, self.sigma, (self.M, self.K, self.model.n_u))
        if self.beta > 0:
            for k in range(1, self.K):                              # a part of the step before, and the rest, new noise
                delta_U[:, k] = self.beta * delta_U[:, k - 1] + np.sqrt(1 - self.beta**2) * delta_U[:, k]
        delta_U[0] = 0.0                                            # the first candidate is U* itself
        return delta_U

    def rollout(self, x_0, i_gate, ready, t, U_m):
        """Flies the M candidates with the model, all at the same time, and adds up the cost of each one."""
        x_k = np.tile(x_0, (self.M, 1))                             # one row per sample
        J = self.R_Delta_u * np.sum((U_m[:, 0] - self.u_before)**2, axis=1)
        for alpha, cost in self.costs:
            cost.start(x_0, i_gate, ready, self.M)
        for k in range(self.K):
            x_k1 = self.model.step(x_k, U_m[:, k], self.Delta_t)    # x_{k+1} = f(x_k, u_k)
            t_k1 = t + (k + 1) * self.Delta_t
            for alpha, cost in self.costs:
                J += alpha * cost.J(x_k, x_k1, t_k1)
            J += self.model.penalty(x_k1)                           # states that the drone must not reach
            x_k = x_k1
        return J

    def predicted_path(self, x_0):
        """Where the drone would fly with U*, to draw it."""
        path = [x_0[:3]]
        x_k = x_0
        for u_k in self.U_star:
            x_k = self.model.step(x_k, u_k, self.Delta_t)
            path.append(x_k[:3])
        return path
