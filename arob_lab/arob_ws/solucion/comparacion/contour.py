"""class Contour: the contouring cost of the paper, J_contour (Eq. 9), to compare gate progress with it."""
import numpy as np


class Contour:
    """Squared distance to the reference path, minus a reward for advancing along it. q_c is the weight of the distance (the
    contouring error e_c) and mu the reward per metre. The path is a list of points, one every ds metres, and theta, how far
    along it the drone is, is the index of the closest one."""

    def __init__(self, reference, q_c=20.0, mu=64.0, ahead=12):
        self.reference = reference
        self.q_c = q_c
        self.mu = mu
        self.ahead = ahead                                          # how many points ahead are searched in each step
        self.theta_drone = 0

    def start(self, x_0, i_gate, ready, M):
        """All the rollouts start from the point of the path where the drone is."""
        self.theta_drone = max(self.theta_drone, self.reference.closest(x_0[0:3], self.theta_drone))
        self.theta = np.full(M, self.theta_drone)

    def J(self, x_k, x_k1, t_k1):
        """Cost of one step, for all the rollouts."""
        p_k1 = x_k1[:, 0:3]
        path = self.reference.path
        closest = self.theta
        distance2 = np.sum((p_k1 - path[closest])**2, axis=1)
        for j in range(1, self.ahead):                              # is any of the next points closer?
            candidate = np.minimum(self.theta + j, len(path) - 1)
            candidate2 = np.sum((p_k1 - path[candidate])**2, axis=1)
            closest = np.where(candidate2 < distance2, candidate, closest)
            distance2 = np.minimum(candidate2, distance2)
        advance = (closest - self.theta) * self.reference.ds
        self.theta = closest
        return self.q_c * distance2 - self.mu * advance
