"""Geometry of the gates: where they are and whether the drone crosses them."""
import numpy as np

from .gates import START


class Track:
    """The gates of the circuit, W in the paper: one row per gate, (x, y, z, yaw). Gate i has its centre
    at p_gate[i] and is crossed in the direction n[i], through a square opening of side 2*half (1.5 m
    in the lab). margin shrinks the opening for the cost of the MPPI only."""
    def __init__(self, W, p_finish=START, half=0.75, margin=0.2):
        W = np.asarray(W, float)
        yaw = W[:, 3]
        zero = np.zeros(len(W))
        self.p_gate = W[:, :3].copy()
        self.n = np.stack([np.cos(yaw), np.sin(yaw), zero], axis=1)           # crossing direction
        self.lateral = np.stack([-np.sin(yaw), np.cos(yaw), zero], axis=1)    # horizontal axis of the frame
        self.N = len(W)
        self.p_finish = np.asarray(p_finish, float)
        self.half, self.half_safe = half, half - margin

    def cross(self, i_gate, p_k, p_k1, half=None):
        """Does the drone cross the gate i_gate when it moves from p_k to p_{k+1}? One row per rollout.
        Returns: passed (through the opening), outside (through the plane of the gate, but outside
        the opening) and the distance from the crossing point to the centre of the gate."""
        half = self.half_safe if half is None else half
        gates_left = i_gate < self.N
        i = np.minimum(i_gate, self.N - 1)
        p_gate, n = self.p_gate[i], self.n[i]
        d_k = np.sum((p_k - p_gate) * n, axis=1)             # signed distance to the plane of the gate:
        d_k1 = np.sum((p_k1 - p_gate) * n, axis=1)           # negative in front of it, positive behind
        crossed = gates_left & (d_k < 0) & (d_k1 >= 0)       # in front at k and behind at k+1
        s = -d_k / np.maximum(d_k1 - d_k, 1e-9)              # where the segment meets the plane (0 to 1)
        r = p_k + s[:, None] * (p_k1 - p_k) - p_gate         # crossing point, seen from the centre
        y = np.sum(r * self.lateral[i], axis=1)
        z = r[:, 2]
        inside = (np.abs(y) <= half) & (np.abs(z) <= half)
        return crossed & inside, crossed & ~inside, np.hypot(y, z)

    def target(self, i_gate):
        """p_gate of each rollout: the gate it is heading for, or the finish after the last one."""
        i = np.minimum(i_gate, self.N - 1)
        return np.where((i_gate < self.N)[:, None], self.p_gate[i], self.p_finish)

    def move_gate(self, i, offset):
        self.p_gate[i] = self.p_gate[i] + np.asarray(offset, float)
