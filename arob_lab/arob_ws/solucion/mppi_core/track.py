"""class Track: where the gates are, and when the drone crosses them. This is the rule of the race: the referee (lab/race.py)
and the rollouts of the MPPI use the same one."""
import numpy as np


def dot(a, b):
    """Scalar product of a and b or, if they have several rows, of each row of a and the same row of b."""
    return np.sum(a * b, axis=-1)


class Track:
    """gates      one row per gate: x, y, z of its centre (m) and yaw, the direction in which it is crossed (rad)
    p_finish   where the race ends after the last gate
    half       half the side of the opening (m)
    margin     the rollouts have to pass at least this far from the frame (m)
    drone      half the width of the drone (m): the whole drone has to be behind a gate before it crosses it. Without this,
               a drone that comes from the other side can touch the plane of the gate and go back, and the gate would count"""

    def __init__(self, gates, p_finish, half, margin=0.0, drone=0.0):
        gates = np.array(gates, float)
        yaw, zero = gates[:, 3], np.zeros(len(gates))
        forward = np.column_stack([np.cos(yaw), np.sin(yaw), zero])         # direction in which each gate is crossed
        side = np.column_stack([-np.sin(yaw), np.cos(yaw), zero])           # horizontal axis of its frame
        self.N = len(gates)
        # The last row is the finish. It is only a point, without direction, so nobody "crosses" it
        self.p_gate = np.vstack([gates[:, 0:3], p_finish])
        self.forward = np.vstack([forward, np.zeros(3)])
        self.side = np.vstack([side, np.zeros(3)])
        self.half = half
        self.half_safe = half - margin
        self.drone = drone

    def target(self, i_gate, ready):
        """Where to go: the centre of the gate i_gate or, if the drone is not ready to cross it, a point behind it."""
        behind = self.p_gate[i_gate] - 2 * self.drone * self.forward[i_gate]
        return np.where(np.reshape(ready, (-1, 1)), self.p_gate[i_gate], behind)

    def cross(self, i_gate, ready, p_k, p_k1, half):
        """What happens when the drone goes from p_k to p_k1, heading for the gate i_gate. For one drone or for many, one per
        row. ready: has the drone already been behind this gate, so that it can cross it? Returns

          passed     it crosses the gate through the opening
          missed     it passes by outside the opening
          distance   from the crossing point to the centre of the gate
          ready      the new value: after passing, it still has to get behind the next gate"""
        from_k = p_k - self.p_gate[i_gate]                                  # both positions, seen from the centre
        from_k1 = p_k1 - self.p_gate[i_gate]
        d_k = dot(from_k, self.forward[i_gate])                             # distance to the plane of the gate:
        d_k1 = dot(from_k1, self.forward[i_gate])                           # negative behind it, positive after crossing it
        ready = ready | (d_k <= -self.drone)
        crosses = ready & (d_k < 0) & (d_k1 >= 0)

        s = -d_k / np.maximum(d_k1 - d_k, 1e-9)                             # part of the way (0 to 1) where the plane is
        y_k, y_k1 = dot(from_k, self.side[i_gate]), dot(from_k1, self.side[i_gate])
        z_k, z_k1 = from_k[..., 2], from_k1[..., 2]
        y = y_k + s * (y_k1 - y_k)                                          # crossing point, seen from the centre
        z = z_k + s * (z_k1 - z_k)
        inside = (np.abs(y) <= half) & (np.abs(z) <= half)
        passed = crosses & inside
        return passed, crosses & ~inside, np.hypot(y, z), ready & ~passed
