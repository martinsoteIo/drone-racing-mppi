"""The drone of the lab as Gazebo simulates it: Eq. (2) of the paper (replica/quadrotor.py) with the values of its model
file, its motors and the velocity controller that flies it. sim_offline.py races with it, and check_model.py compares it
with the logs of Gazebo.

Everything comes from public files: the model quadrotor_base of Aerostack2 1.1.3 (as2_gazebo_assets) and the source code of
the two Gazebo plugins that it loads, MulticopterMotorModel and MulticopterVelocityControl. Aerostack2 passes the velocity
command to the second one as it is: its speed controller is in bypass in the lab."""
import numpy as np

from mppi_core.model import D, K_R, K_omega, K_v, a_max, g, m, rotation
from replica.quadrotor import Drone, hover, step

k_F = 8.54858e-6                                # motorConstant: thrust = k_F * speed^2
SPEED_MAX = 800.0                               # rad/s, maxRotVelocity
TAU_UP, TAU_DOWN = 0.0125, 0.025                # s, lag of the motors
LAB = Drone(m=m, J=(0.0259, 0.0093, 0.0344), x=(0.13, -0.13, 0.13, -0.13), y=(-0.22, 0.2, 0.22, -0.2),
            c_tau=(-0.016, -0.016, 0.016, 0.016), T_max=k_F * SPEED_MAX**2, D=D[0])
# torque in x, y, z and total thrust that each rotor gives, and the opposite
ROTORS = np.array([LAB.y, [-x for x in LAB.x], LAB.c_tau, [1.0] * 4])
TO_ROTORS = np.linalg.inv(ROTORS)
# noise that the controller adds to the velocities that it reads
NOISE_V, BIAS_V, NOISE_OMEGA = np.array([0.1105, 0.1261, 0.00947]), np.array([0.0, 0.0, 0.05]), 0.004


class LabDrone:
    """One or more drones (N) that obey velocity commands, from rest at p. x is the state of Eq. (2), (17, N)."""
    h = 0.004                                   # s, step of Gazebo

    def __init__(self, p, seed=None, noise=True):
        p = np.atleast_2d(np.asarray(p, float))
        self.x = np.stack([hover(p_n, LAB, float) for p_n in p], axis=1)
        self.rng = np.random.default_rng(seed) if noise else None

    p = property(lambda self: self.x[:3].T)
    v = property(lambda self: self.x[3:6].T)
    q = property(lambda self: self.x[6:10])

    def controller(self, u):
        """Thrust of each rotor, (4, N), for the velocity commands u, (N, 3): the geometric controller of T. Lee."""
        v, omega = self.v, self.x[10:13].T
        if self.rng is not None:
            v = v + BIAS_V + NOISE_V * self.rng.standard_normal(v.shape)
            omega = omega + NOISE_OMEGA * self.rng.standard_normal(omega.shape)
        R = np.moveaxis(rotation(self.q), 2, 0)                                 # (N, 3, 3)
        a = np.clip(K_v / m * (u - v), -a_max, a_max) + np.array([0, 0, g])     # to correct the velocity and hold the weight
        e_3 = a / np.linalg.norm(a, axis=1, keepdims=True)                      # the drone has to point there,
        e_2 = np.cross(e_3, R[:, :, 0])                                         # without turning in yaw
        e_2 = e_2 / np.linalg.norm(e_2, axis=1, keepdims=True)
        R_d = np.stack([np.cross(e_2, e_3), e_2, e_3], axis=2)
        E = 0.5 * (np.swapaxes(R_d, 1, 2) @ R - np.swapaxes(R, 1, 2) @ R_d)
        e_R = np.stack([E[:, 2, 1], E[:, 0, 2], E[:, 1, 0]], axis=1)            # attitude error
        torque = -K_R * e_R - K_omega * omega
        thrust = m * np.sum(a * R[:, :, 2], axis=1)
        return np.clip(TO_ROTORS @ np.vstack([torque.T, thrust]), 0, LAB.T_max)

    def step(self, u):
        """One step of Gazebo with the velocity commands u, (N, 3)."""
        speed, speed_c = np.sqrt(self.x[13:] / k_F), np.sqrt(self.controller(u) / k_F)
        lag = np.exp(-self.h / np.where(speed_c > speed, TAU_UP, TAU_DOWN))
        T_k1 = k_F * (speed_c + (speed - speed_c) * lag) ** 2
        self.x = step(self.x, (T_k1 - self.x[13:]) / self.h, self.h, LAB)
