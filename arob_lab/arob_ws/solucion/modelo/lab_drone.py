"""class LabDrone: the drone of the lab without simplifying anything. It is Eq. 2 of the paper (replica/quadrotor.py), the same
one that flies in the replica, with the numbers of the lab drone, its motors and its velocity controller.

Everything comes from public files: the model quadrotor_base of Aerostack2 1.1.3, and the source code of the two Gazebo
plugins that it uses, MulticopterMotorModel and MulticopterVelocityControl. Aerostack2 gives the velocity command to the
second one without changing it, because its own controller lets it pass in the speed mode."""
import numpy as np

from lab.lab_model import D, K_R, K_omega, K_v, a_max, g, m, rotation
from replica.drone import Drone
from replica.quadrotor import hover, step

MOTOR_CONSTANT = 8.54858e-6                     # thrust of a rotor (N) / square of its speed (rad/s)
SPEED_MAX = 800.0                               # of a rotor (rad/s)
TAU_UP, TAU_DOWN = 0.0125, 0.025                # time that a motor needs to go faster or slower (s)
LAB = Drone(m=m, J=[0.0259, 0.0093, 0.0344], x=[0.13, -0.13, 0.13, -0.13], y=[-0.22, 0.2, 0.22, -0.2],
            c_tau=[-0.016, -0.016, 0.016, 0.016], T_max=MOTOR_CONSTANT * SPEED_MAX**2, D=D[0])

# The torques in x, y, z and the total thrust are this matrix times the thrust of the four rotors
ROTORS = np.array([LAB.y, -LAB.x, LAB.c_tau, np.ones(4)])
TO_ROTORS = np.linalg.inv(ROTORS)


class LabDrone:
    h = 0.004                                   # step of Gazebo (s)

    def __init__(self, p, v=np.zeros(3), q=np.array([1.0, 0.0, 0.0, 0.0])):
        self.x = hover(p, LAB)                  # state of Eq. 2: p, v, q, omega and T
        self.x[3:6] = v
        self.x[6:10] = q

    def controller(self, u):
        """The velocity controller of the drone (geometric controller of T. Lee): thrust of each rotor for the velocity u."""
        v, omega = self.x[3:6], self.x[10:13]
        R = rotation(self.x[6:10])
        # acceleration that corrects the velocity error, within its limits, and holds the weight
        a = np.clip(K_v / m * (u - v), -a_max, a_max) + np.array([0.0, 0.0, g])
        # the thrust has to point in that direction, without turning in yaw: this is the attitude that it wants, R_d
        e_3 = a / np.linalg.norm(a)
        e_2 = np.cross(e_3, R[:, 0])
        e_2 = e_2 / np.linalg.norm(e_2)
        e_1 = np.cross(e_2, e_3)
        R_d = np.column_stack([e_1, e_2, e_3])
        # attitude error, and the torques that correct it
        E = 0.5 * (R_d.T @ R - R.T @ R_d)
        e_R = np.array([E[2, 1], E[0, 2], E[1, 0]])
        torque = -K_R * e_R - K_omega * omega
        thrust = m * a @ R[:, 2]
        return np.clip(TO_ROTORS @ np.array([*torque, thrust]), 0, LAB.T_max)

    def step(self, u):
        """One step of Gazebo with the velocity command u."""
        T = self.x[13:17]
        speed = np.sqrt(T / MOTOR_CONSTANT)                                     # of each motor, and the one that is asked for
        speed_d = np.sqrt(self.controller(u) / MOTOR_CONSTANT)
        tau = np.where(speed_d > speed, TAU_UP, TAU_DOWN)
        speed_k1 = speed_d + (speed - speed_d) * np.exp(-self.h / tau)
        dT = (MOTOR_CONSTANT * speed_k1**2 - T) / self.h
        self.x = step(self.x, dT, self.h, LAB)
