"""class LabModel: the drone of the lab, x_{k+1} = f(x_k, u_k), for the rollouts of the MPPI.

The paper flies the whole quadrotor of Eq. 2, and its input is the thrust of the four rotors:

    dp = v,    dv = g + R(q) T / m - R(q) D R(q)^T v,    dq = ...,    domega = ...

In the lab the input u is a velocity. Gazebo runs a controller inside the drone that chooses the attitude q and the thrust
T: it looks for the acceleration a = g + R(q) T / m that corrects the velocity error u - v in a time tau, within the limits
a_max. To get that acceleration the drone has to tilt, which takes a time tau_a. With this, what is left of Eq. 2 is

    dp = v,    dv = a - D v,    da = (clip((u - v) / tau, -a_max, a_max) - a) / tau_a

with the state x = [p, v, a], 9 numbers instead of 17. Nothing is fitted: all the values come from the files of the simulated
drone, quadrotor_base in Aerostack2 1.1.3. check_model.py compares this model with what the drone did in Gazebo."""
import numpy as np

g = 9.81                                    # m/s2
m = 1.525                                   # mass (kg)
K_v = 2.7                                   # velocityGain (N s/m)
K_R = np.array([2.0, 3.0, 0.15])            # attitudeGain in roll, pitch and yaw (N m/rad)
K_omega = np.array([0.4, 0.52, 0.18])       # angularRateGain (N m s/rad)
a_max = np.array([1.0, 1.0, 2.0])           # maximumLinearAcceleration in x, y and z (m/s2)
D = np.array([0.14, 0.14, 0.0])             # drag of the rotors (1/s): 4 * rotorDragCoefficient * 661 rad/s / m

tau = m / K_v                               # 0.56 s
tau_x = K_omega[1] / K_R[1]                 # 0.17 s, to accelerate in x the drone has to pitch
tau_y = K_omega[0] / K_R[0]                 # 0.20 s, and in y, to roll
tau_z = 0.02                                # in z it does not tilt: it is the time of the motors (timeConstantUp and Down)
tau_a = np.array([tau_x, tau_y, tau_z])


class LabModel:
    n_u = 3                                 # the input is a velocity command
    v_max = 3.0                             # largest velocity that we ask for (m/s)
    z_min = 0.3                             # the drone must not fly lower (m)

    def limit(self, U):
        """Makes the commands that are longer than v_max as long as v_max."""
        speed = np.linalg.norm(U, axis=-1, keepdims=True)
        return U * np.minimum(1.0, self.v_max / np.maximum(speed, 1e-9))

    def step(self, x_k, u_k, Delta_t):
        """x_{k+1} = f(x_k, u_k), for one drone or for many, one per row."""
        p_k, v_k, a_k = np.split(x_k, 3, axis=-1)
        a_d = np.clip((u_k - v_k) / tau, -a_max, a_max)             # acceleration that the controller asks for
        a_k1 = a_d + (a_k - a_d) * np.exp(-Delta_t / tau_a)         # acceleration that the drone gets, once it has tilted
        v_k1 = v_k + (a_k1 - D * v_k) * Delta_t
        p_k1 = p_k + (v_k + v_k1) / 2 * Delta_t
        return np.concatenate([p_k1, v_k1, a_k1], axis=-1)

    def penalty(self, x):
        """Cost of flying too close to the ground."""
        return 200.0 * (x[:, 2] < self.z_min)


def rotation(q):
    """R(q), from the axes of the drone to those of the earth. q = (q_w, q_x, q_y, q_z)."""
    q_w, q_x, q_y, q_z = q
    return np.array([[1 - 2 * (q_y**2 + q_z**2), 2 * (q_x * q_y - q_w * q_z), 2 * (q_x * q_z + q_w * q_y)],
                     [2 * (q_x * q_y + q_w * q_z), 1 - 2 * (q_x**2 + q_z**2), 2 * (q_y * q_z - q_w * q_x)],
                     [2 * (q_x * q_z - q_w * q_y), 2 * (q_y * q_z + q_w * q_x), 1 - 2 * (q_x**2 + q_y**2)]])


def acceleration(q):
    """The acceleration a that the drone has because of its tilt, when its thrust holds its weight."""
    e_3 = rotation(q)[:, 2]                 # direction of the thrust
    return g * e_3 / e_3[2] - np.array([0.0, 0.0, g])
