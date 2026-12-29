"""Model of the drone, x_{k+1} = f(x_k, u_k) in Eq. 1 of the paper. It is used in the rollouts of the MPPI.

The paper flies the full quadrotor of Eq. 2 and its input u is the thrust of the rotors:

    dp = v,    dv = g + R(q) T / m - R(q) D R(q)^T v,    dq = ...,    domega = ...

In the lab the input u is a velocity command. The attitude q and the thrust T are chosen by the velocity controller that
Gazebo runs inside the drone, so that the acceleration a = g + R(q) T / m corrects the velocity error in a time tau,
within the limits a_max. The drone has to tilt to get it, and that takes a time tau_a. With all this in Eq. 2, what is
left of it is x = [p, v, a]:

    dp = v,    dv = a - D v,    da = (clip((u - v) / tau, -a_max, a_max) - a) / tau_a

Nothing here is fitted: every value is in the files of the simulated drone. check_model.py compares this model with the
logs of Gazebo, and lab_drone.py has the whole of Eq. 2 with that controller."""
import numpy as np

g = 9.81                                     # m/s^2
# The drone of the lab, from its Gazebo model (quadrotor_base.sdf.jinja of Aerostack2 1.1.3)
m = 1.525                                    # kg
K_v = 2.7                                    # velocityGain, N s/m
K_R = np.array([2.0, 3.0, 0.15])             # attitudeGain in roll, pitch and yaw, N m/rad
K_omega = np.array([0.4, 0.52, 0.18])        # angularRateGain, N m s/rad
a_max = np.array([1.0, 1.0, 2.0])            # maximumLinearAcceleration in x, y and z, m/s^2
D = np.array([0.14, 0.14, 0.0])              # drag of the rotors, 1/s: 4 * rotorDragCoefficient * 661 rad/s / m
tau_motor = 0.02                             # timeConstantUp and timeConstantDown (0.0125 and 0.025), s


class Model:
    """Eq. 2 with the velocity controller of the drone inside. delay is the time from the state that the MPPI reads to the
    moment when its command acts on the drone: the iteration, the two 50 Hz loops of Aerostack2 and the messages."""
    tau = m / K_v                                                               # 0.56 s
    tau_a = np.array([K_omega[1] / K_R[1], K_omega[0] / K_R[0], tau_motor])     # pitch for x, roll for y, rotors for z

    def __init__(self, delay=0.1):
        self.delay = delay

    def step(self, p_k, v_k, a_k, u_k, Delta_t):
        """x_{k+1} = f(x_k, u_k), for all the samples at once."""
        a_d = np.clip((u_k - v_k) / self.tau, -a_max, a_max)            # acceleration that the controller asks for
        a_k1 = a_d + (a_k - a_d) * np.exp(-Delta_t / self.tau_a)        # and the one that the drone has got
        v_k1 = v_k + (a_k1 - D * v_k) * Delta_t
        p_k1 = p_k + (v_k + v_k1) / 2 * Delta_t
        return p_k1, v_k1, a_k1


def rotation(q):
    """R(q), from the axes of the drone to those of the earth. q = (q_w, q_x, q_y, q_z)."""
    q_w, q_x, q_y, q_z = q
    return np.array([[1 - 2 * (q_y**2 + q_z**2), 2 * (q_x * q_y - q_w * q_z), 2 * (q_x * q_z + q_w * q_y)],
                     [2 * (q_x * q_y + q_w * q_z), 1 - 2 * (q_x**2 + q_z**2), 2 * (q_y * q_z - q_w * q_x)],
                     [2 * (q_x * q_z - q_w * q_y), 2 * (q_y * q_z + q_w * q_x), 1 - 2 * (q_x**2 + q_y**2)]])


def acceleration(q):
    """a_0: the acceleration that the drone already has because of its tilt, with a thrust that holds its weight."""
    e_3 = rotation(q)[:, 2]
    return g * e_3 / e_3[2] - np.array([0.0, 0.0, g])
