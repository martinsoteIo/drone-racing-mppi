"""Eq. 2 of the paper: the whole quadrotor.

  x   state, 17 numbers: position p (3), velocity v (3), attitude q (4), body rates omega (3) and thrust T of the rotors (4)
  u   input, 4 numbers: dT/dt, how fast the thrust of each rotor changes

x and u have one row per number, and they can have one column per sample, to compute many drones at the same time."""
import numpy as np

g = 9.81                                        # m/s2


def hover(p, drone):
    """State of a drone that is still in p."""
    return np.array([*p, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0] + [drone.m * g / 4] * 4)


def f_dyn(x, u, drone):
    """dx/dt = f(x, u)."""
    _, _, _, v_x, v_y, v_z, q_w, q_x, q_y, q_z, w_x, w_y, w_z, T_1, T_2, T_3, T_4 = x
    J_x, J_y, J_z = drone.J
    # e_3, the direction of the thrust: the third column of R(q)
    e_x = 2 * (q_x * q_z + q_w * q_y)
    e_y = 2 * (q_y * q_z - q_w * q_x)
    e_z = 1 - 2 * (q_x * q_x + q_y * q_y)
    # thrust and torques of the four rotors
    thrust = T_1 + T_2 + T_3 + T_4
    tau_x = drone.y[0] * T_1 + drone.y[1] * T_2 + drone.y[2] * T_3 + drone.y[3] * T_4
    tau_y = -(drone.x[0] * T_1 + drone.x[1] * T_2 + drone.x[2] * T_3 + drone.x[3] * T_4)
    tau_z = drone.c_tau[0] * T_1 + drone.c_tau[1] * T_2 + drone.c_tau[2] * T_3 + drone.c_tau[3] * T_4
    # drag: the velocity in the plane of the rotors
    v_3 = v_x * e_x + v_y * e_y + v_z * e_z

    dx = np.empty(x.shape, x.dtype)
    dx[0] = v_x                                                                 # dp = v
    dx[1] = v_y
    dx[2] = v_z
    dx[3] = e_x * thrust / drone.m - drone.D * (v_x - v_3 * e_x)                # dv = R(q) T / m - drag + g
    dx[4] = e_y * thrust / drone.m - drone.D * (v_y - v_3 * e_y)
    dx[5] = e_z * thrust / drone.m - drone.D * (v_z - v_3 * e_z) - g
    dx[6] = 0.5 * (-q_x * w_x - q_y * w_y - q_z * w_z)                          # dq = 1/2 q * [0, omega]
    dx[7] = 0.5 * (q_w * w_x + q_y * w_z - q_z * w_y)
    dx[8] = 0.5 * (q_w * w_y - q_x * w_z + q_z * w_x)
    dx[9] = 0.5 * (q_w * w_z + q_x * w_y - q_y * w_x)
    dx[10] = (tau_x - (J_z - J_y) * w_y * w_z) / J_x                            # J domega = tau - omega x J omega
    dx[11] = (tau_y - (J_x - J_z) * w_z * w_x) / J_y
    dx[12] = (tau_z - (J_y - J_x) * w_x * w_y) / J_z
    dx[13:17] = u                                                               # dT = u
    return dx


def step(x, u, Delta_t, drone):
    """The state after Delta_t (Runge-Kutta 4). The thrust of each rotor stays between 0 and T_max."""
    T = x[13:17]
    u = (np.clip(T + u * Delta_t, 0, drone.T_max) - T) / Delta_t
    k_1 = f_dyn(x, u, drone)
    k_2 = f_dyn(x + Delta_t / 2 * k_1, u, drone)
    k_3 = f_dyn(x + Delta_t / 2 * k_2, u, drone)
    k_4 = f_dyn(x + Delta_t * k_3, u, drone)
    x = x + Delta_t / 6 * (k_1 + 2 * k_2 + 2 * k_3 + k_4)
    x[6:10] = x[6:10] / np.sqrt(np.sum(x[6:10]**2, axis=0))                     # the attitude is a unit quaternion
    return x
