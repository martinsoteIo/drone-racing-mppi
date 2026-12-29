"""The full quadrotor of Eq. (2) of the paper, for any drone.

State x = [p, v, q, omega, T]: position, velocity, attitude quaternion, body rates and thrust of the four rotors.
Input u = dT/dt, the derivative of the thrust of each rotor. The arrays have one row per component and one column per
sample, (17, M) and (4, M), so that all the samples are computed at once.

PAPER is the drone of the paper; that of the lab is in lab_drone.py. The paper gives the limits (Table I) but not the
mass, the inertia or the arm: those of the inertia, the arm and c_tau are of the public CPC planner
(uzh-rpg/rpg_time_optimal), and m = 1 kg is our estimate. With it the minimum-time reference takes what Table II says,
within 3 %, on the three circuits (see time_optimal.py)."""
import numpy as np

g = 9.81                              # m/s2


class Drone:
    """The values of Eq. (2) for one drone."""
    def __init__(self, m, J, x, y, c_tau, T_max, D=0.0):
        self.m, self.J = m, J                   # mass (kg) and inertia J_x, J_y, J_z (kg m2)
        self.x, self.y = x, y                   # position of each rotor in the body (m)
        self.c_tau = c_tau                      # torque / thrust of each rotor (m), with the sign of the turn it gives
        self.T_max = T_max                      # largest thrust of one rotor (N)
        self.D = D                              # drag in the plane of the rotors (1/s)


s = 0.15 / np.sqrt(2)                           # arm of 0.15 m, in an X
PAPER = Drone(m=1.0, J=(1e-3, 1e-3, 1.7e-3), x=(s, -s, -s, s), y=(s, s, -s, -s), c_tau=(0.05, -0.05, 0.05, -0.05),
              T_max=10.0)
dT_max = 10.0                                   # N/s, limit of the input (Table I)
omega_max = 10.0                                # rad/s, limit of the body rates (Table I)


def hover(p, drone=PAPER, dtype=np.float32):
    """State of the drone at rest in p."""
    return np.array([*p, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0] + [drone.m * g / 4] * 4, dtype)


def f_dyn(x, u, drone):
    """Eq. (2): the derivative of the state."""
    v_x, v_y, v_z, q_w, q_x, q_y, q_z, w_x, w_y, w_z, T_1, T_2, T_3, T_4 = x[3:]
    J_x, J_y, J_z = drone.J
    a = (T_1 + T_2 + T_3 + T_4) / drone.m                          # thrust of the four rotors, along the axis e_3
    e_x, e_y, e_z = 2 * (q_x * q_z + q_w * q_y), 2 * (q_y * q_z - q_w * q_x), 1 - 2 * (q_x * q_x + q_y * q_y)      # e_3
    tau_x = drone.y[0] * T_1 + drone.y[1] * T_2 + drone.y[2] * T_3 + drone.y[3] * T_4
    tau_y = -(drone.x[0] * T_1 + drone.x[1] * T_2 + drone.x[2] * T_3 + drone.x[3] * T_4)
    tau_z = drone.c_tau[0] * T_1 + drone.c_tau[1] * T_2 + drone.c_tau[2] * T_3 + drone.c_tau[3] * T_4
    dx = np.empty_like(x)
    dx[0], dx[1], dx[2] = v_x, v_y, v_z                            # dp = v
    dx[3], dx[4], dx[5] = e_x * a, e_y * a, e_z * a - g            # dv = g + R(q) T / m - R(q) D R(q)^T v
    if drone.D:
        v_3 = v_x * e_x + v_y * e_y + v_z * e_z
        dx[3] -= drone.D * (v_x - v_3 * e_x)
        dx[4] -= drone.D * (v_y - v_3 * e_y)
        dx[5] -= drone.D * (v_z - v_3 * e_z)
    dx[6] = 0.5 * (-q_x * w_x - q_y * w_y - q_z * w_z)             # dq = 1/2 Lambda(q) [0, omega]
    dx[7] = 0.5 * (q_w * w_x + q_y * w_z - q_z * w_y)
    dx[8] = 0.5 * (q_w * w_y - q_x * w_z + q_z * w_x)
    dx[9] = 0.5 * (q_w * w_z + q_x * w_y - q_y * w_x)
    dx[10] = (tau_x - (J_z - J_y) * w_y * w_z) / J_x               # domega = J^-1 (tau - omega x J omega)
    dx[11] = (tau_y - (J_x - J_z) * w_z * w_x) / J_y
    dx[12] = (tau_z - (J_y - J_x) * w_x * w_y) / J_z
    dx[13:] = u                                                    # dT = u
    return dx


def step(x, u, Delta_t, drone=PAPER):
    """x_{k+1} = f(x_k, u_k): Runge-Kutta 4, with the thrust of each rotor kept between 0 and T_max."""
    u = (np.clip(x[13:] + u * Delta_t, 0, drone.T_max) - x[13:]) / Delta_t
    k_1 = f_dyn(x, u, drone)
    k_2 = f_dyn(x + Delta_t / 2 * k_1, u, drone)
    k_3 = f_dyn(x + Delta_t / 2 * k_2, u, drone)
    k_4 = f_dyn(x + Delta_t * k_3, u, drone)
    x = x + Delta_t / 6 * (k_1 + 2 * k_2 + 2 * k_3 + k_4)
    x[6:10] /= np.sqrt(np.sum(x[6:10] ** 2, axis=0))
    return x
