"""The fastest trajectory that passes within 0.3 m of every gate: the reference time of Table II and the dashed line of Fig. 3.

The paper takes it from the planner CPC (Foehn, Romero and Scaramuzza, 2021). Here the same problem is written in CasADi and
solved with IPOPT, in some seconds: between two gates there are 12 steps of the same duration, and the solver chooses those
durations, the thrust of the rotors and the states so that the total time is the shortest one. As in the public version of
CPC, the thrust and the body rates that are allowed grow during the first 35 m.

The results are saved in replica/reference/, so this is only needed to compute them again (pip install casadi):

  python3 -m replica.time_optimal circle figure8 split_s"""
import os
import sys
import numpy as np

from .circuits import circuit
from .drone import PAPER
from .paper_model import PaperModel
from .quadrotor import g

FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'reference')
STEPS = 12                                      # between two gates
TOLERANCE = 0.3                                 # m, how close to the gates it has to pass
RAMP = 35.0                                     # m, the limits grow during this distance,
THRUST_START, OMEGA_START = 1.5, 4.5            # from 1.5 times the weight and 4.5 rad/s
SPEED_GUESS = 11.0                              # m/s, the solver starts from a flight in straight lines at this speed


def one_step():
    """Eq. 2 in CasADi, x_{k+1} = F(x_k, T_k, h), with the thrust of the rotors as the input and Runge-Kutta 4."""
    import casadi as ca
    x, T, h = ca.SX.sym('x', 13), ca.SX.sym('T', 4), ca.SX.sym('h')
    v, q_w, q_x, q_y, q_z, omega = x[3:6], x[6], x[7], x[8], x[9], x[10:13]
    a = ca.sum1(T) / PAPER.m
    J = ca.DM(PAPER.J)
    tau = ca.vertcat(ca.dot(PAPER.y, T), -ca.dot(PAPER.x, T), ca.dot(PAPER.c_tau, T))
    dx = ca.vertcat(v,
                    2 * (q_x * q_z + q_w * q_y) * a,
                    2 * (q_y * q_z - q_w * q_x) * a,
                    (1 - 2 * (q_x**2 + q_y**2)) * a - g,
                    0.5 * (-q_x * omega[0] - q_y * omega[1] - q_z * omega[2]),
                    0.5 * (q_w * omega[0] + q_y * omega[2] - q_z * omega[1]),
                    0.5 * (q_w * omega[1] - q_x * omega[2] + q_z * omega[0]),
                    0.5 * (q_w * omega[2] + q_x * omega[1] - q_y * omega[0]),
                    (tau - ca.cross(omega, J * omega)) / J)
    f = ca.Function('f', [x, T], [dx])
    k_1 = f(x, T)
    k_2 = f(x + h / 2 * k_1, T)
    k_3 = f(x + h / 2 * k_2, T)
    k_4 = f(x + h * k_3, T)
    x_k1 = x + h / 6 * (k_1 + 2 * k_2 + 2 * k_3 + k_4)
    q = x_k1[6:10] / ca.norm_2(x_k1[6:10])
    return ca.Function('F', [x, T, h], [ca.vertcat(x_k1[:6], q, x_k1[10:])])


def solve(name):
    """Returns the time, the states and if the solver has finished well."""
    import casadi as ca
    start, gates, end = circuit(name)
    points = np.vstack([start, gates[:, 0:3], end])
    stretches = len(points) - 1
    N = stretches * STEPS

    # first guess: straight lines
    length = np.linalg.norm(np.diff(points, axis=0), axis=1)
    X_guess = np.zeros((13, N + 1))
    X_guess[6] = 1.0                                            # without tilt
    travelled = np.zeros(N)                                     # distance from the start, for the limits that grow
    for i in range(stretches):
        for k in range(STEPS + 1):
            part = k / STEPS
            X_guess[0:3, i * STEPS + k] = points[i] + part * (points[i + 1] - points[i])
            X_guess[3:6, i * STEPS + k] = (points[i + 1] - points[i]) / max(length[i], 0.5) * SPEED_GUESS
            if k < STEPS:
                travelled[i * STEPS + k] = length[:i].sum() + part * length[i]
    X_guess[:, 0] = [*start, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0]      # it starts still
    T_guess = np.full((4, N), PAPER.m * g / 4)
    H_guess = np.maximum(length, 0.5) / SPEED_GUESS

    # limits
    grown = np.minimum(1.0, travelled / RAMP)
    thrust_start = THRUST_START * PAPER.m * g / 4
    T_high = thrust_start + (PAPER.T_max - thrust_start) * grown
    omega_high = OMEGA_START + (PaperModel.omega_max - OMEGA_START) * grown
    X_low, X_high = np.full((13, N + 1), -np.inf), np.full((13, N + 1), np.inf)
    X_low[2] = 0.0                                              # above the ground
    X_low[10:12, :N], X_high[10:12, :N] = -omega_high, omega_high
    X_low[12], X_high[12] = -PaperModel.omega_max, PaperModel.omega_max
    X_low[:, 0] = X_high[:, 0] = X_guess[:, 0]

    # the problem
    X, T, H = ca.MX.sym('X', 13, N + 1), ca.MX.sym('T', 4, N), ca.MX.sym('H', stretches)
    F = one_step()
    constraints = []
    for k in range(N):
        constraints.append(X[:, k + 1] - F(X[:, k], T[:, k], H[k // STEPS] / STEPS))        # = 0: it obeys Eq. 2
    for i in range(stretches):
        constraints.append(ca.sumsqr(X[0:3, (i + 1) * STEPS] - points[i + 1]))              # < tolerance^2
    total_time = ca.sum1(H) + 1e-7 * ca.sumsqr(T[:, 1:] - T[:, :-1])                        # the second term avoids sudden changes
    problem = {'x': ca.vertcat(ca.vec(X), ca.vec(T), H), 'f': total_time, 'g': ca.vertcat(*constraints)}
    solver = ca.nlpsol('solver', 'ipopt', problem, {
        'expand': True, 'print_time': 0, 'ipopt.print_level': 0, 'ipopt.sb': 'yes', 'ipopt.max_iter': 1500, 'ipopt.tol': 1e-5,
        'ipopt.acceptable_tol': 1e-4, 'ipopt.mu_strategy': 'adaptive'})

    def column(X, T, H):
        """The variables in the order of the solver."""
        return np.concatenate([X.T.ravel(), T.T.ravel(), H])
    solution = solver(x0=column(X_guess, T_guess, H_guess),
                      lbx=column(X_low, np.zeros((4, N)), np.full(stretches, 0.02)),
                      ubx=column(X_high, np.tile(T_high, (4, 1)), np.full(stretches, 3.0)),
                      lbg=0.0, ubg=np.concatenate([np.zeros(13 * N), np.full(stretches, TOLERANCE**2)]))
    numbers = np.array(solution['x']).ravel()
    states = numbers[:13 * (N + 1)].reshape(N + 1, 13)
    durations = np.repeat(numbers[-stretches:] / STEPS, STEPS)
    return np.concatenate([[0.0], np.cumsum(durations)]), states, solver.stats()['success']


def load(name):
    """The saved reference: one row per instant with t, x, y, z and speed."""
    return np.loadtxt(os.path.join(FOLDER, name + '.csv'), delimiter=',', skiprows=1)


if __name__ == '__main__':
    os.makedirs(FOLDER, exist_ok=True)
    for name in sys.argv[1:]:
        t, states, solved = solve(name)
        speed = np.linalg.norm(states[:, 3:6], axis=1)
        np.savetxt(os.path.join(FOLDER, name + '.csv'), np.column_stack([t, states[:, 0:3], speed]), fmt='%.4f', delimiter=',',
                   header='t,x,y,z,speed', comments='')
        print(f"{name}: {t[-1]:.2f} s, top speed {speed.max():.1f} m/s{'' if solved else ' (NOT SOLVED)'}")
