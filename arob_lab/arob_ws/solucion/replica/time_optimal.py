"""Minimum-time reference: the dashed line of Fig. 3 and the first column of Table II.

The paper takes it from CPC (Foehn, Romero and Scaramuzza, 2021), which passes every waypoint within 0.3 m in the least
possible time. Here the order of the waypoints is known, so each stretch between two of them has its own free duration and
the problem is solved with CasADi and IPOPT in some seconds. Like the public CPC planner, whose default settings it takes,
the thrust and the body rates allowed grow during the first 35 m (from 1.5 times the weight and 4.5 rad/s).

  python3 -m replica.time_optimal circle figure8 split_s     writes replica/reference/*.csv (needs: pip install casadi)
"""
import os
import sys
import numpy as np

from .circuits import circuit
from .quadrotor import PAPER, g, omega_max

HERE = os.path.dirname(os.path.abspath(__file__))
TOLERANCE = 0.3                             # m, how close to the waypoints it has to pass
RAMP, TWR_START, OMEGA_START = 35.0, 1.5, 4.5


def model():
    """Eq. (2) in CasADi, with the thrust of each rotor as the input."""
    import casadi as ca
    x, T = ca.SX.sym('x', 13), ca.SX.sym('T', 4)
    v, q_w, q_x, q_y, q_z, w = x[3:6], x[6], x[7], x[8], x[9], x[10:13]
    a = ca.sum1(T) / PAPER.m
    J = ca.DM(PAPER.J)
    tau = ca.DM([PAPER.y, [-x_i for x_i in PAPER.x], PAPER.c_tau]) @ T
    dx = ca.vertcat(v, 2 * (q_x * q_z + q_w * q_y) * a, 2 * (q_y * q_z - q_w * q_x) * a, (1 - 2 * (q_x**2 + q_y**2)) * a - g,
                    0.5 * (-q_x * w[0] - q_y * w[1] - q_z * w[2]), 0.5 * (q_w * w[0] + q_y * w[2] - q_z * w[1]),
                    0.5 * (q_w * w[1] - q_x * w[2] + q_z * w[0]), 0.5 * (q_w * w[2] + q_x * w[1] - q_y * w[0]),
                    (tau - ca.cross(w, J * w)) / J)
    f, h = ca.Function('f', [x, T], [dx]), ca.SX.sym('h')
    k_1 = f(x, T)
    k_2 = f(x + h / 2 * k_1, T)
    k_3 = f(x + h / 2 * k_2, T)
    k_4 = f(x + h * k_3, T)
    x_k1 = x + h / 6 * (k_1 + 2 * k_2 + 2 * k_3 + k_4)
    q = x_k1[6:10] / ca.norm_2(x_k1[6:10])                      # the attitude stays a unit quaternion
    return ca.Function('F', [x, T, h], [ca.vertcat(x_k1[:6], q, x_k1[10:])])


def solve(name, nodes=12, ramp=True, speed_0=11.0):
    """Minimum time from hover through all the waypoints. nodes is the number of steps between two of them."""
    import casadi as ca
    start, W, end = circuit(name)
    P = np.vstack([start, W[:, :3], end])                        # waypoints, with the start and the end point
    S, N = len(P) - 1, (len(P) - 1) * nodes                      # stretches and steps
    X, T, H = ca.MX.sym('X', 13, N + 1), ca.MX.sym('T', 4, N), ca.MX.sym('H', S)
    h = ca.vec(ca.repmat(H.T, nodes, 1)).T / nodes
    dynamics = ca.vec(X[:, 1:] - model().map(N)(X[:, :-1], T, h))
    distance2 = ca.vertcat(*[ca.sumsqr(X[:3, (s + 1) * nodes] - P[s + 1]) for s in range(S)])
    # limits, and a straight flight at speed_0 as the first guess
    length = np.linalg.norm(np.diff(P, axis=0), axis=1)
    X_0, along = np.zeros((13, N + 1)), np.zeros(N)
    X_0[6] = 1
    for s in range(S):
        f = np.arange(nodes + 1) / nodes
        X_0[:3, s * nodes:(s + 1) * nodes + 1] = P[s][:, None] + (P[s + 1] - P[s])[:, None] * f
        X_0[3:6, s * nodes:(s + 1) * nodes + 1] = ((P[s + 1] - P[s]) / max(length[s], 0.5) * speed_0)[:, None]
        along[s * nodes:(s + 1) * nodes] = length[:s].sum() + length[s] * f[:-1]
    r = np.minimum(1.0, along / RAMP) if ramp else np.ones(N)
    T_start = TWR_START * PAPER.m * g / 4
    T_hi = T_start + (PAPER.T_max - T_start) * r
    omega_hi = OMEGA_START + (omega_max - OMEGA_START) * r
    lo, hi = np.full((13, N + 1), -np.inf), np.full((13, N + 1), np.inf)
    lo[2] = 0.0
    lo[10:12, :-1], hi[10:12, :-1] = -omega_hi, omega_hi
    lo[12], hi[12] = -omega_max, omega_max
    lo[:, 0] = hi[:, 0] = X_0[:, 0] = [*start, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0]
    problem = dict(x=ca.vertcat(ca.vec(X), ca.vec(T), H), g=ca.vertcat(dynamics, distance2),
                   f=ca.sum1(H) + 1e-7 * ca.sumsqr(T[:, 1:] - T[:, :-1]))
    solver = ca.nlpsol('solver', 'ipopt', problem, {
        'print_time': 0, 'ipopt.print_level': 0, 'ipopt.sb': 'yes', 'ipopt.max_iter': 1500, 'ipopt.tol': 1e-5,
        'ipopt.acceptable_tol': 1e-4, 'ipopt.mu_strategy': 'adaptive'})
    flat = lambda A: A.T.ravel()
    sol = solver(x0=np.concatenate([flat(X_0), np.full(4 * N, PAPER.m * g / 4), np.maximum(length, 0.5) / speed_0]),
                 lbx=np.concatenate([flat(lo), np.zeros(4 * N), np.full(S, 0.02)]),
                 ubx=np.concatenate([flat(hi), np.repeat(T_hi, 4), np.full(S, 3.0)]),
                 lbg=0.0, ubg=np.concatenate([np.zeros(13 * N), np.full(S, TOLERANCE**2)]))
    z = np.array(sol['x']).ravel()
    X, H = z[:13 * (N + 1)].reshape(-1, 13), z[-S:]
    t = np.concatenate([[0], np.cumsum(np.repeat(H / nodes, nodes))])
    return t, X, z[13 * (N + 1):-S].reshape(-1, 4), solver.stats()['success']


def load(name):
    """t, x, y, z and speed of the reference saved with the repository."""
    return np.loadtxt(os.path.join(HERE, 'reference', name + '.csv'), delimiter=',', skiprows=1)


if __name__ == '__main__':
    os.makedirs(os.path.join(HERE, 'reference'), exist_ok=True)
    for name in sys.argv[1:] or ['circle', 'figure8']:
        t, X, T, ok = solve(name)
        table = np.column_stack([t, X[:, :3], np.linalg.norm(X[:, 3:6], axis=1)])
        np.savetxt(os.path.join(HERE, 'reference', name + '.csv'), table, fmt='%.4f', delimiter=',',
                   header='t,x,y,z,speed', comments='')
        no_ramp = solve(name, ramp=False)[0][-1]
        print(f"{name}: {t[-1]:.2f} s ({'solved' if ok else 'NOT SOLVED'}), top speed {table[:, 4].max():.1f} m/s; "
              f'without the ramp {no_ramp:.2f} s')
