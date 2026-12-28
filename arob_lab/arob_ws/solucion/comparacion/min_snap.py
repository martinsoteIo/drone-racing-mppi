"""Minimum-snap polynomials through a list of waypoints, to compute the reference trajectory."""
import math
import numpy as np


def _drow(order, r, s):
    """d^r/ds^r of [1, s, ..., s^order] at s."""
    row = np.zeros(order + 1)
    for k in range(r, order + 1):
        row[k] = math.factorial(k) / math.factorial(k - r) * s ** (k - r)
    return row


def _snap_Q(order=7, r=4):
    Q = np.zeros((order + 1, order + 1))
    for k in range(r, order + 1):
        for l in range(r, order + 1):
            Q[k, l] = (math.factorial(k) / math.factorial(k - r) * math.factorial(l) / math.factorial(l - r)
                       / (k + l - 2 * r + 1))
    return Q


def min_snap(W, T, order=7, cont=4):
    """Minimum-snap polynomials through waypoints W (n+1, 3) with segment durations T (n,), at rest
    at both ends and continuous up to the snap. Coefficients (n, order+1, 3) in the normalised time
    s = (t - t_j) / T_j of every segment."""
    W, T = np.asarray(W, float), np.asarray(T, float)
    n, nc = len(T), order + 1
    Q = _snap_Q(order)
    H = np.zeros((n * nc, n * nc))
    for j in range(n):
        H[j * nc:(j + 1) * nc, j * nc:(j + 1) * nc] = Q / T[j] ** 7
    H /= np.abs(H).max()
    rows, rhs = [], []

    def add(blocks, b):
        row = np.zeros(n * nc)
        for j, vec in blocks:
            row[j * nc:(j + 1) * nc] += vec
        rows.append(row); rhs.append(b)

    for j in range(n):
        add([(j, _drow(order, 0, 0.0))], W[j])
        add([(j, _drow(order, 0, 1.0))], W[j + 1])
    for r in range(1, 4):                                   # rest at the start and at the end
        add([(0, _drow(order, r, 0.0))], np.zeros(3))
        add([(n - 1, _drow(order, r, 1.0))], np.zeros(3))
    for j in range(n - 1):
        for r in range(1, cont + 1):
            add([(j, _drow(order, r, 1.0) / T[j] ** r), (j + 1, -_drow(order, r, 0.0) / T[j + 1] ** r)],
                np.zeros(3))
    A, B = np.array(rows), np.array(rhs)
    m = len(rows)
    KKT = np.zeros((n * nc + m, n * nc + m))
    KKT[:n * nc, :n * nc] = 2 * H
    KKT[:n * nc, n * nc:] = A.T
    KKT[n * nc:, :n * nc] = A
    b = np.zeros((n * nc + m, 3)); b[n * nc:] = B
    try:
        sol = np.linalg.solve(KKT, b)
    except np.linalg.LinAlgError:
        sol = np.linalg.lstsq(KKT, b, rcond=None)[0]
    return sol[:n * nc].reshape(n, nc, 3)


def sample_poly(coef, T, dt):
    """Position, velocity and acceleration every dt seconds: at each instant, the sum of the powers of
    s times the coefficients of its segment."""
    order = coef.shape[1] - 1
    tk = np.concatenate([[0.0], np.cumsum(T)])
    t = np.arange(0.0, tk[-1] + 1e-9, dt)
    j = np.clip(np.searchsorted(tk, t, side='right') - 1, 0, len(T) - 1)
    s = np.clip((t - tk[j]) / T[j], 0.0, 1.0)
    pw = np.stack([s ** k for k in range(order + 1)], 1)                        # powers of s: (n_t, order+1)
    d1 = np.stack([k * s ** max(k - 1, 0) if k >= 1 else 0 * s for k in range(order + 1)], 1)
    d2 = np.stack([k * (k - 1) * s ** max(k - 2, 0) if k >= 2 else 0 * s for k in range(order + 1)], 1)
    C = coef[j]                                                                 # coefficients: (n_t, order+1, 3)
    p = np.sum(pw[:, :, None] * C, axis=1)
    v = np.sum(d1[:, :, None] * C, axis=1) / T[j][:, None]
    a = np.sum(d2[:, :, None] * C, axis=1) / T[j][:, None] ** 2
    return t, p, v, a
