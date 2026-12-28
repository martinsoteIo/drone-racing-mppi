"""MPPI for drone racing in the AROB drone lab (Aerostack2 speed mode), with the three costs that
Zhao, Guan and Li (ICRA 2026) compare inside the same MPPI:

  progress  gate progress, Eq. 6 of the paper: no reference, only the gates
  tracking  follow a time-parameterised reference (minimum-snap trajectory through the gates)
  contour   contouring (MPCC style): stay close to the reference path and maximise progress on it

Pure numpy, shared by the ROS 2 node (drone_race_mppi.py) and the offline simulator
(sim_offline.py), so both run exactly the same controller and the same race logic."""
import math
import os
import numpy as np

# Gate lists of the lab (data/gates.txt and data/gates_2.txt): x y z yaw. Used offline only.
GATES = {
    'gates.txt':   [(0, 2, 2, 1.5708), (4, 3, 4, 0.0), (4, -2, 2, -1.10), (1, -4, 4, 2.5)],
    'gates_2.txt': [(0, 1, 2, 1.5708), (4, 2, 4, 0.0), (4, 2, 2, 3.14), (4, -2, 2, -1.10), (1, -3, 4, 1.0)],
}
START = (0.0, 0.0, 1.0)          # take-off point: start and finish of the race
# Lab workspace: /root/arob_ws inside the docker (HOME=/root), ~/arob_ws on a native Linux
# install; AROB_WS overrides both.
WS = os.environ.get('AROB_WS', os.path.expanduser('~/arob_ws'))
DATA_DIR = os.path.join(WS, 'src', 'arob_lab_drones', 'data')


def read_gates(path):
    gates = []
    with open(path) as f:
        for line in f:
            parts = line.split('#', 1)[0].replace(',', ' ').split()
            if len(parts) >= 4:
                gates.append(tuple(map(float, parts[:4])))
    return gates


# ----------------------------------------------------------------------------- gates
class Track:
    """Gates as (x, y, z, yaw); each one is crossed along its x axis through a square opening
    of side 2*half (1.5 m in the lab). margin shrinks the opening for the MPPI cost only."""
    def __init__(self, gates, finish=START, half=0.75, margin=0.2):
        g = np.asarray(gates, float)
        yaw = g[:, 3]
        self.c = g[:, :3].copy()
        self.n = np.stack([np.cos(yaw), np.sin(yaw), 0 * yaw], 1)      # crossing direction
        self.ly = np.stack([-np.sin(yaw), np.cos(yaw), 0 * yaw], 1)     # width axis of the gate
        self.N, self.half = len(g), half
        self.finish = np.asarray(finish, float)
        self.half_safe = half - margin

    def cross(self, gidx, p0, p1, half=None):
        """Per row: segment p0->p1 crosses gate gidx through the opening / through its plane
        outside the opening, and the distance of the crossing point to the centre."""
        half = self.half_safe if half is None else half
        valid = gidx < self.N
        gi = np.minimum(gidx, self.N - 1)
        c, n = self.c[gi], self.n[gi]
        s0 = np.einsum('ij,ij->i', p0 - c, n)
        s1 = np.einsum('ij,ij->i', p1 - c, n)
        through = valid & (s0 < 0) & (s1 >= 0)              # in front before, behind after
        a = -s0 / np.maximum(s1 - s0, 1e-9)
        x = p0 + a[:, None] * (p1 - p0) - c
        ey = np.einsum('ij,ij->i', x, self.ly[gi])
        ez = x[:, 2]
        inside = (np.abs(ey) <= half) & (np.abs(ez) <= half)
        return through & inside, through & ~inside, np.hypot(ey, ez)

    def target(self, gidx):
        gi = np.minimum(gidx, self.N - 1)
        return np.where((gidx < self.N)[:, None], self.c[gi], self.finish)

    def move_gate(self, i, offset):
        self.c[i] = self.c[i] + np.asarray(offset, float)


def step_model(p, v, u, dt, tau, amax):
    """Point mass whose velocity follows the command with a first-order lag (time constant tau)
    and an acceleration limit: the response of the Aerostack2 speed controller."""
    a = (u - v) / tau
    an = np.linalg.norm(a, axis=-1, keepdims=True)
    a = a * np.minimum(1.0, amax / np.maximum(an, 1e-9))
    v = v + a * dt
    return p + v * dt, v


# ----------------------------------------------------------------------------- minimum snap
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
    """Position, velocity and acceleration every dt seconds."""
    order = coef.shape[1] - 1
    tk = np.concatenate([[0.0], np.cumsum(T)])
    t = np.arange(0.0, tk[-1] + 1e-9, dt)
    j = np.clip(np.searchsorted(tk, t, side='right') - 1, 0, len(T) - 1)
    s = np.clip((t - tk[j]) / T[j], 0.0, 1.0)
    pw = np.stack([s ** k for k in range(order + 1)], 1)                        # (n_t, order+1)
    d1 = np.stack([k * s ** max(k - 1, 0) if k >= 1 else 0 * s for k in range(order + 1)], 1)
    d2 = np.stack([k * (k - 1) * s ** max(k - 2, 0) if k >= 2 else 0 * s for k in range(order + 1)], 1)
    C = coef[j]                                                                 # (n_t, order+1, 3)
    P = np.einsum('tk,tkd->td', pw, C)
    V = np.einsum('tk,tkd->td', d1, C) / T[j][:, None]
    A = np.einsum('tk,tkd->td', d2, C) / T[j][:, None] ** 2
    return t, P, V, A


class Reference:
    """Minimum-snap reference through the gates, as in lab 3: take-off point -> (a point `approach`
    metres before each gate, its centre, a point after it) -> back to the take-off point.
    Segment times start at distance / v_ref and, with optimize=True, are tuned to minimise the total
    time while every segment stays inside v_ref and a_ref (uniform time scaling keeps the shape)."""
    def __init__(self, track, v_ref=2.5, a_ref=1.2, approach=0.6, start=START, optimize=True,
                 dt=0.01, ds=0.05):
        W = [np.asarray(start, float)]
        for c, n in zip(track.c, track.n):
            W += [c - approach * n, c.copy(), c + approach * n]
        W.append(track.finish.copy())
        self.W = np.array(W)
        dist = np.linalg.norm(np.diff(self.W, axis=0), axis=1)
        T = np.maximum(dist / v_ref, 0.2)
        T[0] *= 2.0; T[-1] *= 2.0
        self.v_ref, self.a_ref, self.dt = v_ref, a_ref, dt
        T = self._fit(T)
        if optimize:
            T = self._optimise(T)
        self.T = T
        self.coef = min_snap(self.W, T)
        self.t, self.P, self.V, self.A = sample_poly(self.coef, T, dt)
        self.duration = float(self.t[-1])
        # arc-length resampling for the contouring cost and the deviation metric
        seg = np.linalg.norm(np.diff(self.P, axis=0), axis=1)
        s = np.concatenate([[0.0], np.cumsum(seg)])
        self.length = float(s[-1])
        self.ds = ds
        self.s = np.arange(0.0, self.length + 1e-9, ds)
        self.path = np.stack([np.interp(self.s, s, self.P[:, d]) for d in range(3)], 1)
        tan = np.gradient(self.path, axis=0)
        self.tangent = tan / np.maximum(np.linalg.norm(tan, axis=1, keepdims=True), 1e-9)

    def _peaks(self, T):
        _, _, V, A = sample_poly(min_snap(self.W, T), T, 0.02)
        return np.linalg.norm(V, axis=1).max(), np.linalg.norm(A, axis=1).max()

    def _fit(self, T):
        v, a = self._peaks(T)
        return T * max(v / self.v_ref, math.sqrt(a / self.a_ref))

    def _optimise(self, T, iters=8):
        best = T
        for _ in range(iters):
            improved = False
            for j in range(len(T)):
                for f in (0.8, 1.25):
                    cand = best.copy(); cand[j] *= f
                    cand = self._fit(cand)
                    if cand.sum() < best.sum() - 1e-3:
                        best, improved = cand, True
            if not improved:
                break
        return best

    def at(self, tq):
        """Reference position and velocity at time(s) tq (held at the end)."""
        i = np.clip(np.rint(np.asarray(tq) / self.dt).astype(int), 0, len(self.t) - 1)
        return self.P[i], self.V[i]

    def project(self, p, i0, back=10, ahead=80):
        """Index of the closest path point to p, searched from i0-back to i0+ahead, and its distance."""
        lo, hi = max(i0 - back, 0), min(i0 + ahead, len(self.path) - 1)
        d = np.linalg.norm(self.path[lo:hi + 1] - p, axis=1)
        j = int(np.argmin(d))
        return lo + j, float(d[j])


# ----------------------------------------------------------------------------- MPPI
COSTS = ('progress', 'tracking', 'contour')


class MPPI:
    def __init__(self, track, cost='progress', ref=None, M=1024, K=30, dt=0.05, lam=0.5, sigma=1.2,
                 tau=1.0, amax=1.5, vmax=3.0, w_miss=200.0, w_z=200.0, R=0.05, zmin=0.3, beta=0.8,
                 w_track=4.0, w_track_v=0.5, w_cont=20.0, w_prog=64.0, window=12, seed=None):
        assert cost in COSTS, cost
        if cost != 'progress' and ref is None:
            raise ValueError('the tracking and contour costs need a reference')
        self.tr, self.cost, self.ref = track, cost, ref
        self.M, self.K, self.dt, self.lam, self.sigma = M, K, dt, lam, sigma
        self.tau, self.amax, self.vmax = tau, amax, vmax
        self.w_miss, self.w_z, self.R, self.zmin, self.beta = w_miss, w_z, R, zmin, beta
        self.w_track, self.w_track_v, self.w_cont, self.w_prog = w_track, w_track_v, w_cont, w_prog
        self.window = window
        self.rng = np.random.default_rng(seed)
        self.U = np.zeros((K, 3))
        self.u_last = np.zeros(3)
        self.best_path = None
        self.i_path = 0                  # progress of the drone on the reference path (contour)
        self.n_eff = float(M)

    def costs(self, p, v, g, t, Us):
        M = Us.shape[0]
        P, V = np.repeat(p[None], M, 0), np.repeat(v[None], M, 0)
        G = np.full(M, g)
        J = np.zeros(M)
        paths = np.empty((M, self.K + 1, 3)); paths[:, 0] = P
        if self.cost == 'contour':
            I = np.full(M, self.i_path)
            last = len(self.ref.path) - 1
            win = np.arange(self.window)
            rows = np.arange(M)
        for k in range(self.K):
            u = Us[:, k]
            P1, V = step_model(P, V, u, self.dt, self.tau, self.amax)
            if self.cost == 'progress':
                tgt = self.tr.target(G)
                J += np.sum((P1 - tgt) ** 2, 1) - np.sum((P - tgt) ** 2, 1)    # Eq. 6
                ok, miss, _ = self.tr.cross(G, P, P1)
                J += self.w_miss * miss
                G = G + ok                                                     # per-state gate switch
            elif self.cost == 'tracking':
                rp, rv = self.ref.at(t + (k + 1) * self.dt)
                J += self.w_track * np.sum((P1 - rp) ** 2, 1) + self.w_track_v * np.sum((V - rv) ** 2, 1)
            else:                                                              # contour
                idx = np.minimum(I[:, None] + win, last)
                d2 = np.sum((self.ref.path[idx] - P1[:, None]) ** 2, 2)
                j = np.argmin(d2, 1)
                I1 = idx[rows, j]
                J += self.w_cont * d2[rows, j] - self.w_prog * (I1 - I) * self.ref.ds
                I = I1
            J += self.w_z * (P1[:, 2] < self.zmin)
            if k == 0:
                J += self.R * np.sum((u - self.u_last) ** 2, 1)
            P = P1
            paths[:, k + 1] = P
        return J, paths

    def control(self, p, v, g, t=0.0):
        if self.cost == 'contour':
            self.i_path = max(self.i_path, self.ref.project(p, self.i_path)[0])
        eps = self.rng.normal(0.0, self.sigma, (self.M, self.K, 3))
        noise = np.empty_like(eps)
        noise[:, 0] = eps[:, 0]
        for k in range(1, self.K):                                        # smooth perturbations
            noise[:, k] = self.beta * noise[:, k - 1] + math.sqrt(1 - self.beta ** 2) * eps[:, k]
        noise[0] = 0.0                                                    # keep the nominal sequence
        Us = self.U[None] + noise
        nrm = np.linalg.norm(Us, axis=2, keepdims=True)
        Us = Us * np.minimum(1.0, self.vmax / np.maximum(nrm, 1e-9))
        J, paths = self.costs(p, v, g, t, Us)
        w = np.exp(-(J - J.min()) / self.lam)
        w /= w.sum()
        self.n_eff = float(1.0 / np.sum(w ** 2))
        self.best_path = paths[int(np.argmin(J))]
        self.U = np.einsum('m,mkd->kd', w, Us)
        u0 = self.U[0].copy()
        self.U = np.roll(self.U, -1, 0)
        self.U[-1] = self.U[-2]
        self.u_last = u0
        return u0


# ----------------------------------------------------------------------------- race logic
class Race:
    """Gate counter, timing and metrics, shared by the ROS node and the offline simulator.
    A gate counts when the drone crosses its plane through the real opening (half = 0.75 m) coming
    from the front. Crossing the plane outside the opening is a 'miss'. With skip_on_miss the
    counter moves on after a miss (tracking and contour do not come back); without it the drone must
    come back and pass the gate (gate progress does that by itself)."""
    def __init__(self, track, ref=None, start=START, finish_radius=0.3, start_radius=0.3,
                 skip_on_miss=False, timeout=60.0, move=None):
        self.tr, self.ref = track, ref
        self.start = np.asarray(start, float)
        self.finish_radius, self.start_radius = finish_radius, start_radius
        self.skip_on_miss, self.timeout = skip_on_miss, timeout
        self.move = move                     # (gate index from 0, offset xyz, time) or None
        self.moved = False
        self.gate = 0
        self.events = []
        self.t_exit = None
        self.done = self.arrived = False
        self.t_end = None
        self.log = []
        self.i_dev = 0

    def step(self, t, p0, p1):
        """Drone moved from p0 to p1 at time t (race time)."""
        if self.done:
            return
        if self.move is not None and not self.moved and t >= self.move[2]:
            self.tr.move_gate(self.move[0], self.move[1])
            self.moved = True
            self.events.append(('moved', self.move[0] + 1, round(t, 3), None))
        if self.t_exit is None and np.linalg.norm(p1 - self.start) > self.start_radius:
            self.t_exit = t
        if self.gate < self.tr.N:
            ok, miss, err = self.tr.cross(np.array([self.gate]), p0[None], p1[None], half=self.tr.half)
            if ok[0]:
                self.events.append(('gate', self.gate + 1, round(t, 3), round(float(err[0]), 3)))
                self.gate += 1
            elif miss[0]:
                self.events.append(('miss', self.gate + 1, round(t, 3), round(float(err[0]), 3)))
                if self.skip_on_miss:
                    self.gate += 1
        if self.gate >= self.tr.N and np.linalg.norm(p1 - self.tr.finish) < self.finish_radius:
            self.done = self.arrived = True
            self.t_end = t
        elif t > self.timeout:
            self.done = True
            self.t_end = t

    def record(self, t, p, v, u, ms):
        """One row of the log per control step, with the distance to the reference path (dev)
        and to the reference point of that time (terr)."""
        dev = terr = float('nan')
        if self.ref is not None:
            self.i_dev, dev = self.ref.project(p, self.i_dev, back=40, ahead=120)
            terr = float(np.linalg.norm(p - self.ref.at(t)[0]))
        self.log.append([round(t, 3), *np.round(p, 3), *np.round(v, 3), *np.round(u, 3), self.gate,
                         round(ms, 2), round(dev, 3), round(terr, 3)])

    LOG_HEADER = ['t', 'x', 'y', 'z', 'vx', 'vy', 'vz', 'ux', 'uy', 'uz', 'gate', 'ms', 'dev', 'terr']

    def summary(self, compute_ms=(), period_ms=None, **extra):
        ev_ok = [e for e in self.events if e[0] == 'gate']
        ev_miss = [e for e in self.events if e[0] == 'miss']
        errs = [e[3] for e in ev_ok]
        ms = np.array(compute_ms, float)
        L = np.array([r[1:7] for r in self.log], float) if self.log else np.zeros((0, 6))
        dev = np.array([r[12] for r in self.log], float) if self.log else np.array([np.nan])
        terr = np.array([r[13] for r in self.log], float) if self.log else np.array([np.nan])
        speed = np.linalg.norm(L[:, 3:6], axis=1) if len(L) else np.array([np.nan])
        t_end = self.t_end if self.t_end is not None else float('nan')
        tt = np.array([r[0] for r in self.log], float)
        real_period = np.diff(tt) if len(tt) > 2 else np.array([np.nan])
        t_exit = self.t_exit if self.t_exit is not None else 0.0

        def r(x, n=3):
            x = float(x)
            return None if not np.isfinite(x) else round(x, n)
        return dict(
            ok=bool(self.arrived and len(ev_ok) == self.tr.N), arrived=bool(self.arrived),
            lap_time=r(t_end), lap_time_exit=r(t_end - t_exit), t_exit=r(t_exit),
            gates_ok=len(ev_ok), misses=len(ev_miss), n_gates=self.tr.N,
            gate_err_mean=r(np.mean(errs)) if errs else None, gate_err_max=r(np.max(errs)) if errs else None,
            v_max=r(np.nanmax(speed)) if len(L) else None, v_mean=r(np.nanmean(speed)) if len(L) else None,
            dev_mean=r(np.nanmean(dev)) if np.isfinite(dev).any() else None,
            dev_max=r(np.nanmax(dev)) if np.isfinite(dev).any() else None,
            terr_mean=r(np.nanmean(terr)) if np.isfinite(terr).any() else None,
            compute_ms_median=r(np.median(ms), 2) if len(ms) else None,
            compute_ms_p95=r(np.percentile(ms, 95), 2) if len(ms) else None,
            overrun_frac=r(np.mean(ms > period_ms)) if (len(ms) and period_ms) else None,
            control_period_median=r(np.nanmedian(real_period)), control_period_p95=r(np.nanpercentile(real_period, 95)),
            log_rows=len(self.log),
            events=self.events, **extra)


# ----------------------------------------------------------------------------- shared options
def add_args(ap):
    ap.add_argument('--gates', default=os.path.join(DATA_DIR, 'gates.txt'),
                    help='gates file (x y z yaw per line)')
    ap.add_argument('--cost', default='progress', choices=list(COSTS) + ['watch'],
                    help='progress (reference-free), tracking, contour; watch = only time another controller')
    ap.add_argument('--samples', type=int, default=1024, help='MPPI samples M')
    ap.add_argument('--horizon', type=int, default=30, help='MPPI horizon K (steps of 1/rate s)')
    ap.add_argument('--rate', type=float, default=20.0, help='control rate (Hz)')
    ap.add_argument('--lam', type=float, default=0.5, help='MPPI temperature lambda')
    ap.add_argument('--sigma', type=float, default=1.2, help='std of the velocity perturbations (m/s)')
    ap.add_argument('--tau', type=float, default=1.0, help='model: velocity time constant (s), identified')
    ap.add_argument('--amax', type=float, default=1.5, help='model: acceleration limit (m/s^2), identified')
    ap.add_argument('--vmax', type=float, default=3.0, help='speed limit of the commands (m/s)')
    ap.add_argument('--margin', type=float, default=0.2, help='safety margin inside the 1.5 m opening (m)')
    ap.add_argument('--ref-vmax', type=float, default=3.0, help='reference: speed limit (m/s)')
    ap.add_argument('--ref-amax', type=float, default=1.5, help='reference: acceleration limit (m/s^2)')
    ap.add_argument('--w-track', type=float, default=4.0)
    ap.add_argument('--w-track-v', type=float, default=0.5)
    ap.add_argument('--w-cont', type=float, default=20.0)
    ap.add_argument('--w-prog', type=float, default=64.0)
    ap.add_argument('--move-gate', type=int, default=0, help='gate (1..N) moved during the race; 0 = none')
    ap.add_argument('--move-offset', type=float, nargs=3, default=(0.0, 1.0, 0.0), metavar=('DX', 'DY', 'DZ'))
    ap.add_argument('--move-at', type=float, default=1.0, help='race time of the move (s)')
    ap.add_argument('--finish-radius', type=float, default=0.3)
    ap.add_argument('--timeout', type=float, default=60.0, help='race time limit (s)')
    ap.add_argument('--seed', type=int, default=None)
    ap.add_argument('--out', default='', help='prefix of the .json summary and .csv log')
    ap.add_argument('--tag', default='', help='label stored in the summary (experiment/run)')
    return ap


def build(args, gates):
    """Track, reference, MPPI and race logic from the options."""
    track = Track(gates, margin=args.margin)
    ref = Reference(Track(gates), v_ref=args.ref_vmax, a_ref=args.ref_amax)
    mppi = None
    if args.cost in COSTS:
        mppi = MPPI(track, cost=args.cost, ref=ref, M=args.samples, K=args.horizon, dt=1.0 / args.rate,
                    lam=args.lam, sigma=args.sigma, tau=args.tau, amax=args.amax, vmax=args.vmax,
                    w_track=args.w_track, w_track_v=args.w_track_v, w_cont=args.w_cont, w_prog=args.w_prog,
                    seed=args.seed)
    move = None
    if args.move_gate:
        move = (args.move_gate - 1, np.array(args.move_offset, float), args.move_at)
    race = Race(track, ref=ref, finish_radius=args.finish_radius, timeout=args.timeout,
                skip_on_miss=args.cost in ('tracking', 'contour', 'watch'), move=move)
    return track, ref, mppi, race


def run_info(args, gates=None):
    return dict(gates=[list(map(float, g)) for g in gates] if gates is not None else None, cost=args.cost, samples=args.samples, horizon=args.horizon, rate=args.rate, lam=args.lam,
                sigma=args.sigma, tau=args.tau, amax=args.amax, vmax=args.vmax, seed=args.seed,
                gates_file=os.path.basename(args.gates), move_gate=args.move_gate,
                move_offset=list(args.move_offset) if args.move_gate else None,
                move_at=args.move_at if args.move_gate else None, tag=args.tag,
                ref_vmax=args.ref_vmax, ref_amax=args.ref_amax)


def write_outputs(prefix, summary, log):
    import csv, json
    if not prefix:
        return
    d = os.path.dirname(prefix)
    if d:
        os.makedirs(d, exist_ok=True)
    with open(prefix + '.json', 'w') as f:
        json.dump(summary, f, indent=1)
    with open(prefix + '.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(Race.LOG_HEADER)
        w.writerows(log)
