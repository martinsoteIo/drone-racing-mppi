"""Race logic: which gates have been crossed, the lap time and the metrics of the race."""
import numpy as np

from .gates import START


class Race:
    """Gate counter, timing and metrics, shared by the ROS node and the offline simulator.
    A gate counts when the drone crosses its plane through the real opening (half = 0.75 m) coming
    from the front. Crossing the plane outside the opening is a 'miss'. With skip_on_miss the
    counter moves on after a miss (tracking and contour do not come back); without it the drone must
    come back and pass the gate (gate progress does that by itself)."""
    def __init__(self, track, ref=None, start=START, finish_radius=0.3, start_radius=0.3,
                 skip_on_miss=False, timeout=60.0, move=None):
        self.track, self.ref = track, ref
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

    def step(self, t, p_k, p_k1):
        """The drone has moved from p_k to p_k1 at time t (race time)."""
        if self.done:
            return
        if self.move is not None and not self.moved and t >= self.move[2]:
            self.track.move_gate(self.move[0], self.move[1])
            self.moved = True
            self.events.append(('moved', self.move[0] + 1, round(t, 3), None))
        if self.t_exit is None and np.linalg.norm(p_k1 - self.start) > self.start_radius:
            self.t_exit = t
        if self.gate < self.track.N:
            ok, miss, err = self.track.cross(np.array([self.gate]), p_k[None], p_k1[None],
                                             half=self.track.half)
            if ok[0]:
                self.events.append(('gate', self.gate + 1, round(t, 3), round(float(err[0]), 3)))
                self.gate += 1
            elif miss[0]:
                self.events.append(('miss', self.gate + 1, round(t, 3), round(float(err[0]), 3)))
                if self.skip_on_miss:
                    self.gate += 1
        if self.gate >= self.track.N and np.linalg.norm(p_k1 - self.track.p_finish) < self.finish_radius:
            self.done = self.arrived = True
            self.t_end = t
        elif t > self.timeout:
            self.done = True
            self.t_end = t

    def record(self, t, p, v, u, ms):
        """One row of the log per control step. If the controller has a reference, with the distance to
        its path (dev) and to its point at that time (terr)."""
        dev = terr = float('nan')
        if self.ref is not None:
            self.i_dev, dev = self.ref.project(p, self.i_dev, back=40, ahead=120)
            terr = float(np.linalg.norm(p - self.ref.x_ref(t)[0]))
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
            ok=bool(self.arrived and len(ev_ok) == self.track.N), arrived=bool(self.arrived),
            lap_time=r(t_end), lap_time_exit=r(t_end - t_exit), t_exit=r(t_exit),
            gates_ok=len(ev_ok), misses=len(ev_miss), n_gates=self.track.N,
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
