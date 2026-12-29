"""One flight of the replica: the MPPI and the drone share the model of Eq. (2) and the step of 0.03 s, as in the paper."""
import numpy as np

from mppi_core.track import Track
from .circuits import HALF, circuit
from .mppi_quad import MPPIQuad
from .quadrotor import hover, omega_max, step

END_RADIUS = 2.0        # m: the flights of Fig. 3 (c, f) stop at about this distance from the end point


def simulate(name, seed=1, opening=0.5, t_max=30.0, w_miss=0.0, **options):
    """Three laps from hover. opening is how close to the centre of the gate (m) a rollout has to cross it to head
    for the next one. Returns the metrics of Table II and the states, one row every Delta_t."""
    start, W, end = circuit(name)
    track = Track(W, p_finish=end, half=HALF, margin=HALF - opening)
    mppi = MPPIQuad(track, seed=seed, w_miss=w_miss, **options)
    x, i_gate, finished = hover(start), 0, False
    X, crossed = [x], []
    while not finished and len(X) * mppi.Delta_t < t_max:
        u = mppi.control(x, i_gate)
        x_k1 = step(x[:, None], u[:, None], mppi.Delta_t)[:, 0]
        if i_gate < track.N:
            passed, _, _ = track.cross(np.array([i_gate]), x[None, :3], x_k1[None, :3], half=HALF)
            if passed[0]:
                crossed.append(len(X))
                i_gate += 1
        x = x_k1
        X.append(x)
        finished = i_gate == track.N and np.linalg.norm(x[:3] - end) < END_RADIUS
        if x[2] < 0 or not np.isfinite(x).all():
            break
    X = np.array(X)
    # waypoint distance: from each gate to the closest state, between the crossings of the gates before and after it
    k = [0] + crossed + [len(X)]
    dist = [float(np.linalg.norm(X[k[i]:k[i + 2], :3] - W[i, :3], axis=1).min()) for i in range(len(crossed))]
    speed = np.linalg.norm(X[:, 3:6], axis=1)
    return dict(track=name, seed=seed, ok=bool(finished), time=round((len(X) - 1) * mppi.Delta_t, 2), gates=i_gate, n_gates=track.N,
                waypoint=round(float(np.mean(dist)), 3) if dist else None, waypoint_max=round(max(dist), 2) if dist else None,
                speed_max=round(float(speed.max()), 1), speed_mean=round(float(speed.mean()), 1),
                z=[round(float(X[:, 2].min()), 2), round(float(X[:, 2].max()), 2)],
                omega_over=round(float(np.mean(np.abs(X[:, 10:13]).max(axis=1) > omega_max * 1.01)), 3)), X
