"""One flight of the paper: three laps of a circuit with gate progress. It uses the MPPI and the cost of mppi_core/, the same
ones that fly in the lab, with the drone of the paper."""
import numpy as np

from mppi_core.gate_progress import GateProgress
from mppi_core.mppi import MPPI
from mppi_core.track import Track
from .circuits import HALF, circuit
from .drone import PAPER
from .paper_model import PaperModel
from .quadrotor import hover

DELTA_T = 0.03                                  # s, one step of the horizon and one iteration of the control (Table I)
OPENING = 0.5                                   # m, how close to the centre of the gate the rollouts have to cross it (ours)
END_RADIUS = 2.0                                # m, the flights of Fig. 3 stop at this distance from the last point


def simulate(name, seed, M=8192, K=20, lambda_=0.01, sigma=4.0, time_limit=30.0):
    """Flies from hover. Returns the numbers of Table II, and the state of the drone every 0.03 s. M, K and lambda are those of
    Table I; the paper does not give sigma (N/s)."""
    start, gates, end = circuit(name)
    track = Track(gates, end, HALF, margin=HALF - OPENING)
    model = PaperModel()
    # w_miss = 0: these flights do not need to penalise the rollouts that pass by outside the gate
    mppi = MPPI(model, [(1.0, GateProgress(track, w_miss=0.0))], M=M, K=K, Delta_t=DELTA_T, lambda_=lambda_, sigma=sigma,
                seed=seed)
    x = hover(start, PAPER)
    states = [x]
    i_gate, ready = 0, False
    crossings = []                              # when each gate was crossed, as a row of states
    finished = False
    while not finished and len(states) * DELTA_T < time_limit:
        u = mppi.control(x, i_gate, ready)
        x_k1 = model.step(x, u, DELTA_T)        # the drone obeys the same equation as the rollouts
        passed, _, _, ready = track.cross(i_gate, ready, x[0:3], x_k1[0:3], HALF)
        if passed:
            crossings.append(len(states))
            i_gate += 1
        x = x_k1
        states.append(x)
        finished = i_gate == track.N and np.linalg.norm(x[0:3] - end) < END_RADIUS
        if x[2] < 0:                            # it has hit the ground
            break
    states = np.array(states)
    speed = np.linalg.norm(states[:, 3:6], axis=1)

    # waypoint distance of Table II: how close to the centre of each gate it passes
    rows = [0] + crossings + [len(states)]
    distances = []
    for i in range(len(crossings)):
        nearby = states[rows[i]:rows[i + 2], 0:3]           # between the previous gate and the next one
        distances.append(np.linalg.norm(nearby - gates[i, 0:3], axis=1).min())
    summary = {
        'track': name,
        'seed': seed,
        'complete': bool(finished),
        'time': round((len(states) - 1) * DELTA_T, 2),
        'gates': i_gate,
        'n_gates': track.N,
        'waypoint_distance': round(float(np.mean(distances)), 3) if distances else None,
        'speed_max': round(float(speed.max()), 1),
    }
    return summary, states
