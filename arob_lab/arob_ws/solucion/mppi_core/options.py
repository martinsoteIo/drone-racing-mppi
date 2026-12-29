"""Command-line options shared by the ROS node and the offline simulator, the objects built from them
and the files of each race."""
import csv
import json
import os
import numpy as np

from .gates import DATA_DIR
from .model import Model
from .mppi import MPPI
from .race import Race
from .track import Track

COSTS = ('progress', 'tracking', 'contour')      # those of the paper: progress is the method; the others, the comparison


def add_args(ap):
    """The options of the controller have the names of the paper. The second name of some of them is
    the one they had before, still valid (e.g. --mu and --w-prog)."""
    ap.add_argument('--gates', default=os.path.join(DATA_DIR, 'gates.txt'),
                    help='gates file (x y z yaw per line)')
    ap.add_argument('--cost', default='progress', choices=list(COSTS) + ['3j', 'watch'],
                    help='progress (reference-free), tracking, contour; 3j = the three added up; '
                         'watch = only time another controller')
    ap.add_argument('--M', '--samples', dest='M', type=int, default=1024, help='number of samples')
    ap.add_argument('--K', '--horizon', dest='K', type=int, default=20, help='horizon (steps of 1/rate s)')
    ap.add_argument('--rate', type=float, default=20.0, help='control rate (Hz); Delta_t = 1/rate')
    ap.add_argument('--lambda', '--lam', dest='lambda_', type=float, default=0.5, help='temperature')
    ap.add_argument('--sigma', type=float, default=1.2,
                    help='standard deviation of the noise (m/s): Sigma = sigma^2 I')
    ap.add_argument('--Q-p', '--w-track', dest='Q_p', type=float, default=4.0, help='tracking: weight of the position')
    ap.add_argument('--Q-v', '--w-track-v', dest='Q_v', type=float, default=0.5, help='tracking: weight of the velocity')
    ap.add_argument('--q-c', '--w-cont', dest='q_c', type=float, default=20.0, help='contour: weight of the contouring error')
    ap.add_argument('--mu', '--w-prog', dest='mu', type=float, default=64.0, help='contour: reward for progress (per metre)')
    ap.add_argument('--alpha', type=float, nargs=3, default=(1.0, 0.0001, 0.003),
                    metavar=('GATE', 'TRACK', 'CONTOUR'), help='3j: weights of J_gate, J_track and J_contour')
    ap.add_argument('--model', default='controller', choices=('controller', 'fitted'),
                    help='drone in the rollouts: controller = Eq. 2 with the velocity controller of the drone; '
                         'fitted = the first one, fitted to the logs')
    ap.add_argument('--delay', type=float, default=0.1, help='controller model: time until a command acts (s)')
    ap.add_argument('--tau', type=float, default=1.0, help='fitted model: velocity time constant (s)')
    ap.add_argument('--amax', type=float, default=1.5, help='fitted model: acceleration limit (m/s^2)')
    ap.add_argument('--vmax', type=float, default=3.0, help='speed limit of the commands (m/s)')
    ap.add_argument('--margin', type=float, default=0.2, help='safety margin inside the 1.5 m opening (m)')
    ap.add_argument('--ref-vmax', type=float, default=3.0, help='reference: speed limit (m/s)')
    ap.add_argument('--ref-amax', type=float, default=1.5, help='reference: acceleration limit (m/s^2)')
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
    """Track, reference, controller and race logic from the options. Gate progress, the method, only gets
    the gates (its reference is None): the folder comparacion/ is not even imported."""
    track = Track(gates, margin=args.margin)
    if args.model == 'fitted':
        from comparacion.fitted_model import FittedModel
        model = FittedModel(args.tau, args.amax)
    else:
        model = Model(args.delay)
    options = dict(M=args.M, K=args.K, Delta_t=1.0 / args.rate, lambda_=args.lambda_, sigma=args.sigma,
                   model=model, v_max=args.vmax, seed=args.seed)
    ref = mppi = None
    if args.cost == 'progress':
        mppi = MPPI(track, **options)
    elif args.cost in ('tracking', 'contour', '3j'):
        from comparacion.contour import MPPIContour
        from comparacion.reference import Reference
        from comparacion.tracking import MPPITracking
        ref = Reference(Track(gates), v_max=args.ref_vmax, a_max=args.ref_amax)
        if args.cost == 'tracking':
            mppi = MPPITracking(track, ref, Q_p=args.Q_p, Q_v=args.Q_v, **options)
        elif args.cost == 'contour':
            mppi = MPPIContour(track, ref, q_c=args.q_c, mu=args.mu, **options)
        else:
            from comparacion.mppi_3j import MPPI3J
            mppi = MPPI3J(track, ref, alpha=args.alpha, Q_p=args.Q_p, Q_v=args.Q_v, q_c=args.q_c, mu=args.mu,
                          **options)
    move = None
    if args.move_gate:
        move = (args.move_gate - 1, np.array(args.move_offset, float), args.move_at)
    race = Race(track, ref=ref, finish_radius=args.finish_radius, timeout=args.timeout,
                skip_on_miss=args.cost in ('tracking', 'contour', '3j', 'watch'), move=move)
    return track, ref, mppi, race


def run_info(args, gates=None):
    """Options of the race, saved in its summary (with the same keys as the races in resultados/)."""
    return dict(gates=[list(map(float, g)) for g in gates] if gates is not None else None,
                cost=args.cost, samples=args.M, horizon=args.K, rate=args.rate,
                lam=args.lambda_, sigma=args.sigma, vmax=args.vmax, seed=args.seed, model=args.model,
                **(dict(tau=args.tau, amax=args.amax) if args.model == 'fitted' else dict(delay=args.delay)),
                gates_file=os.path.basename(args.gates), move_gate=args.move_gate,
                move_offset=list(args.move_offset) if args.move_gate else None,
                move_at=args.move_at if args.move_gate else None, tag=args.tag,
                ref_vmax=args.ref_vmax, ref_amax=args.ref_amax,
                mu=args.mu if args.cost in ('contour', '3j') else None, margin=args.margin,
                alpha=list(args.alpha) if args.cost == '3j' else None)


def write_outputs(prefix, summary, log):
    """<prefix>.json with the summary and <prefix>.csv with the log."""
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
