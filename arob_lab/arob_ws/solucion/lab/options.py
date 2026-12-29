"""Options of drone_race_mppi.py and drone_race_mppi_3j.py. They have the names of the paper."""
import argparse


def read_options(description, arguments=None, **defaults):
    """Reads the options of the command line. `defaults` changes the default value of some of them."""
    parser = argparse.ArgumentParser(description=description, formatter_class=argparse.RawDescriptionHelpFormatter)
    add = parser.add_argument
    add('--gates', default='gates.txt', help='circuit: gates.txt, gates_2.txt or the path of another gates file')
    add('--cost', default='progress', choices=['progress', 'tracking', 'contour', '3j'],
        help='what the MPPI minimises: gate progress (the method of the paper), tracking, contour, or the three added up')
    add('--M', type=int, default=1024, help='number of samples (default: %(default)s)')
    add('--K', type=int, default=20, help='steps of the horizon, of 0.05 s each (%(default)s)')
    add('--lambda', type=float, default=0.5, dest='lambda_', help='temperature (%(default)s)')
    add('--sigma', type=float, default=1.2, help='standard deviation of the noise, in m/s (%(default)s)')
    add('--margin', type=float, default=0.4,
        help='how far from the frame of the gate the rollouts have to pass, in m (%(default)s: half the width of the drone, 0.32, '
             'and a bit more)')
    add('--seed', type=int, default=None, help='seed of the noise, to repeat a race')
    add('--model', default='lab', choices=['lab', 'fitted'], help='drone of the rollouts: LabModel, or our first model (E9)')
    add('--ref-amax', type=float, default=1.5, help='tracking and contour: acceleration limit of the reference, in m/s2 (%(default)s)')
    add('--mu', type=float, default=64.0, help='contour: reward per metre (%(default)s)')
    add('--alpha', type=float, nargs=3, default=[1.0, 0.0001, 0.003], metavar=('GATE', 'TRACK', 'CONTOUR'),
        help='3j: weights of J_gate, J_track and J_contour (%(default)s)')
    add('--move-gate', type=int, default=0, help='number of the gate that moves during the race (0: none)')
    add('--move-by', type=float, nargs=3, default=[0.0, 1.0, 0.0], metavar=('X', 'Y', 'Z'), help='how much it moves (m)')
    add('--move-at', type=float, default=1.0, help='when it moves, in seconds of race (%(default)s)')
    add('--time-limit', type=float, default=60.0, help='the race ends then, finished or not, in s (%(default)s)')
    add('--out', default=None, help='saves the race in <out>.json (summary) and <out>.csv (one row per command)')
    parser.set_defaults(**defaults)
    return parser.parse_args(arguments)
