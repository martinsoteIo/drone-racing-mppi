"""The nine experiments: what each one flies.

Each configuration has a name (that of its files), a label (for the tables), the program that flies it, the options of that
program, and how many races it has. The seed of the noise is the number of the race: 1, 2, 3.

Some configurations are not flown again, because they are already in another experiment: `flown_in` says where."""
import os

CIRCUITS = ('gates', 'gates_2')
COSTS = {'progress': 'Gate progress', 'tracking': 'Tracking', 'contour': 'Contouring'}
MOVED = '--move-gate 2 --move-by 0 1 0 --move-at 1'          # gate 2 moves 1 m to the side after 1 s of race


def configuration(name, label, options, races, program='drone_race_mppi.py', flown_in=None):
    return {'name': name, 'label': label, 'options': options.split(), 'races': races, 'program': program,
            'flown_in': flown_in}


def three_costs(flown_in=None):
    """Each cost of the paper on both circuits: experiment E1, which E5 also uses."""
    return [configuration(f'{cost}_{circuit}', f'{label}, {circuit}.txt', f'--cost {cost} --gates {circuit}.txt', 3,
                          flown_in=flown_in)
            for circuit in CIRCUITS for cost, label in COSTS.items()]


def lab3(version, label, circuit):
    """The lab 3 node on one circuit. It has no random numbers, so two races are enough."""
    return configuration(f'lab3_{version}_{circuit}', f'{label}, {circuit}.txt', f'--version {version} --gates {circuit}.txt',
                         2, program='drone_race_lab3.py')


def default(label):
    """Gate progress with the default parameters on gates.txt, already flown in E1."""
    return configuration('progress_gates', label, '', 3, flown_in='E1')


EXPERIMENTS = {
    'E1': ('The three costs of the paper in the same MPPI', three_costs()),

    'E2': ('The MPPI against the controller of lab 3', [
        config for circuit in CIRCUITS for config in (
            configuration(f'progress_{circuit}', f'MPPI, gate progress, {circuit}.txt', '', 3, flown_in='E1'),
            lab3('tuned', 'Lab 3, tuned for each circuit', circuit),
            lab3('simple', 'Lab 3, constant speed of 0.9 m/s', circuit))]),

    'E3': ('Number of samples M (gate progress, gates.txt)', [
        configuration(f'M{M}', f'M = {M}', f'--M {M}', 3) for M in (128, 256, 512)]
        + [default('M = 1024 (default)')]
        + [configuration('M2048', 'M = 2048', '--M 2048', 3)]),

    'E4': ('Temperature, noise and horizon, one at a time (gate progress, gates.txt)', [
        default('Default: lambda = 0.5, sigma = 1.2, K = 20')]
        + [configuration(f'lambda{v}', f'lambda = {v}', f'--lambda {v}', 2) for v in (0.1, 0.25, 1.0, 2.0)]
        + [configuration(f'sigma{v}', f'sigma = {v}', f'--sigma {v}', 2) for v in (0.6, 0.9, 1.6, 2.4)]
        + [configuration(f'K{v}', f'K = {v}', f'--K {v}', 2) for v in (10, 30, 40, 60)]),

    'E5': ('Two circuits with the same parameters (the races of E1)', three_costs(flown_in='E1')),

    'E6': ('Gate 2 moves 1 m during the race, and nobody plans again (gates.txt)', [
        configuration(f'{cost}_moved', label, f'--cost {cost} {MOVED}', 2) for cost, label in COSTS.items()]),

    'E7': ('How fast can tracking and contouring go? (gates.txt)', [
        configuration('tracking_gates', 'Tracking, reference with a_max = 1.5 m/s2 (default)', '', 3, flown_in='E1')]
        + [configuration(f'tracking_a{a}', f'Tracking, reference with a_max = {a} m/s2', f'--cost tracking --ref-amax {a}', 2)
           for a in (2.0, 3.0)]
        + [configuration('contour_mu32', 'Contouring, mu = 32', '--cost contour --mu 32', 2),
           configuration('contour_gates', 'Contouring, mu = 64 (default)', '', 3, flown_in='E1'),
           configuration('contour_mu128', 'Contouring, mu = 128', '--cost contour --mu 128', 2)]),

    'E8': ('The three costs added up in one MPPI (M = 512)', [
        configuration(f'3j_{circuit}', f'Added up, {circuit}.txt', f'--gates {circuit}.txt', 3,
                      program='drone_race_mppi_3j.py') for circuit in CIRCUITS]
        + [configuration('3j_moved', 'Added up, gates.txt with gate 2 moving', MOVED, 2, program='drone_race_mppi_3j.py')]),

    'E9': ('The model of the drone in the rollouts (gate progress)', [
        config for circuit in CIRCUITS for config in (
            configuration(f'progress_{circuit}', f'Eq. 2 with the velocity controller, {circuit}.txt', '', 3, flown_in='E1'),
            configuration(f'fitted_{circuit}', f'First model, fitted to the logs, {circuit}.txt',
                          f'--model fitted --gates {circuit}.txt', 3))]),
}


def files(experiment, config):
    """The files of the races of a configuration, without extension: E1/progress_gates_race1, _race2, _race3."""
    folder = config['flown_in'] or experiment
    return [os.path.join(folder, f"{config['name']}_race{number}") for number in range(1, config['races'] + 1)]
