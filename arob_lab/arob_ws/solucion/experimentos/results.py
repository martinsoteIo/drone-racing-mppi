"""Reads the races that run_experiments.py has saved."""
import json
import os
import numpy as np

from .experiments import EXPERIMENTS, files


def read_races(folder, experiment, config):
    """The races of one configuration that have been flown: the summary of each one, with its log in race['log']."""
    races = []
    for file in files(experiment, config):
        path = os.path.join(folder, file)
        if os.path.exists(path + '.json'):
            with open(path + '.json') as summary:
                race = json.load(summary)
            race['log'] = np.genfromtxt(path + '.csv', delimiter=',', names=True)
            races.append(race)
    return races


def read_all(folder):
    """All the experiments: {'E1': [(configuration, races), ...], ...}, only with what has been flown."""
    flown = {}
    for experiment, (_, configurations) in EXPERIMENTS.items():
        rows = [(config, read_races(folder, experiment, config)) for config in configurations]
        rows = [(config, races) for config, races in rows if races]
        # an experiment that only has races of another one (flown_in) has not been flown, except E5, which is always like that
        if experiment == 'E5' or any(config['flown_in'] is None for config, _ in rows):
            if rows:
                flown[experiment] = rows
    return flown


def values(races, key):
    """That number of the summary in each race that has it. The lap time is only in the complete ones."""
    return [race[key] for race in races if race[key] is not None]
