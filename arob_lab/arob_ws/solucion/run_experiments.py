#!/usr/bin/env python3
"""Flies the experiments E1 to E9 in Gazebo, one race after another. The simulation has to be running (entorno.sh).

  python3 run_experiments.py                 all of them (about an hour)
  python3 run_experiments.py --exp E1 E2     only some
  python3 run_experiments.py --list          says what it would fly, and does not fly

Each race leaves three files in results/<experiment>/: .json (summary), .csv (log) and .log (what the program printed). The
races that are already there are not repeated: if something fails, start the simulation again and run the same command. Then,
python3 analyze.py makes the tables and the figures."""
import argparse
import json
import os
import subprocess
import sys
import time

from experimentos.experiments import EXPERIMENTS, files
from lab.race import result

HERE = os.path.dirname(os.path.abspath(__file__))


def pending(names, folder, repeat):
    """The races to fly: (file, command) of each one."""
    races = []
    for experiment in names:
        _, configurations = EXPERIMENTS[experiment]
        for config in configurations:
            if config['flown_in']:
                continue
            for number, file in enumerate(files(experiment, config), start=1):
                out = os.path.join(folder, file)
                if os.path.exists(out + '.json') and not repeat:
                    continue
                command = [sys.executable, os.path.join(HERE, config['program']), *config['options'], '--out', out]
                if config['program'] != 'drone_race_lab3.py':           # lab 3 has no random numbers
                    command += ['--seed', str(number)]
                races.append((out, command))
    return races


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--exp', nargs='+', choices=list(EXPERIMENTS), default=list(EXPERIMENTS), help='experiments to fly')
    parser.add_argument('--results', default=os.path.join(HERE, 'results'), help='folder of the results')
    parser.add_argument('--repeat', action='store_true', help='flies again the races that are already there')
    parser.add_argument('--list', action='store_true', help='only says what it would fly')
    options = parser.parse_args()

    races = pending(options.exp, options.results, options.repeat)
    print(f'{len(races)} races to fly')
    if options.list:
        for out, command in races:
            print(' ', os.path.relpath(out, options.results), ' '.join(command[1:]))
        return

    failures = 0
    for number, (out, command) in enumerate(races, start=1):
        print(f'[{number} of {len(races)}] {os.path.relpath(out, options.results)}: ', end='', flush=True)
        os.makedirs(os.path.dirname(out), exist_ok=True)
        if os.path.exists(out + '.json'):
            os.remove(out + '.json')
        with open(out + '.log', 'w') as log:
            try:
                subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, timeout=300)
            except subprocess.TimeoutExpired:
                pass
        if os.path.exists(out + '.json'):
            with open(out + '.json') as file:
                print(result(json.load(file)), flush=True)
            failures = 0
        else:
            print(f'no result, see {out}.log', flush=True)
            failures += 1
            if failures == 3:
                sys.exit('Three races without a result. Start the simulation again (bash entorno.sh restart) and run the same '
                         'command: the races that are saved are not repeated.')
        time.sleep(2)
    print('Done. Now: python3 analyze.py', options.results)


if __name__ == '__main__':
    main()
