#!/usr/bin/env python3
"""The same race with the solution of lab 3, timed in the same way as the MPPI. The simulation has to be running.

  python3 drone_race_lab3.py                       our tuned version (practica3/drone_race.py), on gates.txt
  python3 drone_race_lab3.py --gates gates_2.txt   on the other circuit
  python3 drone_race_lab3.py --version simple      the simple version, at 0.9 m/s (that of src/arob_lab_drones)
"""
import argparse
import os
import rclpy

from lab.lab3_race import Lab3Race

HERE = os.path.dirname(os.path.abspath(__file__))
VERSIONS = {'tuned': os.path.join(HERE, 'practica3', 'drone_race.py'),
            'simple': os.path.join(HERE, '..', 'src', 'arob_lab_drones', 'arob_lab_drones', 'drone_race.py')}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--gates', default='gates.txt', help='gates.txt, gates_2.txt or the path of another gates file')
    parser.add_argument('--version', default='tuned', choices=list(VERSIONS), help='solution of lab 3 that flies')
    parser.add_argument('--time-limit', type=float, default=120.0, help='seconds, also for the planning before the race')
    parser.add_argument('--out', default=None, help='saves the race in <out>.json (summary) and <out>.csv (log)')
    options = parser.parse_args()
    options.node = os.path.abspath(VERSIONS[options.version])
    rclpy.init()
    race = Lab3Race(options)
    try:
        race.fly()
    except KeyboardInterrupt:
        pass
    finally:
        race.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
