#!/usr/bin/env python3
"""Tables and figures of the experiments, from the files that run_experiments.py has saved.

  python3 analyze.py               reads results/ and writes there tables.md and the figures
  python3 analyze.py resultados    the same with our results
"""
import os
import sys

from experimentos.figures import draw_all
from experimentos.results import read_all
from experimentos.tables import write_tables

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    folder = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'results')
    flown = read_all(folder)
    if not flown:
        sys.exit(f'There are no races in {folder}. Fly them with run_experiments.py')
    write_tables(flown, os.path.join(folder, 'tables.md'))
    draw_all(flown, folder)
    print(f"{', '.join(flown)}: tables.md and the figures are in {folder}")


if __name__ == '__main__':
    main()
