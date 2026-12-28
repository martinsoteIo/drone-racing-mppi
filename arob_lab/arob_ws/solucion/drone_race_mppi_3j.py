#!/usr/bin/env python3
"""Drone race with the MPPI that adds up J_gate, J_track and J_contour (comparacion/mppi_3j.py).

It is the node of drone_race_mppi.py, with the same options, started with --cost 3j --M 512. The weights of
the three costs are --alpha GATE TRACK CONTOUR (1, 0.0001 and 0.003 if they are not given):

  python3 drone_race_mppi_3j.py --gates /root/arob_ws/src/arob_lab_drones/data/gates.txt --alpha 1 0.0001 0.003
"""
import sys

from drone_race_mppi import main

if __name__ == '__main__':
    sys.exit(main(['--cost', '3j', '--M', '512'] + sys.argv[1:]))
