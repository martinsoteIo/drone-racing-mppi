#!/usr/bin/env python3
"""The same race with the three costs of the paper added up: J = alpha_gate J_gate + alpha_track J_track + alpha_contour
J_contour. It is a test of our own: the paper flies with one cost at a time, to compare them.

  python3 drone_race_mppi_3j.py                        with our weights
  python3 drone_race_mppi_3j.py --alpha 1 0.001 0.01   with other weights

It uses 512 samples instead of 1024, because each iteration has to compute the three costs in less than 50 ms."""
from drone_race_mppi import main

if __name__ == '__main__':
    main(__doc__, cost='3j', M=512)
