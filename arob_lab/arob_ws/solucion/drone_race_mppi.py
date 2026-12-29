#!/usr/bin/env python3
"""Drone race with the MPPI of the paper, in Gazebo with Aerostack2. The simulation has to be running (entorno.sh).

  python3 drone_race_mppi.py                       gate progress, the method of the paper, on gates.txt
  python3 drone_race_mppi.py --gates gates_2.txt   on the other circuit
  python3 drone_race_mppi.py --cost tracking       one of its rivals: tracking or contour
"""
import rclpy

from lab.mppi_race import MPPIRace
from lab.options import read_options


def main(description=__doc__, **defaults):
    options = read_options(description, **defaults)
    rclpy.init()
    race = MPPIRace(options)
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
