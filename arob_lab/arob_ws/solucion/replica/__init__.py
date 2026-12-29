"""The simulations of the paper, repeated without ROS or Gazebo: its drone, with its circuits and its parameters.

  drone.py          class Drone: mass, inertia, rotors... and the values of the drone of the paper
  quadrotor.py      Eq. 2, the whole quadrotor
  paper_model.py    class PaperModel: that drone, for the rollouts of the MPPI
  circuits.py       the three circuits of Fig. 3
  simulate.py       one flight, and its numbers for Table II
  time_optimal.py   the fastest trajectory possible, the reference time of Table II; it needs casadi
  plots.py          the figures
  flight.py         class Flight: one saved flight, to show it in RViz
  markers.py        gates, drone and path for RViz
"""
