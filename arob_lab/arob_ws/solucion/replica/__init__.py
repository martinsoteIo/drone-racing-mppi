"""Replica of the simulations of the paper, without ROS or Gazebo: gate progress with the full quadrotor of Eq. (2) on
the circuits of Fig. 3. Run it with replicate_paper.py.

  quadrotor.py      Eq. (2) for any drone, and the values of the drone of the paper
  mppi_quad.py      class MPPIQuad: the MPPI of mppi_core/ with that drone
  circuits.py       the circuits of Fig. 3
  time_optimal.py   the minimum-time reference (dashed line of Fig. 3, first column of Table II); needs casadi
"""
