"""MPPI for drone racing in the AROB drone lab (Aerostack2 speed mode), with the three costs that
Zhao, Guan and Li (ICRA 2026) compare inside the same MPPI:

  progress  gate progress, Eq. 6 of the paper: no reference, only the gates
  tracking  follow a time-parameterised reference (minimum-snap trajectory through the gates)
  contour   contouring (MPCC style): stay close to the reference path and maximise progress on it

Pure numpy, shared by the ROS 2 node (drone_race_mppi.py) and the offline simulator
(sim_offline.py), so both run exactly the same controller and the same race logic.

  gates.py      the gates: circuits, take-off point and reading of gates files
  track.py      class Track: geometry of the gates and crossing test
  model.py      drone model of the rollouts
  min_snap.py   minimum-snap polynomials
  reference.py  class Reference: minimum-snap reference for tracking and contour
  mppi.py       class MPPI: sampling and the three costs
  race.py       class Race: gate counter, times and metrics
  options.py    options shared by the node and the simulator
"""
