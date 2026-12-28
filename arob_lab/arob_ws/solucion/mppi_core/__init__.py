"""The method of Zhao, Guan and Li (ICRA 2026) for drone racing: MPPI with a gate progress cost, which only
needs the gates. Pure numpy, shared by the ROS 2 node (drone_race_mppi.py) and the offline simulator
(sim_offline.py), so both run exactly the same controller and the same race logic.

  gates.py      the gates: circuits, take-off point and reading of gates files
  track.py      class Track: geometry of the gates and crossing test
  model.py      drone model of the rollouts
  mppi.py       class MPPI: the controller, with the gate progress cost
  race.py       class Race: gate counter, times and metrics
  options.py    options shared by the node and the simulator

The controllers that use a reference trajectory are in comparacion/, only to compare them with this one.
"""
