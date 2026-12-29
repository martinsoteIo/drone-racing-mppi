"""The drone of the lab, which flies in Gazebo with Aerostack2.

  gates.py            reads the gates files
  lab_model.py        class LabModel: Eq. 2 of the paper for a drone that obeys velocity commands
  delay.py            class Delay: the commands take 0.1 s to act
  controller.py       class LabController: the MPPI with that model, that delay and the cost that is asked for
  options.py          options of the programs drone_race_mppi.py and drone_race_mppi_3j.py
  race.py             class Race: referee and stopwatch
  aerostack_drone.py  class AerostackDrone: state, take-off, control modes and commands of the drone, with ROS 2
  mppi_race.py        class MPPIRace: a race of the MPPI
  lab3_race.py        class Lab3Race: a race of the lab 3 node, with the same referee
  markers.py          lines for RViz
"""
