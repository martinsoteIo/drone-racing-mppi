"""class Drone: the numbers of Eq. 2 that are different in each drone, and those of the drone of the paper.

The paper gives the limits of its drone (Table I), but not its mass, its inertia or the length of its arms. Inertia, arms and
c_tau are those of the public planner of its reference (github.com/uzh-rpg/rpg_time_optimal). The mass, 1 kg, is ours: with
it, the reference times are those of Table II with an error of 3 % at most."""
import numpy as np


class Drone:
    def __init__(self, m, J, x, y, c_tau, T_max, D=0.0):
        self.m = m                              # mass (kg)
        self.J = np.array(J)                    # inertia in the three axes (kg m2)
        self.x, self.y = np.array(x), np.array(y)       # position of each rotor (m)
        self.c_tau = np.array(c_tau)            # torque / thrust of each rotor (m); the sign says to which side it turns
        self.T_max = T_max                      # largest thrust of a rotor (N)
        self.D = D                              # drag of the rotors (1/s)


arm = 0.15 / np.sqrt(2)                         # the rotors are at 0.15 m from the centre, in an X
PAPER = Drone(m=1.0, J=[1e-3, 1e-3, 1.7e-3], x=[arm, -arm, -arm, arm], y=[arm, arm, -arm, -arm],
              c_tau=[0.05, -0.05, 0.05, -0.05], T_max=10.0)
