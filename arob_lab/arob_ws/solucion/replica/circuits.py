"""The circuits of Fig. 3. The paper does not give the coordinates of the gates. Those of the circle and the figure-8 are read
from the axes of the figure, and the Split-S is the track of the public planner of its reference (rpg_time_optimal), which
is the same one. The figure draws X upwards and Y to the right. It does not show the height: 1.5 m is ours."""
import numpy as np

LAPS = 3
Z = 1.5                                         # height of the gates of the circle and the figure-8 (m)
HALF = 1.25                                     # half of the bars of 2.5 m that are the gates in the figure (m)
UP, DOWN, LEFT, RIGHT = 0.0, np.pi, -np.pi / 2, np.pi / 2           # crossing direction in the figure, as a yaw angle

# x, y, z, yaw
CIRCLE = [(0, 5, Z, UP), (5, 0, Z, LEFT), (0, -5, Z, DOWN), (-5, 0, Z, RIGHT)]
FIGURE8 = [(-3, 6, Z, RIGHT), (0, 8, Z, UP), (3, 6, Z, LEFT), (-3, -2, Z, LEFT), (0, -4, Z, UP), (3, -2, Z, RIGHT)]
SPLIT_S = [(-1.6, -1.1, 3.6, 2.10), (6.6, 9.2, 1.0, RIGHT), (-4.0, 9.2, 1.2, -2.47), (-6.0, -4.5, 3.5, LEFT),
           (-6.0, -4.5, 0.8, RIGHT), (-0.9, 4.75, 1.2, -0.08), (6.8, -2.8, 1.2, -2.07)]

NAMES = {'circle': 'Circle', 'figure8': 'Figure-8', 'split_s': 'Split-S'}


def circuit(name):
    """Start, gates of the three laps in order, and end of the flight."""
    if name == 'circle':                        # the flight ends in the last gate
        gates = np.array(CIRCLE * LAPS)
        return np.array([-5, 3, Z]), gates[:11], gates[11, 0:3]
    if name == 'figure8':
        return np.array([0, -2, Z]), np.array(FIGURE8 * LAPS), np.array([0, -2, Z])
    if name == 'split_s':                       # as in the file of the track, the flight ends in the sixth gate of the third lap
        gates = np.array(SPLIT_S * LAPS)
        return np.array([4.5, -5.0, 1.2]), gates[:19], gates[19, 0:3]
    raise ValueError(name)
