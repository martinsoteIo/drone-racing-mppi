"""The circuits of Fig. 3. The paper does not give the coordinates: those of the circle and the figure-8 are read from the
axes of the figure, and the Split-S is the track of the public CPC planner (uzh-rpg/rpg_time_optimal), which matches it.
The figure plots Y to the right and X upwards; the height, which it does not show, is ours (1.5 m)."""
import numpy as np

LAPS = 3
Z = 1.5                                     # m, height of the gates of the circle and the figure-8
HALF = 1.25                                 # m, half of the 2.5 m bars that stand for the gates in the figure
LEFT, RIGHT, UP, DOWN = -np.pi / 2, np.pi / 2, 0.0, np.pi       # crossing direction in the figure, as a yaw angle

# x, y, z, yaw of the crossing direction
CIRCLE = [(0, 5, Z, UP), (5, 0, Z, LEFT), (0, -5, Z, DOWN), (-5, 0, Z, RIGHT)]
FIGURE8 = [(-3, 6, Z, RIGHT), (0, 8, Z, UP), (3, 6, Z, LEFT), (-3, -2, Z, LEFT), (0, -4, Z, UP), (3, -2, Z, RIGHT)]
SPLIT_S = [(-1.6, -1.1, 3.6, 2.10), (6.6, 9.2, 1.0, RIGHT), (-4.0, 9.2, 1.2, -2.47), (-6.0, -4.5, 3.5, LEFT),
           (-6.0, -4.5, 0.8, RIGHT), (-0.9, 4.75, 1.2, -0.08), (6.8, -2.8, 1.2, -2.07)]


def circuit(name):
    """Start, gates of the three laps in order, and end point, where the drone does not have to cross anything."""
    if name == 'circle':                    # the last gate is the end point
        W = np.array(CIRCLE * LAPS)
        return np.array([-5, 3, Z]), W[:-1], W[-1, :3]
    if name == 'figure8':
        return np.array([0, -2, Z]), np.array(FIGURE8 * LAPS), np.array([0, -2, Z])
    if name == 'split_s':                   # two laps and five gates, as in the track file; it ends at the sixth
        W = np.array(SPLIT_S * LAPS)
        return np.array([4.5, -5.0, 1.2]), W[:19], W[19, :3]
    raise ValueError(name)
