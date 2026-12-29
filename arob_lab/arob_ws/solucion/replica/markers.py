"""What RViz draws in the replica: gates, reference, path of the drone and the drone itself.

The paper draws X upwards and Y to the right. To see the same in RViz, x and y are exchanged here."""
import numpy as np
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

from lab.lab_model import rotation
from .drone import PAPER
from .time_optimal import load

BLACK, ORANGE, GREY, DARK = (0.1, 0.1, 0.1), (1.0, 0.45, 0.0), (0.55, 0.55, 0.55), (0.2, 0.25, 0.35)
BIGGER = 4                                                          # the drone is drawn four times bigger


def exchange(p):
    """Exchanges x and y, in one point or in a list of points."""
    p = np.array(p, float)
    return np.stack([p[..., 1], p[..., 0], p[..., 2]], axis=-1)


def marker(name, number, kind, color, scale):
    m = Marker()
    m.header.frame_id = 'earth'
    m.ns, m.id, m.type, m.action = name, number, kind, Marker.ADD
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = scale
    m.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=1.0)
    return m


def add_points(m, points):
    m.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in points]
    return m


def reference(name):
    """The fastest trajectory possible, as a dashed line."""
    path = exchange(load(name)[:, 1:4])
    length = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
    at = np.arange(0, length[-1], 0.25)                             # one point every 25 cm; they are joined in pairs
    at = at[:len(at) // 2 * 2]
    points = np.column_stack([np.interp(at, length, path[:, axis]) for axis in range(3)])
    return add_points(marker('reference', 0, Marker.LINE_LIST, GREY, (0.05, 0.0, 0.0)), points)


def gates(flight, row):
    """The gates in black, and in orange the one that the drone is heading for."""
    track = flight.track
    markers = []
    target = track.p_gate[flight.i_gate[row]]
    for i in range(flight.gates_per_lap):
        centre, side, up = track.p_gate[i], track.half * track.side[i], np.array([0, 0, track.half])
        corners = [centre - side - up, centre + side - up, centre + side + up, centre - side + up, centre - side - up]
        next_one = np.linalg.norm(centre - target) < 0.1
        color, width = (ORANGE, 0.24) if next_one else (BLACK, 0.16)
        markers.append(add_points(marker('gates', i, Marker.LINE_STRIP, color, (width, 0.0, 0.0)), exchange(corners)))
    return markers


def path(flight, row):
    """The line behind the drone, from cyan (still) to magenta (top speed), as in Fig. 3."""
    line = add_points(marker('path', 0, Marker.LINE_STRIP, BLACK, (0.09, 0.0, 0.0)), exchange(flight.p[:row + 1]))
    for speed in flight.speed[:row + 1] / flight.speed.max():
        line.colors.append(ColorRGBA(r=float(speed), g=float(1 - speed), b=1.0, a=1.0))
    return line


def drone(flight, row):
    """Two arms, four rotors and an arrow with the thrust."""
    p = exchange(flight.p[row])
    q_w, q_x, q_y, q_z = flight.q[row] / np.linalg.norm(flight.q[row])
    q = np.array([q_w, -q_y, -q_x, -q_z])                           # the attitude with x and y exchanged
    R = rotation(q)
    rotors = [p + R @ np.array([BIGGER * x, BIGGER * y, 0.0]) for x, y in zip(PAPER.x, PAPER.y)]
    arms = marker('drone', 0, Marker.LINE_LIST, BLACK, (0.1, 0.0, 0.0))
    markers = [add_points(arms, [rotors[0], rotors[2], rotors[1], rotors[3]])]
    for i, rotor in enumerate(rotors):
        disc = marker('drone', 1 + i, Marker.CYLINDER, DARK, (0.55, 0.55, 0.05))
        disc.pose.position.x, disc.pose.position.y, disc.pose.position.z = map(float, rotor)
        disc.pose.orientation.w, disc.pose.orientation.x, disc.pose.orientation.y, disc.pose.orientation.z = map(float, q)
        markers.append(disc)
    arrow = marker('drone', 5, Marker.ARROW, ORANGE, (0.12, 0.28, 0.3))
    markers.append(add_points(arrow, [p, p + R[:, 2] * flight.thrust[row] / 16]))
    return markers


def text(words, x, y, height):
    m = marker('text', 0, Marker.TEXT_VIEW_FACING, BLACK, (0.0, 0.0, height))
    m.text = words
    m.pose.position.x, m.pose.position.y = x, y
    return m
