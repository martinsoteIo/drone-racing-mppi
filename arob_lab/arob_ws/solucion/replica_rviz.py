#!/usr/bin/env python3
"""Shows the flights of the replica in RViz: the gates of the paper, the minimum-time reference and the drone, at real speed.

It plays the flights that replicate_paper.py saved. It needs ROS 2, but not Gazebo:

  python3 replica_rviz.py circle                    opens RViz and repeats the flight until RViz is closed (or Ctrl+C)
  python3 replica_rviz.py figure8 --speed 0.3       slow motion
  python3 replica_rviz.py split_s --seed 3          another of the ten flights; without it, the one of fig3.png
  python3 replica_rviz.py circle --flights results/replica    the flights of that folder

Black: the gates. Orange: the gate that the drone is heading for, and the thrust of the drone. Grey: the reference. The line
behind the drone goes from cyan (stopped) to magenta (top speed), as in Fig. 3. The drone is drawn four times bigger.
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from mppi_core.model import rotation                                # noqa: E402
from mppi_core.track import Track                                   # noqa: E402
from replica.circuits import HALF, LAPS, circuit                    # noqa: E402
from replica.quadrotor import PAPER                                 # noqa: E402
from replica.time_optimal import load                               # noqa: E402

DELTA_T, PAUSE = 0.03, 1.5                      # s, between two rows of a flight, and before repeating it
BIGGER = 4                                      # size of the drone in RViz
NAMES = {'circle': 'Circle', 'figure8': 'Figure-8', 'split_s': 'Split-S'}
VIEW = {'circle': (0.0, 0.5, 18.5), 'figure8': (2.0, 0.5, 20.0), 'split_s': (3.0, -2.0, 31.0)}  # centre and distance, m
BLACK, ORANGE, GREY, DARK = (0.1, 0.1, 0.1), (1.0, 0.45, 0.0), (0.55, 0.55, 0.55), (0.2, 0.25, 0.35)


def seen(p):
    """The paper draws Y to the right and X upwards. The axes are exchanged to see the same in RViz."""
    return np.asarray(p, float)[..., [1, 0, 2]]


class Flight:
    """One saved flight, and the gate that the drone is heading for in every instant."""
    def __init__(self, folder, track, seed):
        with open(os.path.join(folder, 'flights.json')) as f:
            flights = [r for r in json.load(f) if r['track'] == track]
        if seed is not None:
            flights = [r for r in flights if r['seed'] == seed]
        elif any(r['ok'] for r in flights):     # the flight of median time, as in fig3.png
            flights = sorted([r for r in flights if r['ok']], key=lambda r: r['time'])
            flights = [flights[len(flights) // 2]]
        if not flights:
            sys.exit(f'{folder} has no such flight of {track}: fly it with replicate_paper.py')
        self.track, self.info = track, flights[0]
        F = np.loadtxt(os.path.join(folder, f"{track}_s{self.info['seed']}.csv"), delimiter=',', skiprows=1)
        if F.shape[1] < 10:
            sys.exit(f'The flights of {folder} do not have the attitude of the drone: fly them again with replicate_paper.py')
        self.p, self.speed, self.thrust, self.q = F[:, 1:4], F[:, 4], F[:, 5], F[:, 6:10]
        _, W, end = circuit(track)
        self.gates = np.array(sorted({tuple(w) for w in W}))        # each gate once
        self.targets = np.vstack([W[:, :3], end])                   # those of the three laps in order, and the end point
        gates, i = Track(W, half=HALF), 0
        self.i_gate = [0]
        for a, b in zip(self.p[:-1], self.p[1:]):
            if i < gates.N and gates.cross(np.array([i]), a[None], b[None], half=HALF)[0][0]:
                i += 1
            self.i_gate.append(i)


def marker(name, i, kind, color, scale):
    m = Marker(ns=name, id=i, type=kind, action=Marker.ADD)
    m.header.frame_id = 'earth'
    m.pose.orientation.w = 1.0
    m.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=1.0)
    m.scale.x, m.scale.y, m.scale.z = scale
    return m


def points(P):
    return [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in P]


def gate_marker(i, w, color, width):
    """The square frame of a gate."""
    side, up = HALF * np.array([-np.sin(w[3]), np.cos(w[3]), 0.0]), np.array([0.0, 0.0, HALF])
    m = marker('gates', i, Marker.LINE_STRIP, color, (width, 0.0, 0.0))
    m.points = points(seen([w[:3] + a * side + b * up for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1))]))
    return m


def reference_marker(track):
    """The minimum-time reference, which does not move."""
    P = seen(load(track)[:, 1:4])
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]                 # length along the line, m
    at = np.arange(0, s[-1], 0.25)
    at = at[:len(at) // 2 * 2]
    m = marker('reference', 0, Marker.LINE_LIST, GREY, (0.05, 0.0, 0.0))                # points in pairs: a dashed line
    m.points = points(np.stack([np.interp(at, s, P[:, c]) for c in range(3)], axis=1))
    return m


def flight_markers(flight, k):
    """The gates, the line behind the drone, the drone and the text, in the instant k."""
    out, target = [], flight.targets[flight.i_gate[k]]
    for i, w in enumerate(flight.gates):
        next_one = np.linalg.norm(w[:3] - target) < 0.1
        out.append(gate_marker(i, w, ORANGE if next_one else BLACK, 0.24 if next_one else 0.16))

    line = marker('path', 0, Marker.LINE_STRIP, BLACK, (0.09, 0.0, 0.0))
    line.points = points(seen(flight.p[:k + 1]))
    c = flight.speed[:k + 1] / flight.speed.max()
    line.colors = [ColorRGBA(r=float(s), g=float(1 - s), b=1.0, a=1.0) for s in c]
    if k > 0:
        out.append(line)

    # the drone: with the axes exchanged, its attitude (q_w, q_x, q_y, q_z) becomes (q_w, -q_y, -q_x, -q_z)
    q = flight.q[k] * [1, -1, -1, -1]
    q = q[[0, 2, 1, 3]] / np.linalg.norm(q)
    p, R = seen(flight.p[k]), rotation(q)
    rotors = [p + R @ (BIGGER * np.array([x, y, 0.0])) for x, y in zip(PAPER.x, PAPER.y)]
    arms = marker('drone', 0, Marker.LINE_LIST, BLACK, (0.1, 0.0, 0.0))
    arms.points = points([rotors[0], rotors[2], rotors[1], rotors[3]])
    out.append(arms)
    for i, r in enumerate(rotors):
        disc = marker('drone', 1 + i, Marker.CYLINDER, DARK, (0.55, 0.55, 0.05))
        disc.pose.position.x, disc.pose.position.y, disc.pose.position.z = map(float, r)
        o = disc.pose.orientation
        o.w, o.x, o.y, o.z = map(float, q)
        out.append(disc)
    arrow = marker('drone', 5, Marker.ARROW, ORANGE, (0.12, 0.28, 0.3))
    arrow.points = points([p, p + R[:, 2] * flight.thrust[k] / 16])
    out.append(arrow)

    x, y, distance = VIEW[flight.track]
    lap = min(flight.i_gate[k] // len(flight.gates) + 1, LAPS)
    text = marker('text', 0, Marker.TEXT_VIEW_FACING, BLACK, (0.0, 0.0, distance / 28))
    text.text = f'{NAMES[flight.track]}, lap {lap} of {LAPS}: {k * DELTA_T:.1f} s, {flight.speed[k]:.0f} m/s'
    text.pose.position.x, text.pose.position.y, text.pose.position.z = x, y + 0.62 * distance, 0.0
    out.append(text)
    return out


def open_rviz(track):
    """RViz with replica/replica.rviz, looking at the circuit."""
    x, y, distance = VIEW[track]
    with open(os.path.join(HERE, 'replica', 'replica.rviz')) as f:
        config = f.read().replace('Distance: 20', f'Distance: {distance}').replace('X: 2', f'X: {x}').replace('Y: 1', f'Y: {y}')
    path = os.path.join(tempfile.gettempdir(), f'replica_{track}.rviz')
    with open(path, 'w') as f:
        f.write(config)
    return subprocess.Popen(['rviz2', '-d', path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('track', choices=list(NAMES))
    ap.add_argument('--seed', type=int, default=None, help='flight to show (default: the one of fig3.png)')
    ap.add_argument('--speed', type=float, default=1.0, help='1 = real speed')
    ap.add_argument('--flights', default=os.path.join(HERE, 'resultados', 'replica'), help='folder of the flights')
    ap.add_argument('--no-rviz', action='store_true', help='only publish, with RViz already open')
    args = ap.parse_args()
    flight = Flight(args.flights, args.track, args.seed)

    rclpy.init()
    node = rclpy.create_node('replica_rviz')
    kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_reference = node.create_publisher(MarkerArray, 'replica/reference', kept)
    pub_flight = node.create_publisher(MarkerArray, 'replica/flight', 10)
    tf = StaticTransformBroadcaster(node)                       # so that RViz knows the frame earth
    frame = TransformStamped()
    frame.header.frame_id, frame.child_frame_id = 'earth', 'replica'
    frame.transform.rotation.w = 1.0
    tf.sendTransform(frame)
    pub_reference.publish(MarkerArray(markers=[reference_marker(args.track)]))

    last, t_0 = len(flight.p) - 1, time.monotonic()

    def show():
        t = (time.monotonic() - t_0) % (last * DELTA_T / args.speed + PAUSE)
        pub_flight.publish(MarkerArray(markers=flight_markers(flight, min(int(t * args.speed / DELTA_T), last))))
    node.create_timer(DELTA_T, show)
    print(f"{NAMES[args.track]}, flight {flight.info['seed']}: {flight.info['time']:.2f} s. Ctrl+C to finish")
    rviz = None if args.no_rviz else open_rviz(args.track)
    try:
        while rviz is None or rviz.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():                                          # Ctrl+C can also reach ROS first, and it is not an error
            raise
    if rviz is not None and rviz.poll() is None:
        rviz.terminate()


if __name__ == '__main__':
    main()
