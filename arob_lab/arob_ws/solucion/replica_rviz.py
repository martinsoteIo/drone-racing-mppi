#!/usr/bin/env python3
"""Shows the flights of the replica in RViz, at real speed: gates, fastest trajectory possible and drone. It needs ROS 2, but
not Gazebo.

  python3 replica_rviz.py circle                circle, figure8 or split_s; it repeats the flight until RViz is closed
  python3 replica_rviz.py figure8 --speed 0.3   slow motion
  python3 replica_rviz.py split_s --seed 3      another of the ten flights
  python3 replica_rviz.py circle --flights results/replica     your own flights, those of replicate_paper.py

In orange, the gate that the drone is heading for and the thrust of the drone. The drone is drawn four times bigger."""
import argparse
import os
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import MarkerArray

from replica import markers
from replica.circuits import NAMES
from replica.flight import Flight
from replica.simulate import DELTA_T

HERE = os.path.dirname(os.path.abspath(__file__))
PAUSE = 1.5                                                         # s, before the flight starts again
VIEW = {'circle': (0.0, 0.5, 18.5), 'figure8': (2.0, 0.5, 20.0), 'split_s': (3.0, -2.0, 31.0)}      # centre and distance (m)


def open_rviz(track):
    """RViz with the configuration of replica/replica.rviz, looking at the circuit."""
    x, y, distance = VIEW[track]
    with open(os.path.join(HERE, 'replica', 'replica.rviz')) as file:
        configuration = file.read()
    configuration = configuration.replace('Distance: 20', f'Distance: {distance}')
    configuration = configuration.replace('X: 2', f'X: {x}').replace('Y: 1', f'Y: {y}')
    path = os.path.join(tempfile.gettempdir(), f'replica_{track}.rviz')
    with open(path, 'w') as file:
        file.write(configuration)
    return subprocess.Popen(['rviz2', '-d', path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('track', choices=list(NAMES))
    parser.add_argument('--seed', type=int, default=None, help='number of the flight (default: the one of the figures)')
    parser.add_argument('--speed', type=float, default=1.0, help='1 is the real speed')
    parser.add_argument('--flights', default=os.path.join(HERE, 'resultados', 'replica'), help='folder of the flights')
    options = parser.parse_args()
    flight = Flight(options.flights, options.track, options.seed)

    rclpy.init()
    node = rclpy.create_node('replica_rviz')
    kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    reference_publisher = node.create_publisher(MarkerArray, 'replica/reference', kept)
    flight_publisher = node.create_publisher(MarkerArray, 'replica/flight', 10)
    reference_publisher.publish(MarkerArray(markers=[markers.reference(options.track)]))
    frames = StaticTransformBroadcaster(node)                       # so that RViz knows the frame earth
    earth = TransformStamped()
    earth.header.frame_id, earth.child_frame_id = 'earth', 'replica'
    earth.transform.rotation.w = 1.0
    frames.sendTransform(earth)

    x, y, distance = VIEW[options.track]
    last = len(flight.p) - 1
    start = time.monotonic()

    def show():
        """Draws the instant of the flight that corresponds to this moment."""
        t = (time.monotonic() - start) * options.speed % (last * DELTA_T + PAUSE)
        row = min(int(t / DELTA_T), last)
        drawing = markers.gates(flight, row) + markers.drone(flight, row)
        drawing.append(markers.text(flight.text(row, DELTA_T), x, y + 0.62 * distance, distance / 28))
        if row > 0:
            drawing.append(markers.path(flight, row))
        flight_publisher.publish(MarkerArray(markers=drawing))
    node.create_timer(DELTA_T, show)

    print(f"{NAMES[options.track]}, flight {flight.summary['seed']}: {flight.summary['time']:.2f} s. Ctrl+C to finish")
    rviz = open_rviz(options.track)
    try:
        while rviz.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():                                              # Ctrl+C can also stop ROS first, and it is not an error
            raise
    if rviz.poll() is None:
        rviz.terminate()


if __name__ == '__main__':
    main()
