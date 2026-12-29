#!/usr/bin/env python3
"""Our solution of lab 3, tuned for each circuit: the rival of the MPPI in experiment E2.

It plans a minimum-snap trajectory through the gates before the race, and follows it with a velocity controller: velocity of
the plan + a part of its acceleration + a correction of the position error. The times of the plan are optimised with two
simple models of the drone, which check that it would still pass close to the centre of every gate.

  python3 drone_race.py --vel-control --gates gates.txt      in Gazebo, with the simulation running
  python3 drone_race.py --no-drone --gates gates.txt         only plans the trajectory and shows it in RViz

drone_race_lab3.py flies this node and times it like the MPPI."""
import argparse
import contextlib
import io
import os
import sys
from time import sleep
from types import SimpleNamespace

import numpy as np
import rclpy
import tf_transformations
from as2_msgs.srv import SetControlMode
from as2_python_api.drone_interface import DroneInterface
from geometry_msgs.msg import Point, Pose, PoseStamped, TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

LAB3 = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src', 'arob_lab_drones')
sys.path.append(LAB3)
from arob_lab_drones.trajectory_generator import TrajectoryGenerator            # noqa: E402

HOME = np.array([0.0, 0.0, 1.0])        # take-off point, where the race starts and ends


class DroneRaceNode(Node):
    # Velocity controller
    KP = 2.0                            # position error -> velocity (1/s)
    K_ACC = 0.3                         # part of the planned acceleration that is added to the velocity (s)
    V_CMD_MAX = 2.6                     # limit of the velocity command (m/s)
    LOOKAHEAD = 0.25                    # the drone reacts late, so it follows the plan this much ahead (s)
    # Limits of the plan
    V_MAX = 2.0                         # m/s
    A_MAX = 2.0                         # m/s2
    J_MAX = 1.3                         # m/s3. The jerk sets how fast the drone has to tilt: with more than 1.5 it missed gates
    MAX_OFFSET = 0.25                   # how far from the centre of the gate the plan can pass, to cut the corner (m)
    # Two models of the drone, measured in Gazebo, which check the plan: the velocity follows the command with a time
    # constant tau, a delay, a limit of velocity in each axis and a limit of acceleration
    DRONE_MODELS = [dict(tau=0.5, delay=0.3, v_axis=2.0, a_max=2.0),
                    dict(tau=0.35, delay=0.25, v_axis=2.5, a_max=2.5)]
    GATE_MARGIN = 0.5                   # both have to pass closer than this to the centre of every gate (m)

    def __init__(self):
        super().__init__('drone_race_node')
        self.uav = None
        self.set_control_mode_client = None
        self.gates = []
        self.trajectory = None
        self.traj_index = 0
        self.start_time = None
        self.position = None            # of the drone
        # Race monitor
        self.next_gate = 0
        self.prev_side = None           # side of the plane of that gate where the drone was in the previous check
        self.last_gate_t = 0.0
        self.race_finished = False

        sensor_qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PoseStamped, '/drone0/self_localization/pose', self.drone_pose, sensor_qos)
        self.pose_command_publisher = self.create_publisher(PoseStamped, '/drone0/motion_reference/pose', 10)
        self.vel_command_publisher = self.create_publisher(TwistStamped, '/drone0/motion_reference/twist', 10)
        marker_qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_gate_markers = self.create_publisher(MarkerArray, 'gate_markers', marker_qos)
        self.pub_traj_markers = self.create_publisher(MarkerArray, 'trajectory_markers', marker_qos)

    # ------------------------------------------------------------------------------------------- drone and gates
    def start_drone(self):
        self.uav = DroneInterface(drone_id='drone0', use_sim_time=True, verbose=True)
        self.uav.offboard()
        self.uav.arm()
        self.uav.takeoff(height=1.0, speed=1.0)
        sleep(1.0)
        self.set_control_mode_client = self.create_client(SetControlMode, '/drone0/controller/set_control_mode')

    def set_control_mode(self, yaw_mode, control_mode, reference_frame):
        """Asks the controller of Aerostack2 for a control mode."""
        if not self.set_control_mode_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('Service /drone0/controller/set_control_mode not available')
            return False
        request = SetControlMode.Request()
        request.control_mode.yaw_mode = yaw_mode
        request.control_mode.control_mode = control_mode
        request.control_mode.reference_frame = reference_frame
        future = self.set_control_mode_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result() is not None and future.result().success

    def drone_pose(self, msg):
        self.position = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])

    def read_gates(self, filepath):
        """Each line of the file: x y z yaw. The gate is a Pose whose x axis is the direction in which it is crossed."""
        with open(filepath) as file:
            for line in file:
                parts = line.split()
                if len(parts) >= 4:
                    x, y, z, yaw = map(float, parts[:4])
                    gate = Pose()
                    gate.position.x, gate.position.y, gate.position.z = x, y, z
                    q = tf_transformations.quaternion_from_euler(0, 0, yaw)
                    gate.orientation.x, gate.orientation.y, gate.orientation.z, gate.orientation.w = map(float, q)
                    self.gates.append(gate)
        self.get_logger().info(f'Read {len(self.gates)} gates from {filepath}')

    def gate_centre(self, gate):
        return np.array([gate.position.x, gate.position.y, gate.position.z])

    def gate_axes(self, gate):
        """Rotation matrix of the gate: its columns are the crossing direction, the side and the vertical."""
        q = gate.orientation
        return tf_transformations.quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3]

    # ------------------------------------------------------------------------------------------------- planning
    def build_trajectory(self, points, segment_times):
        """Minimum-snap trajectory through the points, with the given duration for every segment."""
        trajectory = TrajectoryGenerator()
        t = 0.0
        trajectory.add_waypoint(list(points[0]), t)
        for point, segment_time in zip(points[1:], segment_times):
            t += segment_time
            trajectory.add_waypoint(list(point), t)
        last = len(trajectory.times) - 1
        trajectory.add_waypoint_constraint(derivative_order=1, wpt_index=0, value=[0, 0, 0], side="right")      # v(t0)
        trajectory.add_waypoint_constraint(derivative_order=1, wpt_index=last, value=[0, 0, 0], side="left")    # v(tf)
        trajectory.add_waypoint_constraint(derivative_order=2, wpt_index=last, value=[0, 0, 0], side="left")    # a(tf)
        trajectory.generate_trajectory(SimpleNamespace(trajectory_type="minimum_snap", order=7, continuity_order=3,
                                                       reg=1e-9, normalized=True))
        return trajectory

    def crossing_points(self):
        """Where the plan crosses every gate: its centre, moved up to MAX_OFFSET towards the inside of the turn."""
        centres = [HOME] + [self.gate_centre(gate) for gate in self.gates] + [HOME]
        points, previous = [], HOME
        for i, gate in enumerate(self.gates):
            axes = self.gate_axes(gate)
            normal, side, up = axes[:, 0], axes[:, 1], axes[:, 2]
            centre, following = centres[i + 1], centres[i + 2]
            point = centre.copy()
            chord = following - previous                # straight line from the previous point to the next gate
            if self.MAX_OFFSET > 0 and abs(chord @ normal) > 1e-6:
                u = (centre - previous) @ normal / (chord @ normal)         # where that line crosses the plane of the gate
                if 0.0 < u < 1.0:
                    offset = previous + u * chord - centre
                    point = (centre + np.clip(offset @ side, -self.MAX_OFFSET, self.MAX_OFFSET) * side
                             + np.clip(offset @ up, -self.MAX_OFFSET, self.MAX_OFFSET) * up)
            points.append(point)
            previous = point
        return points

    def plan(self, points, segment_times):
        """Trajectory through the points, as fast as the limits allow: multiplying all the times by k divides the velocity
        by k, the acceleration by k^2 and the jerk by k^3, and the path stays the same."""
        with contextlib.redirect_stdout(io.StringIO()):                     # the generator prints a lot
            trajectory = self.build_trajectory(points, segment_times)
            s = trajectory.sample_trajectory(0.01)
            v_peak = np.max(np.sqrt(s['vx']**2 + s['vy']**2 + s['vz']**2))
            a_peak = np.max(np.sqrt(s['ax']**2 + s['ay']**2 + s['az']**2))
            j_peak = max(np.linalg.norm(trajectory.evaluate_trajectory(t, derivative_order=3))
                         for t in np.arange(trajectory.times[0], trajectory.times[-1], 0.02))
            k = max(v_peak / self.V_MAX, np.sqrt(a_peak / self.A_MAX), (j_peak / self.J_MAX) ** (1.0 / 3.0))
            segment_times = [k * segment_time for segment_time in segment_times]
            return self.build_trajectory(points, segment_times), segment_times

    def predicted_gate_errors(self, trajectory, model):
        """Simulates the drone (model) with our velocity controller. How far from the centre would it cross every gate?"""
        dt, control_dt = 0.005, 0.05
        tf = float(trajectory.times[-1])
        times = np.arange(0.0, tf + 1e-9, control_dt)
        P = np.array([trajectory.evaluate_trajectory(t, derivative_order=0) for t in times])
        V = np.array([trajectory.evaluate_trajectory(t, derivative_order=1) for t in times])
        A = np.array([trajectory.evaluate_trajectory(t, derivative_order=2) for t in times])
        p, v = HOME.copy(), np.zeros(3)
        on_their_way = [np.zeros(3)] * int(round(model['delay'] / dt))      # commands that have not acted yet
        command, next_control, t, path = np.zeros(3), 0.0, 0.0, []
        while t < tf + 3.0:
            if t >= next_control - 1e-9:
                k = min(int((t + self.LOOKAHEAD) / control_dt), len(times) - 1)
                command = self.velocity_command(P[k], V[k], A[k], p)
                next_control += control_dt
            on_their_way.append(command)
            u = np.clip(on_their_way.pop(0), -model['v_axis'], model['v_axis'])
            a = (u - v) / model['tau']
            size = np.linalg.norm(a)
            if size > model['a_max']:
                a *= model['a_max'] / size
            v = v + a * dt
            p = p + v * dt
            path.append(p.copy())
            t += dt
        path = np.array(path)
        errors = []
        for gate in self.gates:
            centre, normal = self.gate_centre(gate), self.gate_axes(gate)[:, 0]
            side = (path - centre) @ normal
            crossings = np.where(np.sign(side[:-1]) != np.sign(side[1:]))[0]
            distances = [np.linalg.norm((path[k] - centre) - side[k] * normal) for k in crossings]
            distances = [distance for distance in distances if distance < 1.5]
            errors.append(min(distances) if distances else np.inf)
        return errors

    def worst_error(self, trajectory):
        """The worst crossing predicted by both models of the drone."""
        return max(max(self.predicted_gate_errors(trajectory, model)) for model in self.DRONE_MODELS)

    def generate_trajectory(self):
        """Plans the race: a first plan, and then it makes the segments shorter while the drone would still pass well."""
        points = [HOME] + self.crossing_points() + [HOME]
        lengths = [np.linalg.norm(b - a) for a, b in zip(points[:-1], points[1:])]
        trajectory, times = self.plan(points, [np.sqrt(length) for length in lengths])
        first = best = float(trajectory.times[-1])
        limit = max(self.GATE_MARGIN, self.worst_error(trajectory))         # never a less safe plan
        self.get_logger().info(f'First plan: {first:.2f} s. Optimising the times...')
        for factor in (0.8, 0.9, 1.15):
            improved = True
            while improved:
                improved = False
                for i in range(len(times)):
                    trial_times = list(times)
                    trial_times[i] *= factor
                    trial, trial_times = self.plan(points, trial_times)
                    if float(trial.times[-1]) < best - 0.02 and self.worst_error(trial) <= limit:
                        trajectory, times, best, improved = trial, trial_times, float(trial.times[-1]), True
        self.get_logger().info(f'Trajectory: {best:.2f} s (first plan: {first:.2f} s), worst predicted crossing '
                               f'{self.worst_error(trajectory):.2f} m from the centre of the gate')
        self.trajectory = trajectory
        # samples every 0.05 s, for the control
        t_end = float(trajectory.times[-1])
        times = np.arange(int(np.floor(t_end / 0.05)) + 1) * 0.05
        if times[-1] < t_end - 1e-9:
            times = np.append(times, t_end)
        self.traj_positions = np.array([trajectory.evaluate_trajectory(t, 0) for t in times])
        self.traj_velocities = np.array([trajectory.evaluate_trajectory(t, 1) for t in times])
        self.traj_accelerations = np.array([trajectory.evaluate_trajectory(t, 2) for t in times])

    # -------------------------------------------------------------------------------------------------- control
    def velocity_command(self, p_ref, v_ref, a_ref, p):
        """Velocity of the plan, plus a part of its acceleration, plus a push back towards the path."""
        command = v_ref + self.K_ACC * a_ref + self.KP * (p_ref - p)
        size = np.linalg.norm(command)
        if size > self.V_CMD_MAX:
            command = command / size * self.V_CMD_MAX
        return command

    def velocity_timer_callback(self):
        self.monitor_race()
        if self.start_time is None:
            self.start_time = self.get_clock().now()
        # the clock chooses the point of the plan, so a slow computer does not delay the race
        t = (self.get_clock().now() - self.start_time).nanoseconds * 1e-9
        k = min(int((t + self.LOOKAHEAD) / 0.05), len(self.traj_velocities) - 1)
        velocity = self.velocity_command(self.traj_positions[k], self.traj_velocities[k], self.traj_accelerations[k],
                                         self.position)
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'earth'
        command.twist.linear.x, command.twist.linear.y, command.twist.linear.z = map(float, velocity)
        self.vel_command_publisher.publish(command)

    def position_timer_callback(self):
        self.monitor_race()
        point = self.traj_positions[self.traj_index]
        command = PoseStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'earth'
        command.pose.position.x, command.pose.position.y, command.pose.position.z = map(float, point)
        command.pose.orientation.w = 1.0
        self.pose_command_publisher.publish(command)
        self.traj_index = min(self.traj_index + 1, len(self.traj_positions) - 1)

    def monitor_race(self):
        """Prints every gate that the drone crosses, and the time of the race."""
        if self.position is None or self.race_finished:
            return
        now = self.get_clock().now()
        if self.start_time is None:
            self.start_time = now
        t = (now - self.start_time).nanoseconds * 1e-9
        if self.next_gate < len(self.gates):
            gate = self.gates[self.next_gate]
            centre, normal = self.gate_centre(gate), self.gate_axes(gate)[:, 0]
            side = (self.position - centre) @ normal                        # negative before the gate, positive after it
            if self.prev_side is not None and np.sign(side) != np.sign(self.prev_side):
                distance = np.linalg.norm(self.position - centre - side * normal)
                if distance < 1.0:
                    outside = '  (OUTSIDE THE FRAME!)' if distance > 0.75 else ''
                    self.get_logger().info(f'Gate {self.next_gate + 1}/{len(self.gates)} crossed at t = {t:.2f} s '
                                           f'(+{t - self.last_gate_t:.2f} s), {distance:.2f} m from its centre{outside}')
                    self.last_gate_t = t
                    self.next_gate += 1
                    self.prev_side = None
                    return
            self.prev_side = side
        elif np.linalg.norm(self.position - HOME) < 0.3:
            self.race_finished = True
            self.get_logger().info(f'RACE COMPLETED: back at the take-off point after all the gates. Total time: {t:.2f} s')

    # -------------------------------------------------------------------------------------------------- drawing
    def line(self, name, number, points, color, width):
        marker = Marker()
        marker.header.frame_id = 'earth'
        marker.ns, marker.id = name, number
        marker.type, marker.action = Marker.LINE_STRIP, Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = width
        marker.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=1.0)
        marker.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in points]
        return marker

    def draw_gate_markers(self):
        markers = MarkerArray()
        for i, gate in enumerate(self.gates):
            corners = [[0, 0.75, 0.75], [0, -0.75, 0.75], [0, -0.75, -0.75], [0, 0.75, -0.75], [0, 0.75, 0.75]]
            points = [self.gate_centre(gate) + self.gate_axes(gate) @ np.array(corner) for corner in corners]
            markers.markers.append(self.line('line', i, points, (0.0, 1.0, 0.0), 0.05))
        self.pub_gate_markers.publish(markers)

    def draw_trajectory_markers(self):
        points = [self.trajectory.evaluate_trajectory(t) for t in np.arange(0.0, self.trajectory.times[-1], 0.1)]
        self.pub_traj_markers.publish(MarkerArray(markers=[self.line('trajectory_line', 0, points, (0.0, 0.6, 1.0), 0.03)]))


def main():
    parser = argparse.ArgumentParser(description='Drone race of lab 3')
    parser.add_argument('--gates', default='gates.txt', help='gates.txt, gates_2.txt or the path of another gates file')
    parser.add_argument('--no-drone', action='store_true', help='only plans the trajectory')
    parser.add_argument('--vel-control', action='store_true', help='velocity control instead of position control')
    options, _ = parser.parse_known_args()

    rclpy.init()
    node = DroneRaceNode()
    if not options.no_drone:            # the clock of the simulation: if Gazebo is slow, the plan waits for the drone
        node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    path = options.gates if os.path.exists(options.gates) else os.path.join(LAB3, 'data', options.gates)
    if os.path.basename(path) == 'gates.txt':
        node.LOOKAHEAD = 0.0            # in this circuit the drone missed gates 1 or 2 with them
        node.MAX_OFFSET = 0.0
    node.read_gates(path)
    node.generate_trajectory()
    node.create_timer(2.0, node.draw_gate_markers)
    node.create_timer(2.0, node.draw_trajectory_markers)

    if not options.no_drone:
        node.start_drone()
        if options.vel_control:
            node.set_control_mode(yaw_mode=2, control_mode=3, reference_frame=1)
            sleep(2.0)
            node.create_timer(0.05, node.velocity_timer_callback)
        else:
            node.set_control_mode(yaw_mode=1, control_mode=2, reference_frame=2)
            sleep(2.0)
            node.create_timer(0.05, node.position_timer_callback)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
