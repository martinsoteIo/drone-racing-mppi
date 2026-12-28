import rclpy
import os
from rclpy.node import Node
import numpy as np
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Pose, Point, Quaternion
from std_msgs.msg import Header, ColorRGBA
from builtin_interfaces.msg import Duration
import tf_transformations
import copy
from time import sleep
from geometry_msgs.msg import PoseStamped, TwistStamped
import math
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from std_srvs.srv import SetBool
from as2_python_api.drone_interface import DroneInterface
from as2_msgs.srv import SetControlMode
from arob_lab_drones.trajectory_generator import TrajectoryGenerator  # adjust path if needed
import argparse
from types import SimpleNamespace
import contextlib
import io
from rclpy.parameter import Parameter


class DroneRaceNode(Node):
    # Velocity controller gains: used by velocity_timer_callback AND by the drone simulation that
    # checks every candidate trajectory, so both always match
    KP = 2.0            # position error -> velocity (it takes ~1/kp s to get back on track)
    K_ACC = 0.3         # acceleration feedforward (the drone needs some time to reach a velocity)
    V_CMD_MAX = 2.6     # m/s, saturation of the velocity command
    LOOKAHEAD = 0.25    # s: the drone reacts ~0.3 s late, so it follows the plan this much ahead
    # Two models of the simulated drone, measured in Gazebo: how it follows a velocity command
    # (first-order response with time constant tau, delay, max speed per axis, max acceleration)
    DRONE_MODELS = [dict(tau=0.5, delay=0.3, v_axis=2.0, a_max=2.0),     # slow response
                    dict(tau=0.35, delay=0.25, v_axis=2.5, a_max=2.5)]   # fast response
    GATE_MARGIN = 0.5   # m: predicted crossings must stay this close to the gate centre (frame: 0.75 m).
                        # In Gazebo, gate 5 of gates_2.txt deviated ~1.5x the slow model: 0.5 * 1.5 < 0.75
    OPTIMISE_TIMES = True   # False: plain global scaling, the version that was tested in Gazebo
    # Jerk limit (m/s^3). Jerk sets how fast the drone has to tilt: every plan that worked in Gazebo
    # had jerk <= 1.33, the two that failed 1.57 and 1.99. With it, acceleration can go up to a_max
    # where the drone does not need to tilt quickly. None: cap the acceleration at the first plan's.
    J_MAX = 1.3
    V_MAX = 2.0   # m/s, speed limit of the plan. With 2.2, gates.txt missed gates 3 and 4 in Gazebo
    A_MAX = 2.0   # m/s^2, acceleration limit of the plan (1.5 if gates.txt misses gates with 2.0)
    # Racing line: each crossing point can move up to this far from the gate centre (in each direction
    # of the gate plane) towards the inside of the turn. 0: always through the centre
    MAX_OFFSET = 0.25
    CENTRE_GATES = ()   # gates (1, 2, ...) always crossed through their centre (main sets it per circuit)
    # True: keep the turnaround between the stacked gates 2 and 3 of gates_2.txt as in the first plan
    # (not needed with J_MAX, which already keeps it gentle; use it if gate 3 fails)
    PROTECT_TURNAROUND = False
    # Turnaround that the drone only manages as in the first plan, e.g. (2, 3) for gates_2.txt (the
    # stacked gates): the optimisation keeps the time from gate 2 to gate 3 and does not let the drone
    # cross those two gates more than 15 % faster than in the first plan. None: no protected segment.
    PROTECTED_SEGMENT = None

    def __init__(self):
        super().__init__('drone_race_node')

        self.uav = None
        self.set_control_mode_client = None
        self.trajectory = None  # Will hold the TrajectoryGenerator instance
        
        # Create subscriber
        # QoS compatible con publicadores "best effort"
        qos_profile = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT
        )
        self.pose_suscriber = self.create_subscription(PoseStamped, '/drone0/self_localization/pose',
            self.drone_pose,   # callback
            qos_profile        # QoS queue size
        )
        # Create publishers
        self.pose_command_publisher = self.create_publisher(PoseStamped, '/drone0/motion_reference/pose', 10)
        self.vel_command_publisher = self.create_publisher(TwistStamped, '/drone0/motion_reference/twist', 10)

        # For LAB 2
        self.current_gate = PoseStamped()
        self.current_gate_id = 0
        self.current_pose = PoseStamped()
        self.traj_index = 0 
        self.start_time = None 
        # Race monitor: gate crossings and total time
        self.pose_received = False
        self.next_gate = 0          # next gate the drone has to cross
        self.prev_side = None       # side of that gate plane in the previous check
        self.last_gate_t = 0.0      # time of the previous crossing
        self.race_finished = False

        # Publishers for markers
        marker_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,  # <-- latched in ROS 2
        )
        self.pub_gate_markers = self.create_publisher(MarkerArray, 'gate_markers', marker_qos)
        self.pub_traj_markers = self.create_publisher(MarkerArray, 'trajectory_markers', marker_qos)
        
        self.id_marker = 0
        self.gates = []
    
    def start_drone(self):
        print('Initializing Aerostack Drone')
        # Drone interface
        self.uav = DroneInterface(
            drone_id='drone0',
            use_sim_time=True,
            verbose=True)
        ##### ARM OFFBOARD #####
        print("Offboard")
        self.uav.offboard()
        print("Arm")
        self.uav.arm()

        ##### TAKE OFF #####
        print("Take Off")
        self.uav.takeoff(height=1.0, speed=1.0)
        sleep(1.0)
        print('Drone ready to fly')

        # Create control mode client
        self.set_control_mode_client = self.create_client(SetControlMode, '/drone0/controller/set_control_mode')

    def set_control_mode(self, yaw_mode=1, control_mode=2, reference_frame=1):
        """Send a SetControlMode service request to the drone controller."""
        # Wait until service is available
        if not self.set_control_mode_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('Service /drone0/controller/set_control_mode not available')
            return False

        # Build the request
        req = SetControlMode.Request()
        req.control_mode.header.stamp.sec = 0
        req.control_mode.header.stamp.nanosec = 0
        req.control_mode.header.frame_id = ''
        req.control_mode.yaw_mode = yaw_mode
        req.control_mode.control_mode = control_mode
        req.control_mode.reference_frame = reference_frame

        # Call service synchronously
        future = self.set_control_mode_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        # Process result
        if future.result() is not None:
            success = future.result().success
            self.get_logger().info(f"SetControlMode call success={success}")
            return success
        else:
            self.get_logger().error(f"Service call failed: {future.exception()}")
            return False
    
    def read_gates(self, filepath):
        self.gates.clear()
        try:
            with open(filepath, 'r') as file:
                for line in file:
                    parts = line.strip().split()
                    if len(parts) >= 4:
                        x, y, z, yaw = map(float, parts[0:4])
                        pose = Pose()
                        pose.position.x = x
                        pose.position.y = y
                        pose.position.z = z
                        # Orientation from yaw only, assuming no roll/pitch
                        quat = tf_transformations.quaternion_from_euler(0, 0, yaw)
                        pose.orientation.x = quat[0]
                        pose.orientation.y = quat[1]
                        pose.orientation.z = quat[2]
                        pose.orientation.w = quat[3]
                        self.gates.append(pose)
            self.get_logger().info(f'Read {len(self.gates)} gates from {filepath}')

            # Initialize the first goal
            gate = self.gates[0]
            self.current_gate.header.stamp = self.get_clock().now().to_msg()
            self.current_gate.header.frame_id = 'earth'

            # Pose
            self.current_gate.pose.position.x = gate.position.x
            self.current_gate.pose.position.y = gate.position.y
            self.current_gate.pose.position.z = gate.position.z

            # Orientation
            self.current_gate.pose.orientation.x = gate.orientation.x
            self.current_gate.pose.orientation.y = gate.orientation.y
            self.current_gate.pose.orientation.z = gate.orientation.z
            self.current_gate.pose.orientation.w = gate.orientation.w
            self.current_gate_id = 0
            return True
        except Exception as e:
            self.get_logger().error(f'Error reading gates file: {e}')
            return False
    
    def drone_pose(self, msg: PoseStamped):
        #sleep(0.3)
        self.current_pose = copy.deepcopy(msg)
        self.pose_received = True
        
    def RPY_to_R_matrix(roll, pitch, yaw):
        """
        Converts the roll, pitch, and yaw angles to a 3×3 rotation matrix (NumPy).
        Similar to Eigen::AngleAxis and Eigen::Quaternion used in C++.
        """
        q = tf_transformations.quaternion_from_euler(roll, pitch, yaw)
        R = tf_transformations.quaternion_matrix(q)[:3, :3]
        return R

    def quat_to_R_matrix(self, q):
        """
        Converts a geometry_msgs.msg.Quaternion to a 3×3 rotation matrix (NumPy).
        Uses tf_transformations for the conversion.
        """
        quat = [q.x, q.y, q.z, q.w]
        R = tf_transformations.quaternion_matrix(quat)[:3, :3]
        return R

    def RPY_to_quat(self, roll, pitch, yaw):
        """
        Converts roll, pitch, and yaw to a geometry_msgs.msg.Quaternion
        """
        q = tf_transformations.quaternion_from_euler(roll, pitch, yaw)
        quat_msg = Quaternion()
        quat_msg.x = q[0]
        quat_msg.y = q[1]
        quat_msg.z = q[2]
        quat_msg.w = q[3]
        return quat_msg

# LAB 3 Markers (Ignore in LAB 2)     
    def draw_gate_markers(self):
        marker_array = MarkerArray()
        # print(f'Drawing {len(self.gates)} gates as markers')
        for idx, gate in enumerate(self.gates):

            rotate_gate = self.quat_to_R_matrix(gate.orientation)
            pos_gate = np.array([gate.position.x, gate.position.y, gate.position.z])

            marker = Marker()
            marker.header.frame_id = 'earth'
            # marker.header.stamp = self.get_clock().now().to_msg()
            marker.header.stamp.sec = 0
            marker.header.stamp.nanosec = 0
            marker.ns = 'gates'
            # marker.type = Marker.CUBE
            marker.action = Marker.ADD
            marker.scale.x = 0.2
            marker.scale.y = 0.2
            marker.scale.z = 0.2
            # marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)
            marker.lifetime = Duration(sec=0)

            # Line Marker for the green lines
            line_marker = Marker()
            line_marker.header.frame_id = "earth"
            # line_marker.header.stamp = self.get_clock().now().to_msg()
            line_marker.header.stamp.sec = 0
            line_marker.header.stamp.nanosec = 0
            line_marker.ns = "line"
            line_marker.id = self.id_marker
            self.id_marker += 1
            line_marker.type = Marker.LINE_STRIP
            line_marker.action = Marker.ADD
            line_marker.scale.x = 0.05
            line_marker.pose.orientation.w = 1.0
            line_marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
            line_marker.lifetime = Duration(sec=0)

            gate_size = 0.75
            points = []

            # Gate Corners
            corners = [
                np.array([0.0, gate_size, gate_size]),
                np.array([0.0, -gate_size, gate_size]),
                np.array([0.0, -gate_size, -gate_size]),
                np.array([0.0, gate_size, -gate_size])
            ]

            for corner in corners:
                pos = pos_gate + rotate_gate @ corner
                if (corner[1]>0):
                    marker.type = Marker.SPHERE
                    marker.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0) 
                    marker.scale.x = 0.5
                    marker.scale.y = 0.5
                    marker.scale.z = 0.5
                else:
                    marker.type = Marker.CUBE
                    marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)
                    marker.scale.x = 0.2
                    marker.scale.y = 0.2
                    marker.scale.z = 0.2 
                    
                marker.pose.position.x = float(pos[0])
                marker.pose.position.y = float(pos[1])
                marker.pose.position.z = float(pos[2])
                marker.id = self.id_marker
                self.id_marker += 1
                marker_array.markers.append(copy.deepcopy(marker))  # We add each cube

                # Last point in the line
                point = Point()
                point.x = float(pos[0])
                point.y = float(pos[1])
                point.z = float(pos[2])
                points.append(point)

            # Close the square by connecting the last point to the first.
            points.append(points[0])
            line_marker.points = points

            marker_array.markers.append(copy.deepcopy(line_marker))

        self.pub_gate_markers.publish(marker_array)
        # self.get_logger().info('Published gate markers')

# LAB 3 Trajectories (Ignore in LAB 2)   
    def generate_trajectory_example(self):
        """
        Example to illustrate how to compute a trajectory
        """

        traj_gen = TrajectoryGenerator()
        traj_gen.add_waypoint([0, 0, 0], 0) # Add waypoint [0,0,0] at time t=0
        traj_gen.add_waypoint([0, 0, 1.5], 1) # Add waypoint [0,0,0] at time t=1
        traj_gen.add_waypoint([0, 2, 2], 3) # Add waypoint [0,0,0] at time t=3
        traj_gen.add_waypoint([2, 2, 1.5], 4) # Add waypoint [0,0,0] at time t=4
        traj_gen.add_waypoint([2, 0, 1], 5) # Add waypoint [0,0,0] at time t=5
        traj_gen.add_waypoint([0, 0, 1], 8) # Add waypoint [0,0,0] at time t=8

        # Constraints
        traj_gen.add_waypoint_constraint(derivative_order=1, wpt_index=0, value=[0.0, 0.0, 0.0], side="right")   # v(t0)
        traj_gen.add_waypoint_constraint(derivative_order=1, wpt_index=len(traj_gen.times)-1, value=[0,0,0], side="left")   # v(tf)
        traj_gen.add_waypoint_constraint(derivative_order=2, wpt_index=len(traj_gen.times)-1, value=[0,0,0], side="left")   # a(tf) 

        # Compute trajectory
        # opts = SimpleNamespace(trajectory_type="piecewise_polynomial", order=3)
        opts = SimpleNamespace(trajectory_type="minimum_snap", order=7, continuity_order=3, reg=1e-9, normalized=True) 
        traj_gen.generate_trajectory(opts)

        self.trajectory = traj_gen

        # Store the trajectory in class variables
        deltat = 0.05
        t0 = float(self.trajectory.times[0])
        tf = float(self.trajectory.times[-1])
        n_steps = int(np.floor((tf - t0) / deltat)) + 1
        ts = t0 + np.arange(n_steps, dtype=float) * deltat
        if ts[-1] < tf - 1e-9:
            ts = np.append(ts, tf)

        positions = np.zeros((ts.size, 3), dtype=float)
        velocities = np.zeros((ts.size, 3), dtype=float)

        for i, t in enumerate(ts):
            positions[i, :]  = traj_gen.evaluate_trajectory(t, derivative_order=0)
            velocities[i, :] = traj_gen.evaluate_trajectory(t, derivative_order=1)
        # Store
        self.traj_times = ts
        self.traj_positions = positions
        self.traj_velocities = velocities

        self.get_logger().info("Trajectory successfully generated.")

# LAB 3 Trajectories (Ignore in LAB 2)  
    def build_trajectory(self, points, segment_times):
        """Minimum-snap trajectory through the points, with the given duration for every segment."""
        traj_gen = TrajectoryGenerator()
        t = 0.0
        traj_gen.add_waypoint(list(points[0]), t)
        for point, segment_time in zip(points[1:], segment_times):
            t += segment_time
            traj_gen.add_waypoint(list(point), t)
        # Constraints: start at rest, finish at rest and without acceleration
        traj_gen.add_waypoint_constraint(derivative_order=1, wpt_index=0, value=[0.0, 0.0, 0.0], side="right")   # v(t0)
        traj_gen.add_waypoint_constraint(derivative_order=1, wpt_index=len(traj_gen.times)-1, value=[0,0,0], side="left")   # v(tf)
        traj_gen.add_waypoint_constraint(derivative_order=2, wpt_index=len(traj_gen.times)-1, value=[0,0,0], side="left")   # a(tf)
        opts = SimpleNamespace(trajectory_type="minimum_snap", order=7, continuity_order=3, reg=1e-9, normalized=True)
        traj_gen.generate_trajectory(opts)
        return traj_gen

    def predicted_gate_errors(self, traj_gen, model):
        """Simulates the drone (model) following traj_gen with our velocity controller and returns,
        for every gate, how far from its centre it would cross the gate plane."""
        dt, ctrl_dt = 0.005, 0.05
        tf = float(traj_gen.times[-1])
        ts = np.arange(0.0, tf + 1e-9, ctrl_dt)
        P = np.array([traj_gen.evaluate_trajectory(t, derivative_order=0) for t in ts])
        V = np.array([traj_gen.evaluate_trajectory(t, derivative_order=1) for t in ts])
        A = np.array([traj_gen.evaluate_trajectory(t, derivative_order=2) for t in ts])
        p, v = np.array([0.0, 0.0, 1.0]), np.zeros(3)
        queue = [np.zeros(3)] * int(round(model['delay'] / dt))   # commands still on their way (delay)
        cmd, next_ctrl, t, path = np.zeros(3), 0.0, 0.0, []
        while t < tf + 3.0:
            if t >= next_ctrl - 1e-9:   # our controller, at 20 Hz, exactly as in velocity_timer_callback
                k = min(int((t + self.LOOKAHEAD) / ctrl_dt), len(ts) - 1)
                c = V[k] + self.K_ACC * A[k] + self.KP * (P[k] - p)
                norm = np.linalg.norm(c)
                cmd = c / norm * self.V_CMD_MAX if norm > self.V_CMD_MAX else c
                next_ctrl += ctrl_dt
            queue.append(cmd)
            u = np.clip(queue.pop(0), -model['v_axis'], model['v_axis'])
            acc = (u - v) / model['tau']
            norm = np.linalg.norm(acc)
            if norm > model['a_max']:
                acc *= model['a_max'] / norm
            v = v + acc * dt
            p = p + v * dt
            path.append(p.copy())
            t += dt
        path = np.array(path)
        errors = []
        for gate in self.gates:
            c = np.array([gate.position.x, gate.position.y, gate.position.z])
            n = self.quat_to_R_matrix(gate.orientation)[:, 0]
            side = (path - c) @ n
            idx = np.where(np.sign(side[:-1]) != np.sign(side[1:]))[0]
            offsets = [np.linalg.norm((path[k] - c) - side[k] * n) for k in idx]
            offsets = [o for o in offsets if o < 1.5]
            errors.append(min(offsets) if offsets else np.inf)
        return errors

    def crossing_points(self, max_offset):
        """Crossing point of every gate: its centre moved (up to max_offset in each direction of the
        gate plane) towards the straight line from the previous point to the next gate centre, i.e.
        towards the inside of the turn. A shorter racing line with gentler turns."""
        home = np.array([0.0, 0.0, 1.0])
        centres = [home] + [np.array([g.position.x, g.position.y, g.position.z]) for g in self.gates] + [home]
        points, prev = [], home
        for i, gate in enumerate(self.gates):
            R = self.quat_to_R_matrix(gate.orientation)
            n, side, up = R[:, 0], R[:, 1], R[:, 2]   # gate normal and the two axes of its plane
            c, nxt = centres[i + 1], centres[i + 2]
            point = c.copy()
            chord = nxt - prev
            if max_offset > 0 and (i + 1) not in self.CENTRE_GATES and abs(np.dot(chord, n)) > 1e-6:
                u = np.dot(c - prev, n) / np.dot(chord, n)   # where the straight line crosses the gate plane
                if 0.0 < u < 1.0:
                    q = prev + u * chord - c
                    point = (c + np.clip(np.dot(q, side), -max_offset, max_offset) * side
                               + np.clip(np.dot(q, up), -max_offset, max_offset) * up)
            points.append(point)
            prev = point
        return points

    def generate_trajectory(self):
        # Waypoints: hover position, crossing point of every gate in order, hover position again
        home = [0.0, 0.0, 1.0]
        points = [home] + [list(p) for p in self.crossing_points(self.MAX_OFFSET)] + [home]
        v_max = self.V_MAX   # m/s
        a_max = self.A_MAX   # m/s^2

        def plan(segment_times):
            """Scales all the times so that the peak speed and acceleration are exactly the limits.
            Multiplying every time by k divides the velocity by k and the acceleration by k^2,
            without changing the shape of the path (k < 1 makes the race faster)."""
            with contextlib.redirect_stdout(io.StringIO()):   # the generator prints a lot
                traj = self.build_trajectory(points, segment_times)
                s = traj.sample_trajectory(0.01)
                v_peak = np.max(np.sqrt(s['vx']**2 + s['vy']**2 + s['vz']**2))
                a_peak = np.max(np.sqrt(s['ax']**2 + s['ay']**2 + s['az']**2))
                k = max(v_peak / v_max, np.sqrt(a_peak / a_max))
                if self.J_MAX is not None:   # times x k divide the jerk by k^3
                    j_peak = max(np.linalg.norm(traj.evaluate_trajectory(t, derivative_order=3))
                                 for t in np.arange(traj.times[0], traj.times[-1], 0.02))
                    k = max(k, (j_peak / self.J_MAX) ** (1.0 / 3.0))
                segment_times = [k * segment_time for segment_time in segment_times]
                return self.build_trajectory(points, segment_times), segment_times

        def worst_error(traj):
            """Worst predicted gate crossing (distance to the centre) with both drone models."""
            return max(max(self.predicted_gate_errors(traj, model)) for model in self.DRONE_MODELS)

        # 1. First guess: the time of every segment grows with the square root of its length
        #    (covering a distance d in a time T needs an acceleration ~ d / T^2), scaled to the limits
        segment_times = [np.sqrt(np.linalg.norm(np.array(b) - np.array(a)))
                         for a, b in zip(points[:-1], points[1:])]
        traj_gen, segment_times = plan(segment_times)
        t_initial = float(traj_gen.times[-1])

        if self.OPTIMISE_TIMES:
            # The drone follows this first plan well in Gazebo, but not plans with more acceleration
            # (the simulation models are optimistic there). So the optimisation keeps the peak
            # acceleration of this first plan: it only moves time from the easy segments to the others.
            if self.J_MAX is None:
                with contextlib.redirect_stdout(io.StringIO()):
                    s = traj_gen.sample_trajectory(0.01)
                a_max = float(np.max(np.sqrt(s['ax']**2 + s['ay']**2 + s['az']**2)))
            limit = max(self.GATE_MARGIN, worst_error(traj_gen))   # never accept a less safe plan
            initial_times = list(segment_times)

            def gate_speed(traj, gate_number):   # planned speed when crossing that gate (1, 2, ...)
                return np.linalg.norm(traj.evaluate_trajectory(traj.times[gate_number], derivative_order=1))

            if self.PROTECTED_SEGMENT is not None:
                ga, gb = self.PROTECTED_SEGMENT
                v_limits = {g: 1.15 * gate_speed(traj_gen, g) for g in (ga, gb)}
            protected = '' if self.PROTECTED_SEGMENT is None else \
                f', gates {self.PROTECTED_SEGMENT[0]}->{self.PROTECTED_SEGMENT[1]} kept as planned'
            limits = f'acceleration kept below {a_max:.2f} m/s2' if self.J_MAX is None else \
                f'acceleration below {a_max:.2f} m/s2 and jerk below {self.J_MAX:.2f} m/s3'
            self.get_logger().info(f'Optimising segment times (initial race: {t_initial:.2f} s, '
                                   f'{limits}{protected})...')
            # 2. Try making each segment shorter (or longer: it can free the others), scale again to the
            #    limits and keep the change only if the race gets shorter AND the simulated drone still
            #    crosses every gate close to its centre.
            best = t_initial
            for factor in (0.8, 0.9, 1.15):
                improved = True
                while improved:
                    improved = False
                    for i in range(len(segment_times)):
                        trial = list(segment_times)
                        trial[i] *= factor
                        traj, trial = plan(trial)
                        if self.PROTECTED_SEGMENT is not None and (
                                trial[ga] < initial_times[ga]   # segment ga -> gb (index ga) not shorter
                                or any(gate_speed(traj, g) > v_limits[g] for g in (ga, gb))):
                            continue   # the turnaround would be harder than in the first plan
                        if float(traj.times[-1]) < best - 0.02 and worst_error(traj) <= limit:
                            traj_gen, segment_times, best, improved = traj, trial, float(traj.times[-1]), True
            self.get_logger().info(f'Trajectory: {best:.2f} s (optimised from {t_initial:.2f} s, worst '
                                   f'predicted gate crossing {worst_error(traj_gen):.2f} m from its centre)')
        else:
            self.get_logger().info(f'Trajectory: {t_initial:.2f} s (times scaled to {v_max} m/s and {a_max} m/s2)')

        self.trajectory = traj_gen
        self.store_trajectory(traj_gen)

    def store_trajectory(self, traj_gen):
        """Samples the trajectory every 0.05 s (positions, velocities, accelerations) for the control."""
        # Store the trajectory in class variables
        deltat = 0.05
        t0 = float(traj_gen.times[0])
        tf = float(traj_gen.times[-1])
        n_steps = int(np.floor((tf - t0) / deltat)) + 1
        ts = t0 + np.arange(n_steps, dtype=float) * deltat
        if ts[-1] < tf - 1e-9:
            ts = np.append(ts, tf)

        positions = np.zeros((ts.size, 3), dtype=float)
        velocities = np.zeros((ts.size, 3), dtype=float)
        accelerations = np.zeros((ts.size, 3), dtype=float)

        for i, t in enumerate(ts):
            positions[i, :]  = traj_gen.evaluate_trajectory(t, derivative_order=0)
            velocities[i, :] = traj_gen.evaluate_trajectory(t, derivative_order=1)
            accelerations[i, :] = traj_gen.evaluate_trajectory(t, derivative_order=2)
        # Store
        self.traj_times = ts
        self.traj_positions = positions
        self.traj_velocities = velocities
        self.traj_accelerations = accelerations

        
# LAB 3 Trajectories (Ignore in LAB 2)          
    def draw_trajectory_markers(
        self,
        deltat: float = 0.1,
        vel_scale: float = 0.3,
        shaft_diam: float = 0.03,
        head_diam: float = 0.06,
        head_len: float = 0.08,
        max_arrow_len: float | None = None,
    ):
        """
        Visualize the spline trajectory in RViz using a MarkerArray:
        - LINE_STRIP for the full path,
        - SPHERE_LIST for sampled points,
        - ARROW markers for velocity vectors (direction = velocity, length ∝ |v|).
        The arrow length is |v| * vel_scale (optionally clamped by max_arrow_len).
        """
        # TODO: use existing class attributes instead of evaluate the trajectory again 
        
        # Preconditions
        if not hasattr(self, 'trajectory') or self.trajectory is None:
            self.get_logger().warn('No trajectory generated yet. Call generate_trajectory() first.')
            return
        if not hasattr(self.trajectory, 'trajectory') or self.trajectory.trajectory is None:
            self.get_logger().warn('Spline has not been computed. Call compute_spline() on the trajectory.')
            return
        if deltat <= 0.0:
            self.get_logger().warn('deltat must be > 0.')
            return

        # Build time samples [t0, tf] with fixed step; ensure exact inclusion of tf
        t0 = float(self.trajectory.times[0])
        tf = float(self.trajectory.times[-1])
        n_steps = int(np.floor((tf - t0) / deltat)) + 1
        ts = t0 + np.arange(n_steps, dtype=float) * deltat
        if ts[-1] < tf - 1e-9:
            ts = np.append(ts, tf)

        # Evaluate positions and velocities
        pts, vels = [], []
        for t in ts:
            pos = self.trajectory.evaluate_trajectory(t)
            vel = self.trajectory.evaluate_trajectory(t, 1)
            pts.append(Point(x=pos[0], y=pos[1], z=pos[2]))
            vels.append(tuple(vel))

        # 1) Trajectory path (line)
        line_marker = Marker()
        line_marker.header.frame_id = "earth"
        # line_marker.header.stamp = self.get_clock().now().to_msg()
        line_marker.header.stamp.sec = 0
        line_marker.header.stamp.nanosec = 0
        line_marker.ns = "trajectory_line"
        line_marker.id = 0
        line_marker.type = Marker.LINE_STRIP
        line_marker.action = Marker.ADD
        line_marker.pose.orientation.w = 1.0
        line_marker.scale.x = 0.03  # line thickness
        line_marker.color = ColorRGBA(r=0.0, g=0.6, b=1.0, a=1.0)
        line_marker.lifetime = Duration(sec=0)
        line_marker.points = pts

        # 2) Sampled points (spheres)
        dots_marker = Marker()
        dots_marker.header.frame_id = "earth"
        # dots_marker.header.stamp = self.get_clock().now().to_msg()
        dots_marker.header.stamp.sec = 0
        dots_marker.header.stamp.nanosec = 0
        dots_marker.ns = "trajectory_points"
        dots_marker.id = 1
        dots_marker.type = Marker.SPHERE_LIST
        dots_marker.action = Marker.ADD
        dots_marker.pose.orientation.w = 1.0
        dots_marker.scale.x = 0.06
        dots_marker.scale.y = 0.06
        dots_marker.scale.z = 0.06
        dots_marker.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0)
        dots_marker.lifetime = Duration(sec=0)
        dots_marker.points = pts

        # 3) Velocity arrows
        # Use ARROW with two points per marker: start (p) and end (p + dir * length).
        # When using 'points', the arrow length is the distance between the two points.
        arrow_markers = []
        for i, (p, v) in enumerate(zip(pts, vels)):
            vx, vy, vz = v
            speed = float(np.sqrt(vx*vx + vy*vy + vz*vz))

            # Skip zero-speed (or near-zero) to avoid degenerate arrows
            if speed < 1e-6:
                continue

            # Compute arrow length from speed and optional clamp
            length = speed * float(vel_scale)
            if max_arrow_len is not None:
                length = min(length, float(max_arrow_len))

            # Direction = normalized velocity
            inv = 1.0 / speed
            dx, dy, dz = vx * inv * length, vy * inv * length, vz * inv * length

            end = Point(x=p.x + dx, y=p.y + dy, z=p.z + dz)

            arrow = Marker()
            arrow.header.frame_id = "earth"
            # arrow.header.stamp = self.get_clock().now().to_msg()
            arrow.header.stamp.sec = 0
            arrow.header.stamp.nanosec = 0
            arrow.ns = "velocity_arrows"
            arrow.id = 100 + i  # avoid collision with other IDs
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.orientation.w = 1.0  # ignored when using 'points' for ARROW

            # Arrow defined by two points: start and end
            arrow.points = [p, end]

            # Geometry: when using points, scale.x = shaft diameter, scale.y = head diameter, scale.z = head length
            arrow.scale.x = float(shaft_diam)
            arrow.scale.y = float(head_diam)
            arrow.scale.z = float(head_len)

            # Color (magenta); adjust alpha if you want translucency
            arrow.color = ColorRGBA(r=1.0, g=0.0, b=1.0, a=1.0)

            arrow.lifetime = Duration(sec=0)
            arrow_markers.append(arrow)

        # Publish everything together
        marray = MarkerArray()
        marray.markers.append(line_marker)
        marray.markers.append(dots_marker)
        marray.markers.extend(arrow_markers)
        self.pub_traj_markers.publish(marray)

    # LABS 2 & 3 Control mode      
    def monitor_race(self):
        """Prints when the drone crosses every gate and the total race time, which is when the drone
        is back at the hover position after crossing all the gates."""
        if not self.pose_received or self.race_finished:
            return
        now = self.get_clock().now()
        if self.start_time is None:
            self.start_time = now
        t = (now - self.start_time).nanoseconds * 1e-9
        p = np.array([self.current_pose.pose.position.x,
                      self.current_pose.pose.position.y,
                      self.current_pose.pose.position.z])
        if self.next_gate < len(self.gates):
            gate = self.gates[self.next_gate]
            c = np.array([gate.position.x, gate.position.y, gate.position.z])
            n = self.quat_to_R_matrix(gate.orientation)[:, 0]
            side = np.dot(p - c, n)   # its sign says on which side of the gate plane the drone is
            if self.prev_side is not None and np.sign(side) != np.sign(self.prev_side):
                offset = np.linalg.norm((p - c) - side * n)   # distance from the gate centre, in its plane
                if offset < 1.0:   # the plane was crossed through the gate, not far away from it
                    warning = '  (OUTSIDE THE FRAME!)' if offset > 0.75 else ''
                    self.get_logger().info(
                        f'Gate {self.next_gate + 1}/{len(self.gates)} crossed at t = {t:.2f} s '
                        f'(+{t - self.last_gate_t:.2f} s since the previous one), '
                        f'{offset:.2f} m from its centre{warning}')
                    self.last_gate_t = t
                    self.next_gate += 1
                    self.prev_side = None
                    return
            self.prev_side = side
        elif np.linalg.norm(p - np.array([0.0, 0.0, 1.0])) < 0.3:
            self.race_finished = True
            self.get_logger().info(f'RACE COMPLETED: back at the hover position after all the gates. '
                                   f'Total time: {t:.2f} s')

    def position_timer_callback(self):
        self.monitor_race()
        # Complete this function to publish position commands to follow the trajectory
        # R = self.quat_to_R_matrix(self.current_gate.pose._orientation)
        # n = R[:, 0]
        # x = self.current_pose.pose.position.x
        # y = self.current_pose.pose.position.y
        # z = self.current_pose.pose.position.z
        # xg = self.current_gate.pose.position.x
        # yg = self.current_gate.pose.position.y
        # zg = self.current_gate.pose.position.z
        # v = np.array([x-xg, y-yg, z-zg]) # vector that goes drone to gate
        # d = np.dot(v, n) # scalar product, the gate vector and drone scalar product is negative until he passes the gate
        #print('Gate actual:', self.current_gate_id)
        point = self.traj_positions[self.traj_index]
        cmd = PoseStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'earth'
        cmd.pose.position.x = float(point[0])
        cmd.pose.position.y = float(point[1])
        cmd.pose.position.z = float(point[2])
        cmd.pose.orientation.w = 1.0

        self.pose_command_publisher.publish(cmd)

        last_index = len(self.traj_positions) - 1
        if self.traj_index < last_index:
            self.traj_index += 1 # once it has done one lap, it stops

        #if (np.abs(d) < 1e-3 and self.current_gate_id < (len(self.gates)-1)): # means it is "sufficiently close" to the previous gate
        #    #print('distance to the gate:', d)
        #    # Initialize the next goal
        #    gate = self.gates[self.current_gate_id+1]
        #    self.current_gate.header.stamp = self.get_clock().now().to_msg()
        #    self.current_gate.header.frame_id = 'earth'

        #    # Pose
        #    self.current_gate.pose.position.x = gate.position.x
        #    self.current_gate.pose.position.y = gate.position.y
        #    self.current_gate.pose.position.z = gate.position.z

        #    # Orientation
        #    self.current_gate.pose.orientation.x = gate.orientation.x
        #    self.current_gate.pose.orientation.y = gate.orientation.y
        #    self.current_gate.pose.orientation.z = gate.orientation.z
        #    self.current_gate.pose.orientation.w = gate.orientation.w
        #    self.current_gate_id += 1

# LAB 3 Control mode (Ignore in LAB 2)      
    def velocity_timer_callback(self):
        self.monitor_race()
        # It remembers when the race started and works out how many seconds have passed
        if self.start_time is None:
            self.start_time = self.get_clock().now()
        t = (self.get_clock().now() - self.start_time).nanoseconds * 1e-9
        
        # turns seconds into a point number
        last_index = len(self.traj_velocities) - 1
        self.traj_index = min(int((t + self.LOOKAHEAD) / 0.05), last_index)
        
        """
        This way, it doesn't matter how often the function runs, the drone always
        gets the velocity for the real moment and it stays on trajectory no matter
        how slow is the computer. 
        The counter is not needed because the clock now picks the point.
        """
        
        v_ref = self.traj_velocities[self.traj_index]
        a_ref = self.traj_accelerations[self.traj_index]
        p_ref = self.traj_positions[self.traj_index]
        p = np.array([self.current_pose.pose.position.x,
                    self.current_pose.pose.position.y,
                    self.current_pose.pose.position.z])

        # P controller: push the drone back towards the path 
        kp = self.KP   # it takes one (1/kp) second to get back on track
        # The drone needs ~0.5 s to reach a commanded velocity: ask now for the one it needs in 0.5 s
        k_acc = self.K_ACC
        v_world = v_ref + k_acc * a_ref + kp * (p_ref - p)
        
        # Saturar velocidad
        v_max = self.V_CMD_MAX
        norm = np.linalg.norm(v_world)
        if norm > v_max:
            v_world = v_world / norm * v_max

        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'earth'
        cmd.twist.linear.x = float(v_world[0])
        cmd.twist.linear.y = float(v_world[1])
        cmd.twist.linear.z = float(v_world[2])
        cmd.twist.angular.z = 0.0   # don't turn or spin

        self.vel_command_publisher.publish(cmd)
        
    
def main(args=None):
    rclpy.init(args=args)

    # --- Parse command-line arguments ---
    # LAB 3 Parameters (Ignore in LAB 2)
    parser = argparse.ArgumentParser(description="Drone Race Trajectory Script")
    parser.add_argument("--no-drone", action="store_true",
                        help="Run without connecting to the drone (for trajectory testing only).")
    parser.add_argument("--vel-control", action="store_true",
                        help="Use velocity control mode instead of position control.")
    cli_args, _ = parser.parse_known_args()
    
    node = DroneRaceNode()
    print('Drone Race Node launched')
    if not cli_args.no_drone:
        # Follow the simulation clock (/clock): if Gazebo runs slower than real time, the trajectory
        # slows down with it instead of running ahead of the drone
        node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

    # Reading the gates
    #path = '/root/arob_ws/src/arob_lab_drones/data/gates.txt'
    path = '/root/arob_ws/src/arob_lab_drones/data/gates_2.txt'
    filepath = os.path.expanduser(path)
    filepath = os.path.abspath(filepath)
    # gates.txt: in Gazebo, with the look-ahead or the racing line the drone missed gates 1 or 2.
    # Without them it crosses every gate (14.86 s), so this circuit is flown without both
    if os.path.basename(filepath) == 'gates.txt':
        node.LOOKAHEAD = 0.0
        node.MAX_OFFSET = 0.0
    # gates_2.txt (only with PROTECT_TURNAROUND): keep the turnaround between the stacked gates 2 and 3
    # as in the first plan, and optimise the rest of the race
    node.PROTECTED_SEGMENT = (2, 3) if (os.path.basename(filepath) == 'gates_2.txt'
                                        and node.PROTECT_TURNAROUND) else None
    success = node.read_gates(filepath)
    if success:
        # Republish markers every 2 seconds so RViz always sees them
        node.create_timer(2.0, node.draw_gate_markers)
        # LAB 3 Trajectories (Ignore in LAB 2) 
        # node.generate_trajectory_example()
        node.generate_trajectory()
        node.create_timer(2.0, node.draw_trajectory_markers)
    else:
        node.get_logger().error('Failed to start node due to gates file error')

    # LAB 3 Control modes (Ignore in LAB 2) 
    if not cli_args.no_drone:
        node.start_drone()
        if cli_args.vel_control:
            node.get_logger().info('Controlling drone in VELOCITY mode')
            node.set_control_mode(yaw_mode=2, control_mode=3, reference_frame=1) # Velocity control
            sleep(2.0)
            node.create_timer(0.05, node.velocity_timer_callback)
        else:
            node.get_logger().info('Controlling drone in POSITION mode')
            node.set_control_mode(yaw_mode=1, control_mode=2, reference_frame=2) # Position control
            sleep(2.0)
            node.create_timer(0.05, node.position_timer_callback)
    else:
        print("Running in --no-drone mode: skipping Aerostack drone interface.")
        
    
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()