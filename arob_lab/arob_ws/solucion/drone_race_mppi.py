#!/usr/bin/env python3
"""Drone race with MPPI in the AROB drone lab (ROS 2 Humble + Aerostack2 + Gazebo).

Three costs inside the same MPPI, as in Zhao, Guan and Li (ICRA 2026):
  --cost progress   gate progress, no reference trajectory (the method of the paper)
  --cost tracking   follow a minimum-snap reference through the gates (time-parameterised)
  --cost contour    contouring: stay on the reference path and maximise progress along it
  --cost 3j         the three costs added up, with the weights of --alpha (not in the paper); it has its
                    own launcher, drone_race_mppi_3j.py
  --cost watch      no control: only time another controller (e.g. the lab 3 node) with the
                    same gate and finish checks
  --only-start      take off if needed, go to (0, 0, 1) in position mode and exit (used before E2)

The drone of the rollouts is that of mppi_core/model.py; --model fitted uses the first one, fitted to the logs.

The drone takes off if it is on the ground, goes to the take-off point (0, 0, 1) in position mode,
switches to speed control in the earth frame and, at --rate Hz, publishes the first velocity of the
MPPI sequence (u_0) on /drone0/motion_reference/twist. At the end it hovers at (0, 0, 1) in position mode,
so the next run can start right away. With --out it writes <out>.json (summary) and <out>.csv (log).

  python3 drone_race_mppi.py --gates /root/arob_ws/src/arob_lab_drones/data/gates.txt --cost progress
"""
import argparse, os, sys, time
from time import sleep
import numpy as np
import rclpy
import rclpy.parameter
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from geometry_msgs.msg import PoseStamped, TwistStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mppi_core.gates import START, read_gates                                      # noqa: E402
from mppi_core.model import acceleration, rotation                                 # noqa: E402
from mppi_core.options import add_args, build, run_info, write_outputs             # noqa: E402

try:                                    # present in the lab image
    from as2_msgs.srv import SetControlMode
    from as2_python_api.drone_interface import DroneInterface
    HAVE_AS2 = True
except ImportError:
    HAVE_AS2 = False


class DroneRaceMPPI(Node):
    def __init__(self, args):
        super().__init__('drone_race_mppi', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.parameter.Parameter.Type.BOOL, args.sim_time)])
        self.args = args
        self.gates = read_gates(args.gates)
        self.track, self.ref, self.mppi, self.race = build(args, self.gates)
        be = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PoseStamped, '/drone0/self_localization/pose', self.on_pose, be)
        self.create_subscription(TwistStamped, '/drone0/self_localization/twist', self.on_twist, be)
        self.pub_twist = self.create_publisher(TwistStamped, '/drone0/motion_reference/twist', 10)
        self.pub_pose = self.create_publisher(PoseStamped, '/drone0/motion_reference/pose', 10)
        latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        # same topics as the lab 3 node, so the RViz configuration of the lab shows them
        self.pub_gates = self.create_publisher(MarkerArray, 'gate_markers', latched)
        self.pub_traj = self.create_publisher(MarkerArray, 'trajectory_markers', latched)
        self.p = self.v = self.prev_p = None
        self.q = np.array([1.0, 0.0, 0.0, 0.0])     # attitude, (q_w, q_x, q_y, q_z)
        self.t0 = None
        self.racing = self.finished = False
        self.compute_ms = []
        self.timer = None
        self.uav = None
        self.in_start_since = None          # watch mode: drone waiting at the take-off point
        self.ready = False
        self.n_events = 0

    # ------------------------------------------------------------------ state
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg):
        p = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        if self.args.cost == 'watch' and not self.racing:
            self.watch_start(p)
        if self.racing and not self.finished and self.prev_p is not None:
            self.race.step(self.now() - self.t0, self.prev_p, p)
            self.report_events()
        self.prev_p, self.p = p, p
        q = msg.pose.orientation
        self.q = np.array([q.w, q.x, q.y, q.z])

    def on_twist(self, msg):
        """Aerostack2 gives the velocity in the axes of the drone (base_link): it is turned to those of the earth."""
        self.v = rotation(self.q) @ np.array([msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z])

    def report_events(self):
        for kind, gate, t, err in self.race.events[self.n_events:]:
            if kind == 'gate':
                self.get_logger().info(f'Gate {gate}/{self.track.N} at t={t:.2f} s, {err:.2f} m from its centre')
            elif kind == 'miss':
                self.get_logger().warn(f'Gate {gate}: plane crossed OUTSIDE the opening at t={t:.2f} s')
            elif kind == 'moved':
                self.get_logger().warn(f'Gate {gate} moved by {self.args.move_offset} at t={t:.2f} s')
                self.draw_gates()
        self.n_events = len(self.race.events)

    def watch_start(self, p):
        """Watch mode: wait until the drone hovers at the take-off point for 1 s, then start the
        clock when it leaves it (same start as t_exit of the MPPI runs)."""
        near = np.linalg.norm(p - self.race.start) < self.race.start_radius
        if near:
            if self.in_start_since is None:
                self.in_start_since = self.now()
            elif self.now() - self.in_start_since > 1.0 and not self.ready:
                self.ready = True
                self.get_logger().info('Drone at the take-off point: timing starts when it leaves it')
        else:
            self.in_start_since = None
            if self.ready:
                self.start_race()

    # ------------------------------------------------------------------ start-up
    def wait_pose(self, timeout=30.0):
        t = time.time()
        while rclpy.ok() and self.p is None and time.time() - t < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.p is not None

    def wait_clock(self, timeout=20.0):
        """With use_sim_time the ROS clock reads 0 until the first /clock message arrives. Taking
        t0 from it then makes the first race time the whole simulation time (the 1196-2242 s races
        of the first run on the PC), so wait for a valid clock."""
        t = time.time()
        while rclpy.ok() and self.get_clock().now().nanoseconds == 0 and time.time() - t < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        ok = self.get_clock().now().nanoseconds > 0
        if not ok:
            self.get_logger().error('No /clock from the simulation (use_sim_time)')
        return ok

    def start_drone(self):
        if self.p is not None and self.p[2] > 0.5:
            self.get_logger().info('Drone already flying: no take-off')
            return True
        if not HAVE_AS2:
            self.get_logger().error('as2_python_api not found: cannot take off')
            return False
        self.get_logger().info('Take-off...')
        self.uav = DroneInterface(drone_id='drone0', use_sim_time=True, verbose=False)
        self.uav.offboard(); self.uav.arm()
        self.uav.takeoff(height=1.0, speed=1.0)
        sleep(1.0)
        return True

    def set_control_mode(self, control_mode, yaw_mode=2, reference_frame=1):
        if not HAVE_AS2:
            return False
        cli = self.create_client(SetControlMode, '/drone0/controller/set_control_mode')
        if not cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('set_control_mode not available')
            return False
        req = SetControlMode.Request()
        req.control_mode.yaw_mode = yaw_mode
        req.control_mode.control_mode = control_mode
        req.control_mode.reference_frame = reference_frame
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        return fut.result() is not None and fut.result().success

    def hold(self, point):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg(); msg.header.frame_id = 'earth'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, point)
        msg.pose.orientation.w = 1.0
        self.pub_pose.publish(msg)

    def go_to_start(self, tol=0.12, settle=1.0, timeout=40.0):
        """Position mode to (0, 0, 1) and wait there, nearly still, so every run starts the same."""
        self.set_control_mode(control_mode=2, yaw_mode=1, reference_frame=1)
        t_begin, ok_since = time.time(), None
        while rclpy.ok() and time.time() - t_begin < timeout:
            self.hold(START)
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.p is None:
                continue
            v = self.v if self.v is not None else np.zeros(3)
            if np.linalg.norm(self.p - np.array(START)) < tol and np.linalg.norm(v) < 0.15:
                ok_since = ok_since or time.time()
                if time.time() - ok_since > settle:
                    return True
            else:
                ok_since = None
        self.get_logger().warn('The drone did not settle at the take-off point; starting anyway')
        return False

    # ------------------------------------------------------------------ markers
    def line(self, ns, mid, pts, rgba, width, frame='earth'):
        m = Marker()
        m.header.frame_id = frame; m.ns = ns; m.id = mid
        m.type = Marker.LINE_STRIP; m.action = Marker.ADD
        m.scale.x = width; m.pose.orientation.w = 1.0
        m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
        m.points = [Point(x=float(q[0]), y=float(q[1]), z=float(q[2])) for q in pts]
        return m

    def draw_gates(self):
        arr = MarkerArray()
        h = self.track.half
        for i, (p_gate, lateral) in enumerate(zip(self.track.p_gate, self.track.lateral)):
            pts = [p_gate + a * lateral + np.array([0, 0, b])
                   for a, b in ((h, h), (-h, h), (-h, -h), (h, -h), (h, h))]
            arr.markers.append(self.line('mppi_gates', i, pts, (0.0, 1.0, 0.0, 1.0), 0.05))
        self.pub_gates.publish(arr)

    def draw_reference(self):
        if self.ref is not None:
            arr = MarkerArray()
            arr.markers.append(self.line('mppi_reference', 0, self.ref.P_arc[::4], (0.6, 0.6, 0.6, 0.8), 0.03))
            self.pub_traj.publish(arr)

    def draw_prediction(self):
        if self.mppi is not None and self.mppi.best_path is not None:
            arr = MarkerArray()
            arr.markers.append(self.line('mppi_prediction', 0, self.mppi.best_path, (0.1, 0.4, 1.0, 1.0), 0.04))
            self.pub_traj.publish(arr)

    # ------------------------------------------------------------------ race
    def start_race(self):
        self.wait_clock()
        self.draw_gates()
        self.draw_reference()
        self.t0 = self.now()
        self.racing = True
        self.timer = self.create_timer(1.0 / self.args.rate, self.on_timer)
        self.get_logger().info(f'Race started: cost={self.args.cost}, {self.track.N} gates, '
                               f'M={self.args.M}, K={self.args.K}, {self.args.rate:.0f} Hz')

    def on_timer(self):
        if self.finished or self.p is None:
            return
        t = self.now() - self.t0
        if self.race.done or (self.args.cost == 'watch' and t > self.args.timeout):
            if not self.race.done:
                self.race.done, self.race.t_end = True, t
            if self.args.cost == 'watch' and not self.race.arrived:
                self.get_logger().warn(
                    f'Time limit of {self.args.timeout:.0f} s: {self.race.gate} of {self.track.N} gates crossed '
                    f'in order; the drone did not finish (back within {self.race.finish_radius} m of (0, 0, 1))')
            self.stop()
            return
        v = self.v if self.v is not None else np.zeros(3)
        if self.args.cost == 'watch':
            self.race.record(t, self.p, v, np.zeros(3), 0.0)
            return
        if t > self.args.timeout:
            self.race.done, self.race.t_end = True, t
            self.stop()
            return
        tic = time.perf_counter()
        u_0 = self.mppi.control(self.p, v, self.race.gate, t, acceleration(self.q))
        ms = 1e3 * (time.perf_counter() - tic)
        self.compute_ms.append(ms)
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg(); msg.header.frame_id = 'earth'
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = map(float, u_0)
        self.pub_twist.publish(msg)
        self.race.record(t, self.p, v, u_0, ms)
        if len(self.race.log) % 2 == 0:
            self.draw_prediction()

    def stop(self):
        """From the timer: stop the loop and the drone. The switch to position mode (a service
        call) is made from main(), outside the callbacks."""
        self.finished = True
        if self.timer is not None:
            self.timer.cancel()
        if self.args.cost != 'watch':
            zero = TwistStamped(); zero.header.frame_id = 'earth'
            zero.header.stamp = self.get_clock().now().to_msg()
            self.pub_twist.publish(zero)

    def results(self):
        summary = self.race.summary(self.compute_ms, period_ms=1000.0 / self.args.rate,
                                    **run_info(self.args, self.gates), simulator='gazebo',
                                    ref_duration=round(self.ref.duration, 3) if self.ref is not None else None)
        write_outputs(self.args.out, summary, self.race.log)
        self.get_logger().info(
            f"RESULT {'OK' if summary['ok'] else 'FAIL'}: lap {summary['lap_time_exit']} s "
            f"(race {summary['lap_time']} s), gates {summary['gates_ok']}/{summary['n_gates']}, "
            f"misses {summary['misses']}, gate error mean/max {summary['gate_err_mean']}/{summary['gate_err_max']} m, "
            f"compute {summary['compute_ms_median']}/{summary['compute_ms_p95']} ms (median/p95)")
        if (summary.get('overrun_frac') or 0) > 0.05:
            self.get_logger().warn(
                f"The MPPI took longer than the {1000.0 / self.args.rate:.0f} ms cycle in "
                f"{100 * summary['overrun_frac']:.0f} % of the iterations: the loop ran slower than "
                f"{self.args.rate:.0f} Hz. Close RViz, minimise Gazebo or lower --M.")
        return summary


def main(argv=None):
    ap = argparse.ArgumentParser(description='Drone race with MPPI: gate progress, tracking, contour or the three together')
    add_args(ap)
    ap.add_argument('--sim-time', type=lambda x: x.lower() in ('1', 'true', 'yes'), default=True)
    ap.add_argument('--no-start', action='store_true', help='do not go to (0, 0, 1) before the race')
    ap.add_argument('--only-start', action='store_true',
                    help='take off if needed, go to (0, 0, 1) in position mode and exit')
    args, _ = ap.parse_known_args(argv)
    rclpy.init()
    node = DroneRaceMPPI(args)
    try:
        if not node.wait_pose():
            node.get_logger().error('No pose on /drone0/self_localization/pose: is the simulation running?')
            return 2
        if not node.wait_clock():
            return 2
        if args.only_start:
            ok = node.start_drone() and node.go_to_start()
            for _ in range(5):
                node.hold(START)
                rclpy.spin_once(node, timeout_sec=0.05)
            if ok:
                node.get_logger().info('Drone hovering at the take-off point (0, 0, 1) in position mode')
            return 0 if ok else 1
        if args.cost == 'watch':
            node.get_logger().info('Watch mode: waiting for the drone at the take-off point...')
            while rclpy.ok() and not node.finished:
                rclpy.spin_once(node, timeout_sec=0.05)
            node.results()
            return 0
        if not node.start_drone():
            return 2
        if not args.no_start:
            node.go_to_start()
        if not node.set_control_mode(control_mode=3, yaw_mode=2, reference_frame=1):
            node.get_logger().error('Could not switch to speed control')
            return 2
        node.start_race()
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
        # hover at the take-off point in position mode
        node.set_control_mode(control_mode=2, yaw_mode=1, reference_frame=1)
        for _ in range(10):
            node.hold(START)
            rclpy.spin_once(node, timeout_sec=0.05)
        node.results()
        return 0
    except KeyboardInterrupt:
        return 1
    finally:
        if node.uav is not None:
            try:
                node.uav.shutdown()
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
