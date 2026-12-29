"""class AerostackDrone: the drone of the lab, with ROS 2 and Aerostack2. It knows its state, takes off, changes the control
mode and sends commands. The two kinds of race, MPPIRace and Lab3Race, start from this class."""
import sys
import time
import numpy as np
import rclpy
from as2_msgs.srv import SetControlMode
from as2_python_api.drone_interface import DroneInterface
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import MarkerArray

from .gates import START
from .lab_model import rotation

# Control modes of Aerostack2: (control_mode, yaw_mode). The frame is always the earth (1)
POSITION = (2, 1)
SPEED = (3, 2)


class AerostackDrone(Node):
    def __init__(self, name):
        super().__init__(name, parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.p = None                                               # position (m)
        self.v = np.zeros(3)                                        # velocity in the axes of the earth (m/s)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])                     # attitude, (q_w, q_x, q_y, q_z)
        self.interface = None

        sensor = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PoseStamped, '/drone0/self_localization/pose', self.on_pose, sensor)
        self.create_subscription(TwistStamped, '/drone0/self_localization/twist', self.on_twist, sensor)
        self.velocity_publisher = self.create_publisher(TwistStamped, '/drone0/motion_reference/twist', 10)
        self.position_publisher = self.create_publisher(PoseStamped, '/drone0/motion_reference/pose', 10)
        self.mode_client = self.create_client(SetControlMode, '/drone0/controller/set_control_mode')
        kept = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.gate_publisher = self.create_publisher(MarkerArray, 'gate_markers', kept)
        self.path_publisher = self.create_publisher(MarkerArray, 'trajectory_markers', kept)

    # -------------------------------------------------------------------------------------------------- state
    def on_pose(self, message):
        position, orientation = message.pose.position, message.pose.orientation
        self.p = np.array([position.x, position.y, position.z])
        self.q = np.array([orientation.w, orientation.x, orientation.y, orientation.z])

    def on_twist(self, message):
        """Aerostack2 gives the velocity in the axes of the drone. Here it is turned to those of the earth."""
        velocity = message.twist.linear
        self.v = rotation(self.q) @ np.array([velocity.x, velocity.y, velocity.z])

    def now(self):
        """Time of the simulation (s)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, seconds):
        """Receives messages during that time, in seconds of the computer."""
        end = time.time() + seconds
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    # ------------------------------------------------------------------------------------------------ actions
    def get_ready(self):
        """Waits for the simulation, takes off if the drone is on the ground, and leaves it still at the take-off point."""
        end = time.time() + 30
        while self.p is None or self.now() == 0:
            self.spin_for(0.1)
            if time.time() > end:
                sys.exit('The drone does not answer. Is the simulation running? Start it with: bash entorno.sh restart')
        if self.p[2] < 0.5:
            print('Take-off', flush=True)
            self.interface = DroneInterface(drone_id='drone0', use_sim_time=True, verbose=False)
            self.interface.offboard()
            self.interface.arm()
            self.interface.takeoff(height=1.0, speed=1.0)
        self.go_to_start()

    def go_to_start(self):
        """In position mode, goes to the take-off point and waits there until it has been still for one second."""
        self.set_mode(POSITION)
        still_since = time.time()
        end = time.time() + 40
        while rclpy.ok() and time.time() - still_since < 1.0:
            self.hold_position(START)
            self.spin_for(0.1)
            if np.linalg.norm(self.p - START) > 0.12 or np.linalg.norm(self.v) > 0.15:
                still_since = time.time()
            if time.time() > end:
                print('The drone is not still at the take-off point, but the race starts anyway', flush=True)
                return

    def set_mode(self, mode):
        """Asks Aerostack2 for the position or the speed mode."""
        request = SetControlMode.Request()
        request.control_mode.control_mode, request.control_mode.yaw_mode = mode
        request.control_mode.reference_frame = 1
        if not self.mode_client.wait_for_service(timeout_sec=5.0):
            sys.exit('Aerostack2 does not answer. Start the simulation again with: bash entorno.sh restart')
        answer = self.mode_client.call_async(request)
        rclpy.spin_until_future_complete(self, answer, timeout_sec=5.0)

    def send_velocity(self, u):
        """Velocity command, in the axes of the earth. The drone does not turn: it always looks at x."""
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'earth'
        message.twist.linear.x, message.twist.linear.y, message.twist.linear.z = [float(value) for value in u]
        self.velocity_publisher.publish(message)

    def hold_position(self, p):
        """Position command."""
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'earth'
        message.pose.position.x, message.pose.position.y, message.pose.position.z = [float(value) for value in p]
        message.pose.orientation.w = 1.0
        self.position_publisher.publish(message)

    def close(self):
        if self.interface is not None:
            self.interface.shutdown()
        self.destroy_node()
