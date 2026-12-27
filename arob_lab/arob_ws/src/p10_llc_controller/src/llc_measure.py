import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseWithCovarianceStamped
import math
import csv
from rclpy.executors import ExternalShutdownException

class LLCMeasureNode(Node):
    def __init__(self):
        super().__init__('llc_measure')
        self.path = []
        self.errors = []
        
        self.plan_suscriber = self.create_subscription(Path, '/plan',
            self.plan_callback,   # callback
            10        # QoS queue size
        )
        self.amcl_suscriber = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
            self.pose_callback,   # callback
            10        # QoS queue size
        )
        
    def plan_callback(self, msg):
        self.path = []
        for p in msg.poses:
            self.path.append((p.pose.position.x, p.pose.position.y))

    def distance_to_segment(self, px, py, ax, ay, bx, by):

        dx = bx - ax
        dy = by - ay
        length_squared = dx**2 + dy**2

        if length_squared == 0:
            return math.hypot(px - ax, py - ay)

        # Distance from the point to the line
        t = ((px - ax)*dx + (py - ay)*dy) / length_squared
        t = max(0.0, min(1.0, t))
        qx = ax + t*dx
        qy = ay + t*dy

        return math.hypot(px - qx, py - qy)

    def pose_callback(self, msg):

        if len(self.path) < 2:
            return

        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y
        distances = []

        for i in range(len(self.path) - 1):
            ax, ay = self.path[i]
            bx, by = self.path[i + 1]
            distance = self.distance_to_segment(px, py, ax, ay, bx, by)
            distances.append(distance)

        error = min(distances)
        self.errors.append(error)
        self.get_logger().info(f'Cross-track error: {error:.4f} m')

    def save_results(self):

        if not self.errors:
            print('No measurements collected')
            return

        mean_error = sum(self.errors) / len(self.errors)
        max_error = max(self.errors)

        print('\n--- RESULTS ---')
        print(f'Samples: {len(self.errors)}')
        print(f'Mean error: {mean_error:.4f} m')
        print(f'Max error: {max_error:.4f} m')

        with open('cross_track_results.csv', 'w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(['samples', 'mean_error', 'max_error'])
            writer.writerow([len(self.errors), mean_error, max_error])
                
def main(args=None):
    rclpy.init(args=args)
    node = LLCMeasureNode()
    print('LLC Measure Node launched')
    # Just in case we use SIGINT (ctrl+C)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.save_results()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

        
if __name__ == '__main__':
    main()