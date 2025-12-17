import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time

class Landing(Node):
    def __init__(self, prefix):
        super().__init__('Landing')
        self.declare_parameter('robot_prefix', '/cf')
        robot_prefix  = self.get_parameter('robot_prefix').value
        self.declare_parameter('num_of_robots', 4)
        self.num_of_robots =  self.get_parameter('num_of_robots').value
        for idx in range(1, self.num_of_robots + 1):
            self.publisher_ = self.create_publisher(Twist, f'{robot_prefix}_{idx}/cmd_vel', 10)
            msg = Twist()
            msg.linear.z = -1.0   # trigger Landing

            # publish once
            time.sleep(1.0)
            self.publisher_.publish(msg)
            self.get_logger().info(f"Landing triggered for '{robot_prefix}_{idx}/cmd_vel'")

def main():
    rclpy.init()
    node = Landing("/cf_1")
    rclpy.spin_once(node, timeout_sec=1.0)
    rclpy.shutdown()

    