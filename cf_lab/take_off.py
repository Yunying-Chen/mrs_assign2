import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time

class TakeOff(Node):
    def __init__(self, prefix):
        super().__init__('take_off')
        self.declare_parameter('robot_prefix', '/cf')
        robot_prefix  = self.get_parameter('robot_prefix').value
        self.publisher_ = self.create_publisher(Twist, f'{robot_prefix}/cmd_vel', 10)
        msg = Twist()
        msg.linear.z = 0.5   # trigger takeoff

        # publish once
        time.sleep(1.0)
        self.publisher_.publish(msg)
        self.get_logger().info(f"Takeoff triggered for {robot_prefix}")

def main():
    rclpy.init()
    node = TakeOff("/cf_1")
    rclpy.spin_once(node, timeout_sec=1.0)
    rclpy.shutdown()

    