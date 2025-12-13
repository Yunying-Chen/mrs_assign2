import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
import time
from cf_lab.consensus import *

class ConsensusNode(Node):
    def __init__(self, prefix):
        super().__init__('consensus_node')

        self.declare_parameter('num_of_robots', 4)               
        self.num_of_robots = self.get_parameter('num_of_robots').get_parameter_value().integer_value

        self.subs_pose = {}
        self.pubs = {}
        self.cf_dict = {}
        self.robots_setup()
        time.sleep(2.0) # wait for all topics to be ready
        self.consensus = None
        self.dt = 0.5  # seconds
        self.timer = self.create_timer(self.dt, self.consensus_callback)

    def robots_setup(self):
        for sub in self.subs_pose.values():
            self.destroy_subscription(sub)
        for pub in self.pubs.values():
            self.destroy_publisher(pub)
        self.subs_pose.clear()
        self.pubs.clear()

        for i in range(1, self.num_of_robots + 1):
            self.cf_dict[i] = Crazyflie(i)
            self.subs_pose[i] = self.create_subscription(PoseStamped, f"/cf_{i}/pose", self.robot_pose_callback(i), 10)
            self.pubs[i] = self.create_publisher(Twist, f"/cf_{i}/cmd_vel", 10)
    
    def robot_pose_callback(self, robot_id):
        def callback(pose_data):
            curr_time = pose_data.header.stamp
            cf_pose = pose_data.pose.position
            position = np.array([cf_pose.x, cf_pose.y, cf_pose.z])
            self.cf_dict[robot_id].set_position(position)
        return callback
    
    def consensus_callback(self):
        # for i in range(1, self.num_of_robots + 1):
        #     self.get_logger().info(f" Robot {i} position: {self.cf_dict[i].get_position()} ")
        if self.consensus is None and len(self.cf_dict) == self.num_of_robots:
            self.consensus = Consensus_class(self.cf_dict)
        if self.consensus is not None:
            updated_cf = self.consensus.update_crazyflies()
            for cf_id, cf_values in updated_cf.items():
                # self.get_logger().info(f'Crazyflie {cf_id} velocity: {cf.velocity}')
                cmd_msg = Twist()
                cmd_msg.linear.x = cf_values.velocity[0]
                cmd_msg.linear.y = cf_values.velocity[1]
                self.pubs[cf_id].publish(cmd_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ConsensusNode("consensus_node")
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()