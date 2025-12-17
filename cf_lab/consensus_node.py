import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
import time
from cf_lab.consensus import *
from std_msgs.msg import String
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker
import numpy as np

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
        self.adjacency_matrix = np.ones((self.num_of_robots,self.num_of_robots))
        self.formation = None
        self.goal = None
        self.formation_sub = self.create_subscription(String,'/formation_cmd',self.formation_callback,10)
        self.adjacent_sub = self.create_subscription(String,'/adjacent_cmd',self.adjacent_callback,10)
        self.goal_sub = self.create_subscription(Point,'/goal',self.goal_callback,10)
        self.goal_marker_pub = self.create_publisher(Marker,'/goal_marker',10)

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

    def goal_callback(self, msg: Point):
        self.goal = np.array([msg.x, msg.y, msg.z])
        self.get_logger().info(
            f"Received new goal: {self.goal}"
        )
        marker = Marker()
        marker.header.frame_id = "world"   
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = "goal"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = msg.x
        marker.pose.position.y = msg.y
        marker.pose.position.z = msg.z
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.2
        marker.scale.y = 0.2
        marker.scale.z = 0.2

        marker.color.r = 0.0
        marker.color.g = 0.0
        marker.color.b = 1.0
        marker.color.a = 1.0

        self.goal_marker_pub.publish(marker)

        self.get_logger().info(f"Visualizing goal at {self.goal}")

    def adjacent_callback(self, msg: String):
        cmd = msg.data.lower().strip()
        self.get_logger().info(f"Received adjacent command: {cmd}")

        if cmd == "fully_connected":
            self.adjacency_matrix = np.ones((self.num_of_robots,self.num_of_robots))

        elif cmd == "stubborn":
            self.adjacency_matrix = [
                [0, 0.0, 0.0, 0.0],
                [1, 0.0, 0.0, 0.0],
                [1, 0.0, 0.0, 0.0],
                [1, 0.0, 0.0, 0.0],
            ]

        

        else:
            self.get_logger().warn(f"Unknown adjacent: {cmd}")

    def formation_callback(self, msg: String):
        cmd = msg.data.lower().strip()
        self.get_logger().info(f"Received formation command: {cmd}")

        if cmd == "line":
            self.formation = [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [3.0, 0.0, 0.0],
            ]

        elif cmd == "square":
            self.formation = [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ]

        elif cmd == "triangle":
            L = 1.0
            h = np.sqrt(3) / 2 * L

            self.formation = [
                [0.0, 0.0, 0.0],       
                [L, 0.0, 0.0],         
                [L/2, h, 0.0],          
                [L/2, h/3, 0.0],        
            ]

        else:
            self.get_logger().warn(f"Unknown formation: {cmd}")
    
    def consensus_callback(self):
       
        if self.consensus is None and len(self.cf_dict) == self.num_of_robots:
            self.consensus = Consensus_class()
        if self.consensus is not None:
            updated_cf = self.consensus.update_crazyflies(self.cf_dict,self.adjacency_matrix,self.formation,self.goal)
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



# ros2 topic pub /formation_cmd std_msgs/msg/String "data: 'square'"
# ros2 topic pub /formation_cmd std_msgs/msg/String "data: 'line'"
# ros2 topic pub /goal geometry_msgs/msg/Point "{x: 4.0, y: 4.0, z: 0.5}"
# ros2 topic pub /adjacent_cmd std_msgs/msg/String "data: 'stubborn'"