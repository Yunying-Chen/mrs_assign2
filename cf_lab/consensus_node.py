import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
import time
from cf_lab.consensus import *
from std_msgs.msg import String
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker

class ConsensusNode(Node):
    def __init__(self, prefix):
        super().__init__('consensus_node')

        self.declare_parameter('num_of_robots', 4)               
        self.num_of_robots = self.get_parameter('num_of_robots').get_parameter_value().integer_value

        self.subs_pose = {}
        self.pubs = {}
        self.cf_dict = {}
        self.vel_vis = {}
        
        self.consensus = None
        self.dt = 0.5  # seconds
        self.timer = self.create_timer(self.dt, self.consensus_callback)
        self.adjacency_matrix = np.ones((self.num_of_robots,self.num_of_robots))
        self.adjacency_matrix = [
                [0.0, 1.0, 1.0, 1.0],
                [1.0, 0.0, 1.0, 1.0],
                [1.0, 1.0, 0.0, 1.0],
                [1.0, 1.0, 1.0, 0.0],
            ]

        # self.formation = [
        #         [0.0, 0.0, 0.0],
        #         [2.0, 0.0, 0.0],
        #         [2.0, 2.0, 0.0],
        #         [0.0, 2.0, 0.0],
        #     ]
        self. formation = None
        self.goal = None
        self.formation_sub = self.create_subscription(String,'/formation_cmd',self.formation_callback,10)
        self.adjacent_sub = self.create_subscription(String,'/adjacent_cmd',self.adjacent_callback,10)
        self.goal_sub = self.create_subscription(Point,'/goal',self.goal_callback,10)
        self.goal_marker_pub = self.create_publisher(Marker,'/goal_marker',10)
        for i in range(1,self.num_of_robots+1):
            self.vel_vis[i] = self.create_publisher(Twist, f"/cf_{i}/consensus", 10)
        self.cf_colors = {
            1: (1.0, 0.0, 0.0),  # red
            2: (0.0, 1.0, 0.0),  # green
            3: (0.0, 0.0, 1.0),  # blue
            4: (1.0, 1.0, 0.0),  # yellow
        }
        self.traj_marker_pub = self.create_publisher(Marker,'/traj_marker',10)
        self.traj_points = {}
        self.traj_markers = {}
        self.robots_setup()
        time.sleep(2.0) # wait for all topics to be ready
        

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
            self.traj_markers[i] = self.init_traj_marker(i)
            self.traj_points[i] = []

    def init_traj_marker(self, cf_id):
        marker = Marker()
        marker.header.frame_id = "world"   
        marker.ns = f"traj_cf_{cf_id}"
        marker.id = cf_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD

        marker.scale.x = 0.03  # line width
        r, g, b = self.cf_colors.get(cf_id, (1.0, 1.0, 1.0))
        marker.color.r = r
        marker.color.g = g
        marker.color.b = b
        marker.color.a = 1.0

        return marker

    def update_traj_marker(self, cf):
        p = Point()
        p.x = cf.position[0]
        p.y = cf.position[1]
        p.z = cf.position[2]
        MAX_POINTS = 200
        self.traj_points[cf.id].append(p)
        if len(self.traj_points[cf.id]) >= MAX_POINTS:
            self.traj_points[cf.id].pop(0)


        marker = self.traj_markers[cf.id]
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.points = self.traj_points[cf.id]

        self.traj_marker_pub.publish(marker)

    def robot_pose_callback(self, robot_id):
        def callback(pose_data):
            curr_time = pose_data.header.stamp
            cf_pose = pose_data.pose.position
            position = np.array([cf_pose.x, cf_pose.y, cf_pose.z])
            self.cf_dict[robot_id].set_position(position)
            self.update_traj_marker(self.cf_dict[robot_id])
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
            # self.adjacency_matrix = np.ones((self.num_of_robots,self.num_of_robots))
            self.adjacency_matrix = [
                [0, 1.0, 1.0, 1.0],
                [1, 0.0, 1.0, 1.0],
                [1, 1.0, 0.0, 1.0],
                [1, 1.0, 1.0, 0.0],
            ]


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
                [-2.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [4.0, 0.0, 0.0],
            ]

        elif cmd == "square":
            self.formation = [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ]

        elif cmd == "triangle":
            L = 4.0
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

    def data_visalize(cf_dict):
        current_id = 1
        current_cf = cf_dict[current_id]
        for idx in range(1, len(self.cf_dict)+1):
            if idx == current_id:
                continue
            aij = self.adjacency_matrix[current_id-1][idx-1]
            if self.formation:
                consensus_vel += aij * ((self.cf_dict[idx].position - current_cf.position)- (np.array(self.formation[idx-1]) - np.array(self.formation[current_id-1])))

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

# ros2 bag record /cf_1/pose /cf_2/pose /cf_3/pose  /cf_4/pose