from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    drones = [1, 2, 3, 4]  # cf_1 to cf_4

    nodes = []

    for i in drones:
        prefix = f"/cf_{i}"
        nodes.append(
            Node(
                package="cf_lab",
                executable="vel_mux",
                namespace=prefix,
                name="vel_mux",
                output="screen",
                parameters=[
                    {"robot_prefix": prefix},
                    {"hover_height": 0.5},
                    {"incoming_twist_topic": f"{prefix}/cmd_vel"},
                ],
                remappings=[
                    ("/cmd_vel", f"{prefix}/cmd_vel"),
                ],
            )
        )
        nodes.append(
            Node(
                package="cf_lab",
                executable="take_off",
                namespace=prefix,
                name="take_off",
                output="screen",
                parameters=[
                    {"robot_prefix": prefix},
                ],
            )
        )

    return LaunchDescription(nodes)