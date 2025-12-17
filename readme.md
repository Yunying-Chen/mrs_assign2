# MRS_Lab2
Consensus protocol and Decentralized auction

## Consensus protocol

1. Create a python package under ``src`` 

```
ros2 pkg create --build-type ament_python cf_lab
```

2. Build the package under ``ros2_ws``
```
colcon build
source install/setup.bash
```

3. Run Take Off launch file
```
ros2 launch cf_lab vel_mux_multi.launch.py
```

4. Run Consensus Node
```
ros2 run cf_lab consensus_node
```

5. Changing different formation
```
ros2 topic pub /formation_cmd std_msgs/msg/String "data: 'square'"
ros2 topic pub /formation_cmd std_msgs/msg/String "data: 'line'"
ros2 topic pub /formation_cmd std_msgs/msg/String "data: 'triangle'"
```

6. Changing different adjacent
```
ros2 topic pub /adjacent_cmd std_msgs/msg/String "data: 'fully_connected'"
ros2 topic pub /adjacent_cmd std_msgs/msg/String "data: 'stubborn'"
```

7. Navigate to goal
```
ros2 topic pub /goal geometry_msgs/msg/Point "{x: 4.0, y: 4.0, z: 1.0}"
```

### Task:

Change the adjacenet matrix and draw your directed graph corresponds to the adjacenet matrix.
Explore how different directed communication topologies influence the behavior of
the consensus protocol. Define at least three different topologies and repeat the experiment in
simulation. Record the trajectories of the robots and plot them.