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
