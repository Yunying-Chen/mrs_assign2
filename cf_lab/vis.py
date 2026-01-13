from rosbags.rosbag2 import Reader
from rosbags.typesys import get_typestore, Stores
import matplotlib.pyplot as plt
import numpy as np

bag_path = "rosbag2_2026_01_12-18_22_47"

topics = {
    "/cf_1/pose": [],
    "/cf_2/pose": [],
    "/cf_3/pose": [],
    "/cf_4/pose": [],
}

typestore = get_typestore(Stores.ROS2_HUMBLE)
with Reader(bag_path) as reader:
    for connection, timestamp, rawdata in reader.messages():
        if connection.topic in topics:
            msg = typestore.deserialize_cdr(rawdata, connection.msgtype)
            topics[connection.topic].append(
                (msg.pose.position.x, msg.pose.position.y)
            )

# Plot
plt.figure(figsize=(6,6))
for topic, traj in topics.items():
    traj = np.array(traj)
    plt.plot(traj[:,0], traj[:,1], label=topic)

plt.xlabel("x [m]")
plt.ylabel("y [m]")
plt.title("Agent trajectories (x–y)")
plt.axis("equal")
plt.grid(True)
plt.legend()
plt.show()