import json
from pathlib import Path
import statistics
import time

import rclpy
import tf2_geometry_msgs
from geometry_msgs.msg import PointStamped
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from tf2_ros import Buffer, TransformException, TransformListener

rclpy.init(args=[])
node = rclpy.create_node("held_jaw_contact_audit")
node.set_parameters([Parameter("use_sim_time", value=True)])
buffer = Buffer()
listener = TransformListener(buffer, node)
samples = []
def on_contacts(msg):
    if len(samples) < 10000:
        samples.append(msg)
sub = node.create_subscription(Contacts, "/bluerov2/target_contacts", on_contacts, qos_profile_sensor_data)
try:
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
    rows = {}
    for msg in samples:
        for contact in msg.contacts:
            names = (contact.collision1.name, contact.collision2.name)
            target = any(name.split("::")[0] == "carry_sphere_test" for name in names)
            link = next((name.split("::")[1] for name in names
                         if "jaw_tip_collision" in name and len(name.split("::")) >= 3), None)
            if not target or not link:
                continue
            for p in contact.positions:
                point = PointStamped()
                point.header.frame_id = "world"
                point.header.stamp = msg.header.stamp
                point.point.x, point.point.y, point.point.z = p.x,p.y,p.z
                try:
                    q = buffer.transform(point,link).point
                except TransformException:
                    continue
                rows.setdefault(link,[]).append((q.x,q.y,q.z))
    result = {"samples":len(samples),"links":{},"tip_box_half_width_x_m":.003}
    for link, pts in rows.items():
        result["links"][link] = {
            "count":len(pts), "median_xyz_m":[statistics.median(axis) for axis in zip(*pts)],
            "min_xyz_m":[min(axis) for axis in zip(*pts)],
            "max_xyz_m":[max(axis) for axis in zip(*pts)],
        }
    print(json.dumps(result,indent=2))
finally:
    node.destroy_node()
    rclpy.shutdown()
