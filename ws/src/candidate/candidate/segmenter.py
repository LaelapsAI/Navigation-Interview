"""Plumbing only: lidar in, TF to base_link, ground/obstacle clouds + a traversability grid out.

Replace `segment()` with your approach. Run:  ros2 run candidate segmenter --ros-args -p use_sim_time:=true
Outputs (view them next to the recorded baseline in RViz):
  /candidate/ground_points    PointCloud2, base_link
  /candidate/obstacle_points  PointCloud2, base_link
  /candidate/traversability   OccupancyGrid, base_link frame, 0 free .. 100 lethal, -1 unknown (optional)
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener
from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud


def segment(xyz: np.ndarray, intensity: np.ndarray, ring: np.ndarray):
    """xyz: Nx3 in base_link (x forward, z up). Return (ground_mask, obstacle_mask), boolean, length N.

    Placeholder: everything is an obstacle. That is the wrong answer on purpose.
    """
    ground = np.zeros(len(xyz), bool)
    return ground, ~ground


class Segmenter(Node):
    def __init__(self):
        super().__init__("segmenter")
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.ground_pub = self.create_publisher(PointCloud2, "/candidate/ground_points", 1)
        self.obst_pub = self.create_publisher(PointCloud2, "/candidate/obstacle_points", 1)
        self.grid_pub = self.create_publisher(OccupancyGrid, "/candidate/traversability", 1)
        self.create_subscription(PointCloud2, "/platform/points/fused", self.on_cloud, qos_profile_sensor_data)

    def on_cloud(self, msg: PointCloud2):
        try:
            tf = self.buf.lookup_transform("base_link", msg.header.frame_id, msg.header.stamp)
        except Exception as e:  # tf not there yet / extrapolation
            self.get_logger().warn(f"tf: {e}", throttle_duration_sec=2.0)
            return
        a = point_cloud2.read_points(do_transform_cloud(msg, tf), skip_nans=True)
        xyz = np.column_stack([a["x"], a["y"], a["z"]]).astype(np.float32)
        ground, obst = segment(xyz, a["intensity"], a["ring"])
        hdr = msg.header
        hdr.frame_id = "base_link"
        self.ground_pub.publish(point_cloud2.create_cloud_xyz32(hdr, xyz[ground]))
        self.obst_pub.publish(point_cloud2.create_cloud_xyz32(hdr, xyz[obst]))


def main():
    rclpy.init()
    rclpy.spin(Segmenter())


if __name__ == "__main__":
    main()
