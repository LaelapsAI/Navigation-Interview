"""Read the bag offline into numpy, no ROS graph needed (needs the ROS Python env sourced).

    from bag_reader import clouds, images, TfTree
    tf = TfTree(BAG)                       # all of /tf + /tf_static, interpolated lookups
    for t, xyz_i_ring in clouds(BAG):      # t in seconds; columns x y z intensity ring (lidar frame)
        T = tf.lookup('base_link', 'front_lidar_link', t)   # 4x4
"""
import bisect
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2

DEFAULT_BAG = "/data/ground_seg_20261202_130740"


def _reader(bag, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    while r.has_next():
        name, data, stamp = r.read_next()
        yield name, deserialize_message(data, get_message(types[name])), stamp * 1e-9


def clouds(bag=DEFAULT_BAG, topic="/platform/points/fused"):
    """Yield (t, Nx5 float32: x y z intensity ring) in the cloud's own frame (front_lidar_link)."""
    for _, m, t in _reader(bag, [topic]):
        a = point_cloud2.read_points(m, field_names=("x", "y", "z", "intensity", "ring"), skip_nans=True)
        yield t, np.column_stack([a[k].astype(np.float32) for k in ("x", "y", "z", "intensity", "ring")])


def images(bag=DEFAULT_BAG, topic="/platform/camera/front/image_raw"):
    """Yield (t, HxWx3 uint8 BGR)."""
    for _, m, t in _reader(bag, [topic]):
        yield t, np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)


def _mat(tr):
    q, p = tr.rotation, tr.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                  [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                  [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = (p.x, p.y, p.z)
    return T


class TfTree:
    """Parent->child transforms from /tf and /tf_static; lookup(target, source, t) = T_target<-source.
    Nearest-sample (no interpolation): /tf runs at ~550 Hz, which is plenty."""

    def __init__(self, bag=DEFAULT_BAG):
        self.parent, self.static, self.dyn = {}, {}, {}
        for name, m, _ in _reader(bag, ["/tf", "/tf_static"]):
            for x in m.transforms:
                p, c = x.header.frame_id, x.child_frame_id
                self.parent[c] = p
                if name == "/tf_static":
                    self.static[c] = _mat(x.transform)
                else:
                    t = x.header.stamp.sec + x.header.stamp.nanosec * 1e-9
                    ts, ms = self.dyn.setdefault(c, ([], []))
                    ts.append(t); ms.append(_mat(x.transform))

    def _up(self, frame, t):  # T_parent<-frame
        if frame in self.static:
            return self.static[frame]
        ts, ms = self.dyn[frame]
        i = min(bisect.bisect_left(ts, t), len(ts) - 1)
        if i > 0 and abs(ts[i-1] - t) < abs(ts[i] - t):
            i -= 1
        return ms[i]

    def _to_root(self, frame, t):  # T_root<-frame
        T = np.eye(4)
        while frame in self.parent:
            T = self._up(frame, t) @ T
            frame = self.parent[frame]
        return T, frame

    def lookup(self, target, source, t):
        Ts, rs = self._to_root(source, t)
        Tt, rt = self._to_root(target, t)
        assert rs == rt, f"no common root: {rs} vs {rt}"
        return np.linalg.inv(Tt) @ Ts
