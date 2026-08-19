#!/usr/bin/env python3
"""用真值位姿(/odom_gt)累积 /lidar3d/points 成一张干净的世界系 3D 点云地图(给 3D-BBS 当先验)。

sub /lidar3d/points (PointCloud2, lidar_link 系) + /odom_gt (Odometry, 世界系底盘位姿)
每帧: point_world = T_world_base(odom_gt) ∘ T_base_lidar(0,0,0.35) ∘ point_lidar
体素下采样后 SIGINT 存 PCD(二进制 float32 xyz)。

    python3 gt_map_builder.py --voxel 0.1        # 默认存到 <repo>/maps/house3d.pcd
    python3 gt_map_builder.py --out /别处/house3d.pcd --voxel 0.1
"""
import argparse, signal, struct, math
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry

LIDAR_Z = 0.35  # base_link -> lidar_link

# tools/gt_map_builder.py -> 上两级是仓库根 -> <repo>/maps/house3d.pcd
DEFAULT_OUT = Path(__file__).resolve().parent.parent / "maps" / "house3d.pcd"


def quat_to_R(x, y, z, w):
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)]])


class GTMap(Node):
    def __init__(self, out, voxel):
        super().__init__("gt_map_builder")
        self.out = out; self.voxel = voxel
        self.pose = None          # (t, x,y,z, R)
        self.acc = []             # list of Nx3 world points (voxel-keyed dict for dedup)
        self.grid = {}            # voxel key -> point (dedup)
        self.create_subscription(Odometry, "/odom_gt", self.on_odom, 20)
        self.create_subscription(PointCloud2, "/lidar3d/points", self.on_cloud, qos_profile_sensor_data)
        self.get_logger().info("gt_map_builder: accumulating (drive the robot; Ctrl-C to save)")

    def on_odom(self, m):
        p = m.pose.pose
        R = quat_to_R(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
        self.pose = (np.array([p.position.x, p.position.y, p.position.z]), R)

    def on_cloud(self, msg):
        if self.pose is None:
            return
        t, R = self.pose
        arr = np.frombuffer(msg.data, dtype=np.float32).reshape(-1, msg.point_step // 4)[:, 0:3]
        good = np.isfinite(arr).all(axis=1) & (np.abs(arr).sum(axis=1) > 1e-6)
        arr = arr[good]
        if len(arr) == 0:
            return
        # lidar_link -> base_link (just +z) -> world
        pl = arr.copy(); pl[:, 2] += LIDAR_Z
        pw = (R @ pl.T).T + t
        # voxel dedup
        keys = np.floor(pw / self.voxel).astype(np.int64)
        for k, p in zip(map(tuple, keys), pw):
            if k not in self.grid:
                self.grid[k] = p

    def save(self):
        pts = np.array(list(self.grid.values()), dtype=np.float32)
        n = len(pts)
        hdr = ("# .PCD v0.7 - Point Cloud Data\nVERSION 0.7\nFIELDS x y z\n"
               "SIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
               f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n")
        with open(self.out, "wb") as f:
            f.write(hdr.encode()); f.write(pts.tobytes())
        self.get_logger().info(f"[saved] {self.out}  {n} points (voxel {self.voxel}m)")


def main():
    ap = argparse.ArgumentParser()
    # 默认从本脚本位置推导(<repo>/maps/house3d.pcd),不写死某台机器的绝对路径
    ap.add_argument("--out", default=str(DEFAULT_OUT))
    ap.add_argument("--voxel", type=float, default=0.1)
    args = ap.parse_args()
    rclpy.init()
    node = GTMap(args.out, args.voxel)
    stop = {"v": False}
    signal.signal(signal.SIGINT, lambda *a: stop.__setitem__("v", True))
    signal.signal(signal.SIGTERM, lambda *a: stop.__setitem__("v", True))
    try:
        while rclpy.ok() and not stop["v"]:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.save(); node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
