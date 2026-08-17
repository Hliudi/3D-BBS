#!/usr/bin/env python3
"""Launch the 3D-BBS (CPU) global relocalizer on its own.

This starts ONLY the relocalizer (executable `relocalizer_node`, ROS node name
`bbs3d_relocalizer`). It does NOT start odometry or a LiDAR driver.

It ASSUMES the following are already running (e.g. from the fastlio_gazebo_sim repo):
  * FAST-LIO  -> publishes the TF chain  odom -> base_link -> lidar_link
  * a live 3D scan on  /lidar3d/points  (sensor_msgs/PointCloud2)

3D-BBS matches the live scan against the prior-map PCD and broadcasts  map -> odom,
which layers on top of FAST-LIO:
      map->odom (BBS, this node)  o  odom->base_link (FAST-LIO)  =  map->base_link  -> Nav2

The prior map defaults to  <repo>/maps/house3d.pcd, resolved RELATIVE to this launch
file (or the BBS3D_MAP_PCD env var) -- there are no hardcoded absolute paths here.

Override any argument on the command line, e.g.:
    ros2 launch launch/bbs3d_relocalizer.launch.py \
        map_pcd:=/path/to/your_map.pcd reloc_period_sec:=3.0 num_threads:=6
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue

# repo root = the parent of this launch/ directory -> <repo>/maps/house3d.pcd
_REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_DEFAULT_MAP = os.environ.get("BBS3D_MAP_PCD", os.path.join(_REPO, "maps", "house3d.pcd"))


def generate_launch_description():
    # Every parameter is exposed as a launch argument so a student can tune it from
    # the command line without editing this file. Defaults are the values that work
    # well on the AWS house Gazebo world used to capture maps/house3d.pcd.
    args = [
        DeclareLaunchArgument(
            "map_pcd", default_value=_DEFAULT_MAP,
            description="Prior 3D map PCD (BBS target). Must be binary xyz float32."),
        DeclareLaunchArgument(
            "map_frame", default_value="map",
            description="Global frame this node publishes into (parent of map->odom)."),
        DeclareLaunchArgument(
            "odom_frame", default_value="odom",
            description="Odometry frame from FAST-LIO (child of map->odom)."),
        DeclareLaunchArgument(
            "lidar_frame", default_value="lidar_link",
            description="TF frame of /lidar3d/points; odom->lidar_frame must exist."),
        DeclareLaunchArgument(
            "reloc_period_sec", default_value="5.0",
            description="Seconds between BBS relocalizations (CPU-heavy; keep >= a few s)."),
        DeclareLaunchArgument(
            "num_threads", default_value="4",
            description="OpenMP threads for branch-and-bound. RK3588: 4-6 of its 8 cores."),
        DeclareLaunchArgument(
            "min_level_res", default_value="0.1",
            description="Finest BBS voxel [m]. 0.1 -> ~9cm accuracy, 0.5 -> ~57cm. Smaller = tighter."),
        DeclareLaunchArgument(
            "max_level", default_value="6",
            description="BBS hierarchy depth. Coarsest voxel = min_level_res * 2^max_level."),
        DeclareLaunchArgument(
            "yaw_range", default_value="3.14159",
            description="+/- yaw search [rad]. pi = full 360deg (no heading prior)."),
        DeclareLaunchArgument(
            "roll_pitch_range", default_value="0.10",
            description="+/- roll & pitch search [rad]; small because IMU levels the scan (gravity-aligned)."),
        DeclareLaunchArgument(
            "tf_tolerance", default_value="0.1",
            description="map->odom is stamped now()+this [s]. MUST be > 0 or Nav2's controller aborts."),
        DeclareLaunchArgument(
            # Calibrated in sim (n=10 static samples in a geometrically rich area):
            # score/src_points was 98.9-99.2%, i.e. a good match lands nearly every source
            # point in an occupied voxel. 0.9 therefore leaves ~9 points of headroom below
            # the observed minimum while still rejecting any markedly degraded match.
            # Re-measure on your own map before trusting this number (the node logs
            # "score=<n> src_n=<m> (<pct>%)" for exactly this purpose).
            "score_threshold_percentage", default_value="0.9",
            description="Reject matches scoring below this fraction of src points. "
                        "0 = accept all; 0.9 = calibrated default (good matches measured at ~0.99)."),
        DeclareLaunchArgument(
            "src_leaf_size", default_value="0.2",
            description="Live-scan downsample leaf [m]; larger = fewer points = faster per query."),
        DeclareLaunchArgument(
            "min_scan_range", default_value="0.5",
            description="Drop scan returns closer than this [m] (self-hits)."),
        DeclareLaunchArgument(
            "max_scan_range", default_value="40.0",
            description="Drop scan returns farther than this [m] (noisy/sparse)."),
        DeclareLaunchArgument(
            "use_sim_time", default_value="true",
            description="true under Gazebo/rosbag (use /clock); set false on the real robot."),
    ]

    # Wrap each LaunchConfiguration in a ParameterValue with an explicit type. Without
    # this, launch passes every value as a STRING and the node rejects typed params
    # (int/double/bool) -- a very common ROS 2 launch gotcha.
    def as_double(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    def as_int(name):
        return ParameterValue(LaunchConfiguration(name), value_type=int)

    def as_bool(name):
        return ParameterValue(LaunchConfiguration(name), value_type=bool)

    def as_str(name):
        return ParameterValue(LaunchConfiguration(name), value_type=str)

    relocalizer = Node(
        package="bbs3d_relocalizer",
        executable="relocalizer_node",
        name="bbs3d_relocalizer",
        output="screen",
        parameters=[{
            "map_pcd": as_str("map_pcd"),
            "map_frame": as_str("map_frame"),
            "odom_frame": as_str("odom_frame"),
            "lidar_frame": as_str("lidar_frame"),
            "reloc_period_sec": as_double("reloc_period_sec"),
            "num_threads": as_int("num_threads"),
            "min_level_res": as_double("min_level_res"),
            "max_level": as_int("max_level"),
            "yaw_range": as_double("yaw_range"),
            "roll_pitch_range": as_double("roll_pitch_range"),
            "tf_tolerance": as_double("tf_tolerance"),
            "score_threshold_percentage": as_double("score_threshold_percentage"),
            "src_leaf_size": as_double("src_leaf_size"),
            "min_scan_range": as_double("min_scan_range"),
            "max_scan_range": as_double("max_scan_range"),
            "use_sim_time": as_bool("use_sim_time"),
        }],
    )

    return LaunchDescription(args + [relocalizer])
