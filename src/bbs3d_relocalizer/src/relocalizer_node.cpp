// 3D-BBS (CPU) 全局重定位节点。
// 先验 3D 地图(target PCD) + 实时激光(source /lidar3d/points) -> 分支定界求全局位姿
// -> map->odom TF (代替静态阵, 压住 FAST-LIO 漂移)。
//
// get_global_pose() = T_map_lidar (source 激光原点在 map 里的位姿)。
// map->odom = T_map_lidar * (T_odom_lidar)^-1 ,  T_odom_lidar 来自 tf2 (odom->lidar_link)。
#include <chrono>
#include <fstream>
#include <memory>
#include <mutex>
#include <vector>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_eigen/tf2_eigen.hpp>

#include <cpu_bbs3d/bbs3d.hpp>

using namespace std::chrono_literals;

// 读二进制 xyz-float32 PCD -> vector<Vector3d>
static bool load_pcd_xyz(const std::string& path, std::vector<Eigen::Vector3d>& out) {
  std::ifstream f(path, std::ios::binary);
  if (!f) return false;
  std::string line; size_t n = 0;
  while (std::getline(f, line)) {
    if (line.rfind("POINTS", 0) == 0) n = std::stoul(line.substr(7));
    if (line.rfind("DATA", 0) == 0) break;
  }
  out.reserve(n);
  for (size_t i = 0; i < n; ++i) {
    float xyz[3];
    if (!f.read(reinterpret_cast<char*>(xyz), 12)) break;
    out.emplace_back(xyz[0], xyz[1], xyz[2]);
  }
  return !out.empty();
}

class Relocalizer : public rclcpp::Node {
public:
  Relocalizer() : Node("bbs3d_relocalizer") {
    map_pcd_ = declare_parameter<std::string>("map_pcd", "/home/rog/nav_ws_bbs/maps/house3d.pcd");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "lidar_link");
    min_level_res_ = declare_parameter<double>("min_level_res", 0.5);
    max_level_ = declare_parameter<int>("max_level", 6);
    score_thresh_ = declare_parameter<double>("score_threshold_percentage", 0.0);
    double rp = declare_parameter<double>("roll_pitch_range", 0.10);
    double yaw = declare_parameter<double>("yaw_range", 3.14159);
    min_rpy_ = Eigen::Vector3d(-rp, -rp, -yaw);
    max_rpy_ = Eigen::Vector3d(rp, rp, yaw);
    num_threads_ = declare_parameter<int>("num_threads", 4);
    timeout_msec_ = declare_parameter<int>("timeout_msec", 0);
    min_range_ = declare_parameter<double>("min_scan_range", 0.5);
    max_range_ = declare_parameter<double>("max_scan_range", 40.0);
    leaf_ = declare_parameter<double>("src_leaf_size", 0.2);
    double reloc_period = declare_parameter<double>("reloc_period_sec", 4.0);
    // future-date map->odom so Nav2's controller (needs the transform "now") never hits
    // "extrapolation into the future"; matches AMCL's transform_tolerance behaviour.
    tf_tolerance_ = declare_parameter<double>("tf_tolerance", 0.1);

    // 载入先验地图
    std::vector<Eigen::Vector3d> tar;
    if (!load_pcd_xyz(map_pcd_, tar)) {
      RCLCPP_FATAL(get_logger(), "cannot load map pcd: %s", map_pcd_.c_str());
      throw std::runtime_error("map load failed");
    }
    RCLCPP_INFO(get_logger(), "loaded prior map: %zu points from %s", tar.size(), map_pcd_.c_str());
    bbs3d_.set_tar_points(tar, min_level_res_, max_level_);
    bbs3d_.set_trans_search_range(tar);
    bbs3d_.set_angular_search_range(min_rpy_, max_rpy_);
    bbs3d_.set_score_threshold_percentage(score_thresh_);
    bbs3d_.set_num_threads(num_threads_);
    if (timeout_msec_ > 0) { bbs3d_.enable_timeout(); bbs3d_.set_timeout_duration_in_msec(timeout_msec_); }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    bcast_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

    // 多线程解耦: BBS 计算(慢, cb_reloc_)与 TF 广播/点云回调(快, cb_fast_)分到不同回调组,
    // 配 MultiThreadedExecutor 并行 -> localize() 阻塞期间 TF 仍 50Hz 持续广播, 消除"每5s一停"。
    cb_reloc_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cb_fast_  = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions sopt; sopt.callback_group = cb_fast_;
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/lidar3d/points", rclcpp::SensorDataQoS(),
      std::bind(&Relocalizer::on_cloud, this, std::placeholders::_1), sopt);

    // 慢定时器跑重定位(单独线程); 快定时器持续广播最新 map->odom
    reloc_timer_ = create_wall_timer(
      std::chrono::duration<double>(reloc_period), std::bind(&Relocalizer::relocalize, this), cb_reloc_);
    pub_timer_ = create_wall_timer(20ms, std::bind(&Relocalizer::publish_tf, this), cb_fast_);
    RCLCPP_INFO(get_logger(), "bbs3d_relocalizer up (reloc every %.1fs)", reloc_period);
  }

private:
  void on_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    std::vector<Eigen::Vector3d> pts;
    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x"), iy(*msg, "y"), iz(*msg, "z");
    double leaf2 = leaf_ * leaf_;
    Eigen::Vector3d last(1e9, 1e9, 1e9);
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      double x = *ix, y = *iy, z = *iz;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
      double r = x * x + y * y + z * z;
      if (r < min_range_ * min_range_ || r > max_range_ * max_range_) continue;
      Eigen::Vector3d p(x, y, z);
      if ((p - last).squaredNorm() < leaf2) continue;  // 粗下采样
      pts.push_back(p); last = p;
    }
    std::lock_guard<std::mutex> lk(mtx_);
    src_ = std::move(pts);
    src_stamp_ = msg->header.stamp;
  }

  void relocalize() {
    std::vector<Eigen::Vector3d> src;
    rclcpp::Time stamp;
    { std::lock_guard<std::mutex> lk(mtx_); src = src_; stamp = src_stamp_; }
    if (src.size() < 100) return;

    // odom->lidar_link at scan time (fall back to latest)
    Eigen::Isometry3d odom_T_lidar;
    try {
      auto tf = tf_buffer_->lookupTransform(odom_frame_, lidar_frame_, tf2::TimePointZero);
      odom_T_lidar = tf2::transformToEigen(tf);
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "no odom->lidar TF yet: %s", e.what());
      return;
    }

    bbs3d_.set_src_points(src);
    bbs3d_.localize();
    if (!bbs3d_.has_localized()) {
      RCLCPP_WARN(get_logger(), "BBS3D not localized (score below threshold or timeout)");
      return;
    }
    Eigen::Matrix4d map_T_lidar = bbs3d_.get_global_pose();
    Eigen::Isometry3d mTl; mTl.matrix() = map_T_lidar;
    Eigen::Isometry3d map_T_odom = mTl * odom_T_lidar.inverse();
    {
      std::lock_guard<std::mutex> lk(tf_mtx_);
      map_T_odom_ = map_T_odom; have_pose_ = true;
    }
    // 记 src_n:score 是"落进占用体素的源点数",而 score_threshold_percentage 是
    // 相对源点总数的比例 —— 不记源点数就无法把 score 换算成可比的百分比来定阈值。
    RCLCPP_INFO(get_logger(), "relocalized: score=%d src_n=%zu (%.1f%%)  map->odom xyz=(%.3f, %.3f, %.3f)  time=%.0fms",
                bbs3d_.get_best_score(), src.size(),
                src.empty() ? 0.0 : 100.0 * bbs3d_.get_best_score() / static_cast<double>(src.size()),
                map_T_odom.translation().x(), map_T_odom.translation().y(),
                map_T_odom.translation().z(), bbs3d_.get_elapsed_time());
  }

  void publish_tf() {
    Eigen::Isometry3d T;
    { std::lock_guard<std::mutex> lk(tf_mtx_); if (!have_pose_) return; T = map_T_odom_; }
    geometry_msgs::msg::TransformStamped ts = tf2::eigenToTransform(T);
    ts.header.stamp = now() + rclcpp::Duration::from_seconds(tf_tolerance_);
    ts.header.frame_id = map_frame_;
    ts.child_frame_id = odom_frame_;
    bcast_->sendTransform(ts);
  }

  cpu::BBS3D bbs3d_;
  std::string map_pcd_, map_frame_, odom_frame_, lidar_frame_;
  double min_level_res_, score_thresh_, min_range_, max_range_, leaf_, tf_tolerance_;
  int max_level_, num_threads_, timeout_msec_;
  Eigen::Vector3d min_rpy_, max_rpy_;

  std::mutex mtx_, tf_mtx_;
  std::vector<Eigen::Vector3d> src_;
  rclcpp::Time src_stamp_;
  Eigen::Isometry3d map_T_odom_{Eigen::Isometry3d::Identity()};
  bool have_pose_{false};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> bcast_;
  rclcpp::TimerBase::SharedPtr reloc_timer_, pub_timer_;
  rclcpp::CallbackGroup::SharedPtr cb_reloc_, cb_fast_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Relocalizer>();
  // 3 线程: 1 跑 BBS(阻塞), 其余跑 TF 广播/点云回调 -> BBS 计算不再卡住 TF
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
