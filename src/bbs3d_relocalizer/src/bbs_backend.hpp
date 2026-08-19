// 3D-BBS 的后端抽象:CPU 版与 GPU 版的门面。
//
// 为什么需要这一层:GPU 版的头文件 gpu_bbs3d/bbs3d.cuh 的**私有成员**里有
// thrust::device_vector,任何 #include 它的编译单元都必须交给 nvcc 编译。
// 把它藏在 bbs_backend_gpu.cu 里(PIMPL),relocalizer_node.cpp 就还能用普通
// g++ 编译,也不必因为切后端而改一行节点代码。
//
// 两个后端的接口只差 float/double 与线程数参数,这里统一成 double 对外。
#pragma once

#include <Eigen/Dense>
#include <memory>
#include <vector>

namespace bbs_backend {

class Engine {
public:
  Engine();
  ~Engine();
  Engine(const Engine&) = delete;
  Engine& operator=(const Engine&) = delete;

  void set_target(const std::vector<Eigen::Vector3d>& pts, double min_level_res, int max_level);
  void set_trans_search_range_from(const std::vector<Eigen::Vector3d>& pts);
  void set_angular_search_range(const Eigen::Vector3d& min_rpy, const Eigen::Vector3d& max_rpy);
  void set_score_threshold_percentage(double p);
  void set_num_threads(int n);          // GPU 后端忽略此项
  void enable_timeout(int msec);
  void set_source(const std::vector<Eigen::Vector3d>& pts);
  void localize();

  bool has_localized() const;
  Eigen::Matrix4d get_global_pose() const;
  int get_best_score() const;
  double get_elapsed_time() const;

  // "cpu" 或 "gpu" —— 启动日志要打出来,否则现场分不清跑的是哪个
  static const char* name();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace bbs_backend
