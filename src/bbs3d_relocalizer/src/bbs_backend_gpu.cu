// GPU 后端。本文件由 nvcc 编译 —— gpu_bbs3d/bbs3d.cuh 的私有成员里有
// thrust::device_vector,普通 g++ 编不了(这正是要有 bbs_backend.hpp 这层的原因)。
//
// GPU 版的接口用 float,CPU 版用 double;门面对外统一 double,在这里转换。
// 位姿用 float 表示对房间尺度足够(float 有约 7 位有效数字,10 m 量级下
// 分辨率约 1e-6 m,远小于体素尺寸)。
#include "bbs_backend.hpp"

#include <gpu_bbs3d/bbs3d.cuh>

namespace {
std::vector<Eigen::Vector3f> to_f(const std::vector<Eigen::Vector3d>& in) {
  std::vector<Eigen::Vector3f> out;
  out.reserve(in.size());
  for (const auto& p : in) out.emplace_back(p.cast<float>());
  return out;
}
}  // namespace

namespace bbs_backend {

struct Engine::Impl {
  gpu::BBS3D b;
};

Engine::Engine() : impl_(std::make_unique<Impl>()) {}
Engine::~Engine() = default;

void Engine::set_target(const std::vector<Eigen::Vector3d>& pts, double res, int max_level) {
  impl_->b.set_tar_points(to_f(pts), static_cast<float>(res), max_level);
}
void Engine::set_trans_search_range_from(const std::vector<Eigen::Vector3d>& pts) {
  impl_->b.set_trans_search_range(to_f(pts));
}
void Engine::set_angular_search_range(const Eigen::Vector3d& lo, const Eigen::Vector3d& hi) {
  impl_->b.set_angular_search_range(lo.cast<float>(), hi.cast<float>());
}
void Engine::set_score_threshold_percentage(double p) {
  impl_->b.set_score_threshold_percentage(static_cast<float>(p));
}
void Engine::set_num_threads(int) {}  // GPU 版没有这个概念
void Engine::enable_timeout(int msec) {
  impl_->b.enable_timeout();
  impl_->b.set_timeout_duration_in_msec(msec);
}
void Engine::set_source(const std::vector<Eigen::Vector3d>& pts) { impl_->b.set_src_points(to_f(pts)); }
void Engine::localize() { impl_->b.localize(); }
bool Engine::has_localized() const { return impl_->b.has_localized(); }
Eigen::Matrix4d Engine::get_global_pose() const { return impl_->b.get_global_pose().cast<double>(); }
int Engine::get_best_score() const { return impl_->b.get_best_score(); }
double Engine::get_elapsed_time() const { return impl_->b.get_elapsed_time(); }
const char* Engine::name() { return "gpu"; }

}  // namespace bbs_backend
