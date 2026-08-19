// CPU 后端。注意:CPU 版在房间尺度(15x14 m)的先验图上做全 2pi 偏航的全局搜索
// 实测单次要几分钟 —— 它适合离线/一次性定位,不适合每几秒重跑一次。
// 真机请用 GPU 后端(-DUSE_GPU_BBS3D=ON),或给 relocalizer 初始猜测兜底。
#include "bbs_backend.hpp"

#include <cpu_bbs3d/bbs3d.hpp>

namespace bbs_backend {

struct Engine::Impl {
  cpu::BBS3D b;
};

Engine::Engine() : impl_(std::make_unique<Impl>()) {}
Engine::~Engine() = default;

void Engine::set_target(const std::vector<Eigen::Vector3d>& pts, double res, int max_level) {
  impl_->b.set_tar_points(pts, res, max_level);
}
void Engine::set_trans_search_range_from(const std::vector<Eigen::Vector3d>& pts) {
  impl_->b.set_trans_search_range(pts);
}
void Engine::set_angular_search_range(const Eigen::Vector3d& lo, const Eigen::Vector3d& hi) {
  impl_->b.set_angular_search_range(lo, hi);
}
void Engine::set_score_threshold_percentage(double p) { impl_->b.set_score_threshold_percentage(p); }
void Engine::set_num_threads(int n) { impl_->b.set_num_threads(n); }
void Engine::enable_timeout(int msec) {
  impl_->b.enable_timeout();
  impl_->b.set_timeout_duration_in_msec(msec);
}
void Engine::set_source(const std::vector<Eigen::Vector3d>& pts) { impl_->b.set_src_points(pts); }
void Engine::localize() { impl_->b.localize(); }
bool Engine::has_localized() const { return impl_->b.has_localized(); }
Eigen::Matrix4d Engine::get_global_pose() const { return impl_->b.get_global_pose(); }
int Engine::get_best_score() const { return impl_->b.get_best_score(); }
double Engine::get_elapsed_time() const { return impl_->b.get_elapsed_time(); }
const char* Engine::name() { return "cpu"; }

}  // namespace bbs_backend
