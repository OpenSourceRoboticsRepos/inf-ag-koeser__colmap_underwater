#include "pose_graph_optimizer.h"

namespace colmap {

PoseGraphOptimizer::PoseGraphOptimizer(Reconstruction* reconstruction)
    : reconstruction_(reconstruction) {
  CHECK_NOTNULL(reconstruction);
  CHECK(!problem_) << "Cannot use the same PoseGraphOptimizer multiple times";

  problem_ = std::make_unique<ceres::Problem>();
}

void PoseGraphOptimizer::AddAbsolutePose(const image_t image_id,
                                         const Eigen::Vector4d& qvec_measured,
                                         const Eigen::Vector3d& tvec_measured,
                                         const Eigen::Matrix6d& information,
                                         ceres::LossFunction* loss_function) {}

void PoseGraphOptimizer::AddRelativePose(const image_t image_id1,
                                         const image_t image_id2,
                                         const Eigen::Vector4d& qvec12_measured,
                                         const Eigen::Vector3d& tvec12_measured,
                                         const Eigen::Matrix6d& information,
                                         ceres::LossFunction* loss_function) {}
}  // namespace colmap