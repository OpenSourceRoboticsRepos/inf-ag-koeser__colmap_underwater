#ifndef COLMAP_SRC_OPTIM_POSE_GRAPH_OPTIMIZER_H_
#define COLMAP_SRC_OPTIM_POSE_GRAPH_OPTIMIZER_H_

#include <memory>
#include <unordered_set>

#include <Eigen/Core>

#include <ceres/ceres.h>

#include "base/reconstruction.h"
#include "util/alignment.h"

namespace colmap {

class PoseGraphOptimizer {
 public:
  PoseGraphOptimizer(Reconstruction* reconstruction);

  void AddAbsolutePose(const image_t image_id,
                       const Eigen::Vector4d& qvec_measured,
                       const Eigen::Vector3d& tvec_measured,
                       const Eigen::Matrix6d& information,
                       ceres::LossFunction* loss_function);

  void AddRelativePose(const image_t image_id1, const image_t image_id2,
                       const Eigen::Vector4d& qvec12_measured,
                       const Eigen::Vector3d& tvec12_measured,
                       const Eigen::Matrix6d& information,
                       ceres::LossFunction* loss_function);

  void AddSmoothMotion(const image_t image_id_prev, const image_t image_id,
                       const image_t image_id_next,
                       const Eigen::Matrix6d& information,
                       ceres::LossFunction* loss_function);
  bool Solve();

 protected:
  std::unique_ptr<ceres::Problem> problem_;
  ceres::Solver::Summary summary_;
  Reconstruction* reconstruction_;
};

}  // namespace colmap

#endif  // COLMAP_SRC_OPTIM_POSE_GRAPH_OPTIMIZER_H_