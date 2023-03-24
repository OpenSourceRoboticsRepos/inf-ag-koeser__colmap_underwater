#ifndef COLMAP_SRC_UTIL_POSE_PRIOR_UTILS_H_
#define COLMAP_SRC_UTIL_POSE_PRIOR_UTILS_H_

#include "base/pose.h"

namespace colmap {

// Simple class to read pose prior from csv files
class PosePrior {
 public:
  PosePrior(const bool normalize_tvec_priors);

  bool Read(const std::string& path, Eigen::Vector4d* qvec_prior,
            Eigen::Vector3d* tvec_prior, Eigen::Matrix4d* cov_qvec_prior,
            Eigen::Matrix3d* cov_tvec_prior);

 private:
  bool normalize_tvec_priors_;
  Eigen::Vector3d global_tvec_prior_offset_;
};

}  // namespace colmap

#endif