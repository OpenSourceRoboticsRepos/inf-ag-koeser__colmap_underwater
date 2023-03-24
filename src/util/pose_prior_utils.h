#ifndef COLMAP_SRC_UTIL_POSE_PRIOR_UTILS_H_
#define COLMAP_SRC_UTIL_POSE_PRIOR_UTILS_H_

#include "base/pose.h"

namespace colmap {

// Simple class to read pose prior from csv files
class PosePrior {
 public:
  PosePrior();

  bool Read(const std::string& path, Eigen::Vector4d* qvec_prior,
            Eigen::Vector3d* tvec_prior, Eigen::Matrix4d* cov_qvec_prior,
            Eigen::Matrix3d* cov_tvec_prior);

 private:
  double lat0_;
  double lon0_;
  double depth0_;
};

}  // namespace colmap

#endif