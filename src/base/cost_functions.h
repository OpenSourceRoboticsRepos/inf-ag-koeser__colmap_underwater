// Copyright (c) 2023, ETH Zurich and UNC Chapel Hill.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//
//     * Neither the name of ETH Zurich and UNC Chapel Hill nor the names of
//       its contributors may be used to endorse or promote products derived
//       from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//
// Author: Johannes L. Schoenberger (jsch-at-demuc-dot-de)

#ifndef COLMAP_SRC_BASE_COST_FUNCTIONS_H_
#define COLMAP_SRC_BASE_COST_FUNCTIONS_H_

#include <Eigen/Core>

#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include "base/pose.h"

namespace colmap {

// Standard bundle adjustment cost function for variable
// camera pose and calibration and point parameters.
template <typename CameraModel>
class BundleAdjustmentCostFunction {
 public:
  explicit BundleAdjustmentCostFunction(const Eigen::Vector2d& point2D)
      : observed_x_(point2D(0)), observed_y_(point2D(1)) {}

  static ceres::CostFunction* Create(const Eigen::Vector2d& point2D) {
    return (new ceres::AutoDiffCostFunction<
            BundleAdjustmentCostFunction<CameraModel>, 2, 4, 3, 3,
            CameraModel::kNumParams>(
        new BundleAdjustmentCostFunction(point2D)));
  }

  template <typename T>
  bool operator()(const T* const qvec, const T* const tvec,
                  const T* const point3D, const T* const camera_params,
                  T* residuals) const {
    // Rotate and translate.
    T projection[3];
    ceres::UnitQuaternionRotatePoint(qvec, point3D, projection);
    projection[0] += tvec[0];
    projection[1] += tvec[1];
    projection[2] += tvec[2];

    // Project to image plane.
    projection[0] /= projection[2];
    projection[1] /= projection[2];

    // Distort and transform to pixel space.
    CameraModel::WorldToImage(camera_params, projection[0], projection[1],
                              &residuals[0], &residuals[1]);

    // Re-projection error.
    residuals[0] -= T(observed_x_);
    residuals[1] -= T(observed_y_);

    return true;
  }

 private:
  const double observed_x_;
  const double observed_y_;
};

// Bundle adjustment cost function for variable
// camera calibration and point parameters, and fixed camera pose.
template <typename CameraModel>
class BundleAdjustmentConstantPoseCostFunction {
 public:
  BundleAdjustmentConstantPoseCostFunction(const Eigen::Vector4d& qvec,
                                           const Eigen::Vector3d& tvec,
                                           const Eigen::Vector2d& point2D)
      : qw_(qvec(0)),
        qx_(qvec(1)),
        qy_(qvec(2)),
        qz_(qvec(3)),
        tx_(tvec(0)),
        ty_(tvec(1)),
        tz_(tvec(2)),
        observed_x_(point2D(0)),
        observed_y_(point2D(1)) {}

  static ceres::CostFunction* Create(const Eigen::Vector4d& qvec,
                                     const Eigen::Vector3d& tvec,
                                     const Eigen::Vector2d& point2D) {
    return (new ceres::AutoDiffCostFunction<
            BundleAdjustmentConstantPoseCostFunction<CameraModel>, 2, 3,
            CameraModel::kNumParams>(
        new BundleAdjustmentConstantPoseCostFunction(qvec, tvec, point2D)));
  }

  template <typename T>
  bool operator()(const T* const point3D, const T* const camera_params,
                  T* residuals) const {
    const T qvec[4] = {T(qw_), T(qx_), T(qy_), T(qz_)};

    // Rotate and translate.
    T projection[3];
    ceres::UnitQuaternionRotatePoint(qvec, point3D, projection);
    projection[0] += T(tx_);
    projection[1] += T(ty_);
    projection[2] += T(tz_);

    // Project to image plane.
    projection[0] /= projection[2];
    projection[1] /= projection[2];

    // Distort and transform to pixel space.
    CameraModel::WorldToImage(camera_params, projection[0], projection[1],
                              &residuals[0], &residuals[1]);

    // Re-projection error.
    residuals[0] -= T(observed_x_);
    residuals[1] -= T(observed_y_);

    return true;
  }

 private:
  const double qw_;
  const double qx_;
  const double qy_;
  const double qz_;
  const double tx_;
  const double ty_;
  const double tz_;
  const double observed_x_;
  const double observed_y_;
};

// Rig bundle adjustment cost function for variable camera pose and calibration
// and point parameters. Different from the standard bundle adjustment function,
// this cost function is suitable for camera rigs with consistent relative poses
// of the cameras within the rig. The cost function first projects points into
// the local system of the camera rig and then into the local system of the
// camera within the rig.
template <typename CameraModel>
class RigBundleAdjustmentCostFunction {
 public:
  explicit RigBundleAdjustmentCostFunction(const Eigen::Vector2d& point2D)
      : observed_x_(point2D(0)), observed_y_(point2D(1)) {}

  static ceres::CostFunction* Create(const Eigen::Vector2d& point2D) {
    return (new ceres::AutoDiffCostFunction<
            RigBundleAdjustmentCostFunction<CameraModel>, 2, 4, 3, 4, 3, 3,
            CameraModel::kNumParams>(
        new RigBundleAdjustmentCostFunction(point2D)));
  }

  template <typename T>
  bool operator()(const T* const rig_qvec, const T* const rig_tvec,
                  const T* const rel_qvec, const T* const rel_tvec,
                  const T* const point3D, const T* const camera_params,
                  T* residuals) const {
    // Concatenate rotations.
    T qvec[4];
    ceres::QuaternionProduct(rel_qvec, rig_qvec, qvec);

    // Concatenate translations.
    T tvec[3];
    ceres::UnitQuaternionRotatePoint(rel_qvec, rig_tvec, tvec);
    tvec[0] += rel_tvec[0];
    tvec[1] += rel_tvec[1];
    tvec[2] += rel_tvec[2];

    // Rotate and translate.
    T projection[3];
    ceres::UnitQuaternionRotatePoint(qvec, point3D, projection);
    projection[0] += tvec[0];
    projection[1] += tvec[1];
    projection[2] += tvec[2];

    // Project to image plane.
    projection[0] /= projection[2];
    projection[1] /= projection[2];

    // Distort and transform to pixel space.
    CameraModel::WorldToImage(camera_params, projection[0], projection[1],
                              &residuals[0], &residuals[1]);

    // Re-projection error.
    residuals[0] -= T(observed_x_);
    residuals[1] -= T(observed_y_);

    return true;
  }

 private:
  const double observed_x_;
  const double observed_y_;
};

// Cost function for refining two-view geometry based on the Sampson-Error.
//
// First pose is assumed to be located at the origin with 0 rotation. Second
// pose is assumed to be on the unit sphere around the first pose, i.e. the
// pose of the second camera is parameterized by a 3D rotation and a
// 3D translation with unit norm. `tvec` is therefore over-parameterized as is
// and should be down-projected using `SphereManifold`.
class RelativePoseCostFunction {
 public:
  RelativePoseCostFunction(const Eigen::Vector2d& x1, const Eigen::Vector2d& x2)
      : x1_(x1(0)), y1_(x1(1)), x2_(x2(0)), y2_(x2(1)) {}

  static ceres::CostFunction* Create(const Eigen::Vector2d& x1,
                                     const Eigen::Vector2d& x2) {
    return (new ceres::AutoDiffCostFunction<RelativePoseCostFunction, 1, 4, 3>(
        new RelativePoseCostFunction(x1, x2)));
  }

  template <typename T>
  bool operator()(const T* const qvec, const T* const tvec,
                  T* residuals) const {
    Eigen::Matrix<T, 3, 3, Eigen::RowMajor> R;
    ceres::QuaternionToRotation(qvec, R.data());

    // Matrix representation of the cross product t x R.
    Eigen::Matrix<T, 3, 3> t_x;
    t_x << T(0), -tvec[2], tvec[1], tvec[2], T(0), -tvec[0], -tvec[1], tvec[0],
        T(0);

    // Essential matrix.
    const Eigen::Matrix<T, 3, 3> E = t_x * R;

    // Homogeneous image coordinates.
    const Eigen::Matrix<T, 3, 1> x1_h(T(x1_), T(y1_), T(1));
    const Eigen::Matrix<T, 3, 1> x2_h(T(x2_), T(y2_), T(1));

    // Squared sampson error.
    const Eigen::Matrix<T, 3, 1> Ex1 = E * x1_h;
    const Eigen::Matrix<T, 3, 1> Etx2 = E.transpose() * x2_h;
    const T x2tEx1 = x2_h.transpose() * Ex1;
    residuals[0] = x2tEx1 * x2tEx1 /
                   (Ex1(0) * Ex1(0) + Ex1(1) * Ex1(1) + Etx2(0) * Etx2(0) +
                    Etx2(1) * Etx2(1));

    return true;
  }

 private:
  const double x1_;
  const double y1_;
  const double x2_;
  const double y2_;
};

// Cost function for the absolute difference between the estimated camera
// center and the measured camera center.
class AbsolutePositionCostFunction {
 public:
  AbsolutePositionCostFunction(const Eigen::Vector3d& position_measured,
                               const Eigen::Matrix3d& sqrt_information)
      : position_measured_(position_measured),
        sqrt_information_(sqrt_information) {}

  static ceres::CostFunction* Create(const Eigen::Vector3d& position_measured,
                                     const Eigen::Matrix3d& sqrt_information) {
    return new ceres::AutoDiffCostFunction<AbsolutePositionCostFunction, 3, 4,
                                           3>(
        new AbsolutePositionCostFunction(position_measured, sqrt_information));
  }

  template <typename T>
  bool operator()(const T* const qvec, const T* const tvec,
                  T* residuals) const {
    T position_estimated[3];
    ProjectionCenterFromPose(qvec, tvec, position_estimated);
    residuals[0] = position_estimated[0] - T(position_measured_[0]);
    residuals[1] = position_estimated[1] - T(position_measured_[1]);
    residuals[2] = position_estimated[2] - T(position_measured_[2]);

    Eigen::Map<Eigen::Matrix<T, 3, 1>> residuals_map(residuals);
    // Scale the residuals by the measurement uncertainty.
    residuals_map.applyOnTheLeft(sqrt_information_.template cast<T>());

    return true;
  }

 private:
  const Eigen::Vector3d position_measured_;
  const Eigen::Matrix3d sqrt_information_;
};

// Cost function for the absolute difference in 6-DOFs between the estimated and
// reference pose.
class AbsolutePoseCostFunction {
 public:
  AbsolutePoseCostFunction(const Eigen::Vector4d& qvec_measured,
                           const Eigen::Vector3d& tvec_measured,
                           const Eigen::Matrix6d& sqrt_information)
      : qvec_measured_(qvec_measured),
        tvec_measured_(tvec_measured),
        sqrt_information_(sqrt_information) {}

  static ceres::CostFunction* Create(const Eigen::Vector4d& qvec_measured,
                                     const Eigen::Vector3d& tvec_measured,
                                     const Eigen::Matrix6d& sqrt_information) {
    return new ceres::AutoDiffCostFunction<AbsolutePoseCostFunction, 6, 4, 3>(
        new AbsolutePoseCostFunction(qvec_measured, tvec_measured,
                                     sqrt_information));
  }

  template <typename T>
  bool operator()(const T* const qvec, const T* const tvec,
                  T* residuals) const {
    const T qvec_measured[4] = {T(qvec_measured_(0)), T(qvec_measured_(1)),
                                T(qvec_measured_(2)), T(qvec_measured_(3))};
    const T tvec_measured[3] = {T(tvec_measured_(0)), T(tvec_measured_(1)),
                                T(tvec_measured_(2))};
    // Compute the residuals.
    ComputePoseError(qvec, tvec, qvec_measured, tvec_measured, residuals);
    Eigen::Map<Eigen::Matrix<T, 6, 1>> residuals_map(residuals);
    // Scale the residuals by the measurement uncertainty.
    residuals_map.applyOnTheLeft(sqrt_information_.template cast<T>());

    return true;
  }

 private:
  const Eigen::Vector4d qvec_measured_;
  const Eigen::Vector3d tvec_measured_;
  const Eigen::Matrix6d sqrt_information_;
};

// Cost function for the absolute difference in 6-DOFs between the estimated and
// reference pose. This cost function also enables optimizing the relative
// transform between the current estimated pose and the target pose.
class AbsolutePoseWithRelTransformCostFunction {
 public:
  AbsolutePoseWithRelTransformCostFunction(
      const Eigen::Vector4d& qvec, const Eigen::Vector3d& tvec,
      const Eigen::Matrix6d& sqrt_information)
      : qvec_measured_(qvec),
        tvec_measured_(tvec),
        sqrt_information_(sqrt_information) {}

  static ceres::CostFunction* Create(const Eigen::Vector4d& qvec,
                                     const Eigen::Vector3d& tvec,
                                     const Eigen::Matrix6d& sqrt_information) {
    return new ceres::AutoDiffCostFunction<
        AbsolutePoseWithRelTransformCostFunction, 6, 4, 3, 4, 3>(
        new AbsolutePoseWithRelTransformCostFunction(qvec, tvec,
                                                     sqrt_information));
  }

  // Note: qvec_rel and tvec_rel satisify the following relation:
  // target_pose = relative_pose * estimated_pose
  template <typename T>
  bool operator()(const T* const qvec, const T* const tvec,
                  const T* const qvec_rel, const T* tvec_rel,
                  T* residuals) const {
    const T qvec_measured[4] = {T(qvec_measured_(0)), T(qvec_measured_(1)),
                                T(qvec_measured_(2)), T(qvec_measured_(3))};
    const T tvec_measured[3] = {T(tvec_measured_(0)), T(tvec_measured_(1)),
                                T(tvec_measured_(2))};

    T qvec_target[4];
    T tvec_target[3];

    ceres::QuaternionProduct(qvec_rel, qvec, qvec_target);
    ceres::UnitQuaternionRotatePoint(qvec_rel, tvec, tvec_target);
    tvec_target[0] += tvec_rel[0];
    tvec_target[1] += tvec_rel[1];
    tvec_target[2] += tvec_rel[2];

    // Compute the residuals between the target pose and the measured pose.
    ComputePoseError(qvec_target, tvec_target, qvec_measured, tvec_measured,
                     residuals);
    Eigen::Map<Eigen::Matrix<T, 6, 1>> residuals_map(residuals);
    // Scale the residuals by the measurement uncertainty.
    residuals_map.applyOnTheLeft(sqrt_information_.template cast<T>());

    return true;
  }

 private:
  const Eigen::Vector4d qvec_measured_;
  const Eigen::Vector3d tvec_measured_;
  const Eigen::Matrix6d sqrt_information_;
};

// Cost function for relative pose in 6-DOFs. Given the measured relative pose
// from 1 to 2, this cost function optimizes pose 1 and pose 2 to minimize the
// relative pose error.
//
// @param qvec12, tvec12    Transformation from pose 1 to pose 2
class RelativePose6DoFCostFunction {
 public:
  RelativePose6DoFCostFunction(const Eigen::Vector4d& qvec12_measured,
                               const Eigen::Vector3d& tvec12_measured,
                               const Eigen::Matrix6d& sqrt_information)
      : qvec12_measured_(qvec12_measured),
        tvec12_measured_(tvec12_measured),
        sqrt_information_(sqrt_information) {}

  static ceres::CostFunction* Create(const Eigen::Vector4d& qvec12_measured,
                                     const Eigen::Vector3d& tvec12_measured,
                                     const Eigen::Matrix6d& sqrt_information) {
    return new ceres::AutoDiffCostFunction<RelativePose6DoFCostFunction, 6, 4,
                                           3, 4, 3>(
        new RelativePose6DoFCostFunction(qvec12_measured, tvec12_measured,
                                         sqrt_information));
  }

  template <typename T>
  bool operator()(const T* const qvec1, const T* const tvec1,
                  const T* const qvec2, const T* const tvec2,
                  T* residuals) const {
    // Compute estimated relative pose from pose 1 to pose 2.
    T qvec12_estimated[4];
    T tvec12_estimated[3];
    ComputeRelativePose(qvec1, tvec1, qvec2, tvec2, qvec12_estimated,
                        tvec12_estimated);

    const T qvec12_measured[4] = {
        T(qvec12_measured_(0)), T(qvec12_measured_(1)), T(qvec12_measured_(2)),
        T(qvec12_measured_(3))};
    const T tvec12_measured[3] = {
        T(tvec12_measured_(0)), T(tvec12_measured_(1)), T(tvec12_measured_(2))};

    // Compute the residuals.
    ComputePoseError(qvec12_estimated, tvec12_estimated, qvec12_measured,
                     tvec12_measured, residuals);
    Eigen::Map<Eigen::Matrix<T, 6, 1>> residuals_map(residuals);
    // Scale the residuals by the measurement uncertainty.
    residuals_map.applyOnTheLeft(sqrt_information_.template cast<T>());

    return true;
  }

 private:
  const Eigen::Vector4d qvec12_measured_;
  const Eigen::Vector3d tvec12_measured_;
  const Eigen::Matrix6d sqrt_information_;
};

class SmoothMotionCostFunction {
 public:
  SmoothMotionCostFunction(const Eigen::Matrix6d& sqrt_information)
      : sqrt_information_(sqrt_information) {}

  static ceres::CostFunction* Create(const Eigen::Matrix6d& sqrt_information) {
    return new ceres::AutoDiffCostFunction<SmoothMotionCostFunction, 6, 4, 3, 4,
                                           3, 4, 3>(
        new SmoothMotionCostFunction(sqrt_information));
  }

  template <typename T>
  bool operator()(const T* const qvec1, const T* const tvec1,
                  const T* const qvec2, const T* const tvec2,
                  const T* const qvec3, const T* const tvec3,
                  T* residuals) const {
    // Compute relative transformation from 1 to 2.
    const T inv_qvec1[4] = {qvec1[0], -qvec1[1], -qvec1[2], -qvec1[3]};

    T qvec12[4];
    ceres::QuaternionProduct(qvec2, inv_qvec1, qvec12);
    T tvec12[3];
    ceres::UnitQuaternionRotatePoint(qvec12, tvec1, tvec12);
    tvec12[0] = tvec2[0] - tvec12[0];
    tvec12[1] = tvec2[1] - tvec12[1];
    tvec12[2] = tvec2[2] - tvec12[2];

    // Compute relative transformation from 2 to 3.
    const T inv_qvec2[4] = {qvec2[0], -qvec2[1], -qvec2[2], -qvec2[3]};

    T qvec23[4];
    ceres::QuaternionProduct(qvec3, inv_qvec2, qvec23);
    T tvec23[3];
    ceres::UnitQuaternionRotatePoint(qvec23, tvec2, tvec23);
    tvec23[0] = tvec3[0] - tvec23[0];
    tvec23[1] = tvec3[1] - tvec23[1];
    tvec23[2] = tvec3[2] - tvec23[2];

    // Compute residuals such that the relative transformation from 1 to 2
    // should be similar to relative transformation from 2 to 3.
    ComputePoseError(qvec12, tvec12, qvec23, tvec23, residuals);
    Eigen::Map<Eigen::Matrix<T, 6, 1>> residuals_map(residuals);
    // Scale the residuals by the measurement uncertainty.
    residuals_map.applyOnTheLeft(sqrt_information_.template cast<T>());

    return true;
  }

 private:
  const Eigen::Matrix6d sqrt_information_;
};

inline void SetQuaternionManifold(ceres::Problem* problem, double* qvec) {
#if CERES_VERSION_MAJOR >= 2 && CERES_VERSION_MINOR >= 1
  problem->SetManifold(qvec, new ceres::QuaternionManifold);
#else
  problem->SetParameterization(qvec, new ceres::QuaternionParameterization);
#endif
}

inline void SetSubsetManifold(int size, const std::vector<int>& constant_params,
                              ceres::Problem* problem, double* params) {
#if CERES_VERSION_MAJOR >= 2 && CERES_VERSION_MINOR >= 1
  problem->SetManifold(params,
                       new ceres::SubsetManifold(size, constant_params));
#else
  problem->SetParameterization(
      params, new ceres::SubsetParameterization(size, constant_params));
#endif
}

template <int size>
inline void SetSphereManifold(ceres::Problem* problem, double* params) {
#if CERES_VERSION_MAJOR >= 2 && CERES_VERSION_MINOR >= 1
  problem->SetManifold(params, new ceres::SphereManifold<size>);
#else
  problem->SetParameterization(
      params, new ceres::HomogeneousVectorParameterization(size));
#endif
}

}  // namespace colmap

#endif  // COLMAP_SRC_BASE_COST_FUNCTIONS_H_
