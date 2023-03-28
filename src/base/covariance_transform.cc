#include "covariance_transform.h"

#include "base/pose.h"
#include "util/math.h"

namespace colmap {

UnscentedTransform::UnscentedTransform(const double alpha, const double beta,
                                       const double kappa)
    : alpha_(alpha), beta_(beta), kappa_(kappa) {}

bool UnscentedTransform::ComputeSigmaPoints(
    const Eigen::VectorXd& src_mean, const Eigen::MatrixXd& src_cov,
    std::vector<WeightedSigmaPoint>& sigma_points) const {
  const size_t dim = src_mean.size();
  const double dbl_dim = static_cast<double>(dim);
  const double alpha2 = alpha_ * alpha_;
  const double lambda = alpha2 * (dbl_dim + kappa_) - dbl_dim;
  const double dim_plus_lambda = alpha2 * (dbl_dim + kappa_);

  sigma_points.resize(2 * dim + 1);

  // Numerically very unstable without normalization !!!
  double factor = 0.0;
  for (size_t i = 0; i < dim; i++) {
    factor += src_cov(i, i);
  }
  Eigen::MatrixXd normalized_cov = src_cov / factor;
  // Enforce positive definiteness by adding epislon to diagonal elements.
  const double eps_fac = 2.0 * std::numeric_limits<double>::epsilon();
  for (size_t i = 0; i < dim; i++) normalized_cov(i, i) += eps_fac;

  Eigen::MatrixXd sqrt_cov = normalized_cov.llt().matrixL();
  factor *= dim_plus_lambda;
  factor = sqrt(factor);

  // Compute sigma points.
  sigma_points[0].point = src_mean;
  sigma_points[0].weight_mean = lambda / dim_plus_lambda;
  sigma_points[0].weight_cov = lambda / dim_plus_lambda + 1.0 - alpha2 + beta_;

  size_t point_idx;
  for (size_t i = 0; i < dim; i++) {
    point_idx = i + 1;
    Eigen::VectorXd col = sqrt_cov.col(i);
    col *= factor;

    sigma_points[point_idx].point = src_mean + col;
    sigma_points[point_idx + dim].point = src_mean - col;
    sigma_points[point_idx].weight_mean =
        sigma_points[point_idx + dim].weight_mean =
            sigma_points[point_idx].weight_cov =
                sigma_points[point_idx + dim].weight_cov =
                    1.0 / (2.0 * dim_plus_lambda);
  }

  return true;
}

bool UnscentedTransform::TransformImpl(const Eigen::VectorXd& src_mean,
                                       const Eigen::MatrixXd& src_cov,
                                       Eigen::VectorXd& dst_mean,
                                       Eigen::MatrixXd& dst_cov) const {
  if (src_cov.trace() < std::numeric_limits<double>::epsilon()) {
    // Zero covariance matrix.
    if (!TransformPoint(src_mean, dst_mean)) {
      return false;
    }
    const size_t dim = dst_mean.size();
    dst_cov.setZero(dim, dim);
  } else {
    std::vector<WeightedSigmaPoint> sigma_points;

    // Check result dimension.
    if (!TransformPoint(src_mean, dst_mean)) {
      // Transformation of the mean failed, returning false.
      return false;
    }

    // Compute sigma points.
    if (!ComputeSigmaPoints(src_mean, src_cov, sigma_points)) return false;

    const size_t dim = dst_mean.size();
    // Initialize the result.
    dst_mean.setZero();
    dst_cov.setZero(dim, dim);

    // Transform sigma points and compute the new mean and new covariance.
    for (auto& sigma_point : sigma_points) {
      const Eigen::VectorXd src = sigma_point.point;
      if (!TransformPoint(src, sigma_point.point)) return false;
      // Compute the weighted mean.
      dst_mean += sigma_point.point * sigma_point.weight_mean;
    }

    for (auto& sigma_point : sigma_points) {
      // Compute the covariance.
      const Eigen::VectorXd diff = sigma_point.point - dst_mean;
      dst_cov += sigma_point.weight_cov * diff * diff.transpose();
    }

    // Finally check if the new covariance is valid.
    for (int i = 0; i < dst_cov.rows(); i++) {
      for (int j = 0; j < dst_cov.cols(); j++) {
        if (IsNaN(dst_cov(i, j)) || IsInf(dst_cov(i, j))) {
          return false;
        }
      }
    }
  }
  return true;
}

CovEulerZYXToQuaternion::CovEulerZYXToQuaternion() : UnscentedTransform() {}

bool CovEulerZYXToQuaternion::Transform(const Eigen::Vector3d& euler_src,
                                        const Eigen::Matrix3d& cov_src,
                                        Eigen::Vector4d& qvec_dst,
                                        Eigen::Matrix3d& cov_dst) const {
  Eigen::VectorXd qvec_out;
  Eigen::MatrixXd cov_out;
  if (!TransformImpl(euler_src, cov_src, qvec_out, cov_out)) return false;
  qvec_dst(1) = qvec_out(0) / 2.0;
  qvec_dst(2) = qvec_out(1) / 2.0;
  qvec_dst(3) = qvec_out(2) / 2.0;
  qvec_dst(0) = sqrt(1.0 - qvec_dst(1) * qvec_dst(1) -
                     qvec_dst(2) * qvec_dst(2) - qvec_dst(3) * qvec_dst(3));
  cov_dst = cov_out;
  return true;
}

bool CovEulerZYXToQuaternion::TransformPoint(const Eigen::VectorXd& src,
                                             Eigen::VectorXd& dst) const {
  dst.setZero(3);
  const Eigen::Matrix3d R = EulerAnglesToRotationMatrix(src(0), src(1), src(2));
  const Eigen::Vector4d qvec_out = RotationMatrixToQuaternion(R);
  dst(0) = 2.0 * qvec_out(1);
  dst(1) = 2.0 * qvec_out(2);
  dst(2) = 2.0 * qvec_out(3);
  return true;
}

CovQuaternionToEulerZYX::CovQuaternionToEulerZYX() : UnscentedTransform() {}

bool CovQuaternionToEulerZYX::Transform(const Eigen::Vector4d& qvec_src,
                                        const Eigen::Matrix3d& cov_src,
                                        Eigen::Vector3d& euler_dst,
                                        Eigen::Matrix3d& cov_dst) const {
  Eigen::VectorXd euler_out;
  Eigen::MatrixXd cov_out;
  Eigen::VectorXd qvec_in;
  qvec_in.setZero(3);
  qvec_in(0) = 2.0 * qvec_src(1);
  qvec_in(1) = 2.0 * qvec_src(2);
  qvec_in(2) = 2.0 * qvec_src(3);
  if (!TransformImpl(qvec_in, cov_src, euler_out, cov_out)) return false;
  euler_dst(0) = euler_out(0);
  euler_dst(1) = euler_out(1);
  euler_dst(2) = euler_out(2);
  cov_dst = cov_out;
  return true;
}

bool CovQuaternionToEulerZYX::TransformPoint(const Eigen::VectorXd& src,
                                             Eigen::VectorXd& dst) const {
  dst.setZero(3);
  Eigen::Vector4d qvec;
  qvec(1) = src(0) / 2.0;
  qvec(2) = src(1) / 2.0;
  qvec(3) = src(2) / 2.0;
  qvec(0) =
      sqrt(1.0 - qvec(1) * qvec(1) - qvec(2) * qvec(2) - qvec(3) * qvec(3));
  const Eigen::Matrix3d R = QuaternionToRotationMatrix(qvec);
  RotationMatrixToEulerAngles(R, &dst(0), &dst(1), &dst(2));
  return true;
}

CovPoseTransform::CovPoseTransform()
    : UnscentedTransform(),
      qvec_src_to_dst_(1.0, 0.0, 0.0, 0.0),
      tvec_src_to_dst_(0.0, 0.0, 0.0) {}

void CovPoseTransform::SetPoseTransform(
    const Eigen::Vector4d& qvec_src_to_dst,
    const Eigen::Vector3d& tvec_src_to_dst) {
  qvec_src_to_dst_ = qvec_src_to_dst;
  tvec_src_to_dst_ = tvec_src_to_dst;
}

bool CovPoseTransform::Transform(
    const Eigen::Vector4d& qvec_src, const Eigen::Vector3d& tvec_src,
    const Eigen::Matrix4d& cov_qvec_src, const Eigen::Matrix3d& cov_tvec_src,
    Eigen::Vector4d& qvec_dst, Eigen::Vector3d& tvec_dst,
    Eigen::Matrix4d& cov_qvec_dst, Eigen::Matrix3d& cov_tvec_dst) const {
  Eigen::Matrix<double, 7, 1> pose_src;
  pose_src(0) = qvec_src(0);
  pose_src(1) = qvec_src(1);
  pose_src(2) = qvec_src(2);
  pose_src(3) = qvec_src(3);
  pose_src(4) = tvec_src(0);
  pose_src(5) = tvec_src(1);
  pose_src(6) = tvec_src(2);
  Eigen::Matrix<double, 7, 7> cov_pose_src =
      Eigen::Matrix<double, 7, 7>::Zero();
  cov_pose_src.block<4, 4>(0, 0) = cov_qvec_src;
  cov_pose_src.block<3, 3>(4, 4) = cov_tvec_src;

  Eigen::VectorXd pose_dst;
  Eigen::MatrixXd cov_pose_dst;
  pose_dst.setZero(7);
  cov_pose_dst.setZero(7, 7);
  if (!TransformImpl(pose_src, cov_pose_src, pose_dst, cov_pose_dst))
    return false;
  cov_qvec_dst = cov_pose_dst.block<4, 4>(0, 0);
  cov_tvec_dst = cov_pose_dst.block<3, 3>(4, 4);
  return true;
}

bool CovPoseTransform::TransformPoint(const Eigen::VectorXd& src,
                                      Eigen::VectorXd& dst) const {
  Eigen::Vector4d qvec_src(src(0), src(1), src(2), src(3));
  Eigen::Vector3d tvec_src(src(4), src(5), src(6));
  Eigen::Vector4d qvec_dst;
  Eigen::Vector3d tvec_dst;
  ConcatenatePoses(qvec_src, tvec_src, qvec_src_to_dst_, tvec_src_to_dst_,
                   &qvec_dst, &tvec_dst);
  dst.setZero(7);
  dst(0) = qvec_dst(0);
  dst(1) = qvec_dst(1);
  dst(2) = qvec_dst(2);
  dst(3) = qvec_dst(3);
  dst(4) = tvec_dst(0);
  dst(5) = tvec_dst(1);
  dst(6) = tvec_dst(2);
  return true;
}

CovPoseInverse::CovPoseInverse() : UnscentedTransform() {}

bool CovPoseInverse::Transform(
    const Eigen::Vector4d& qvec_src, const Eigen::Vector3d& tvec_src,
    const Eigen::Matrix3d& cov_qvec_src, const Eigen::Matrix3d& cov_tvec_src,
    Eigen::Vector4d& qvec_dst, Eigen::Vector3d& tvec_dst,
    Eigen::Matrix3d& cov_qvec_dst, Eigen::Matrix3d& cov_tvec_dst) const {
  Eigen::Matrix<double, 6, 1> pose_src;
  pose_src(0) = 2.0 * qvec_src(1);
  pose_src(1) = 2.0 * qvec_src(2);
  pose_src(2) = 2.0 * qvec_src(3);
  pose_src(3) = tvec_src(0);
  pose_src(4) = tvec_src(1);
  pose_src(5) = tvec_src(2);
  Eigen::Matrix<double, 6, 6> cov_pose_src =
      Eigen::Matrix<double, 6, 6>::Zero();
  cov_pose_src.block<3, 3>(0, 0) = cov_qvec_src;
  cov_pose_src.block<3, 3>(3, 3) = cov_tvec_src;

  Eigen::VectorXd pose_dst;
  Eigen::MatrixXd cov_pose_dst;
  pose_dst.setZero(6);
  cov_pose_dst.setZero(6, 6);
  if (!TransformImpl(pose_src, cov_pose_src, pose_dst, cov_pose_dst))
    return false;

  // qvec_dst = NormalizeQuaternion(
  //     Eigen::Vector4d(pose_dst(0), pose_dst(1), pose_dst(2), pose_dst(3)));
  qvec_dst(1) = pose_dst(0) / 2.0;
  qvec_dst(2) = pose_dst(1) / 2.0;
  qvec_dst(3) = pose_dst(2) / 2.0;
  qvec_dst(0) = sqrt(1.0 - qvec_dst(1) * qvec_dst(1) -
                     qvec_dst(2) * qvec_dst(2) - qvec_dst(3) * qvec_dst(3));
  tvec_dst(0) = pose_dst(3);
  tvec_dst(1) = pose_dst(4);
  tvec_dst(2) = pose_dst(5);
  cov_qvec_dst = cov_pose_dst.block<3, 3>(0, 0);
  cov_tvec_dst = cov_pose_dst.block<3, 3>(3, 3);
  return true;
}

bool CovPoseInverse::TransformPoint(const Eigen::VectorXd& src,
                                    Eigen::VectorXd& dst) const {
  Eigen::Vector4d qvec_src;
  qvec_src(1) = src(0) / 2.0;
  qvec_src(2) = src(1) / 2.0;
  qvec_src(3) = src(2) / 2.0;
  qvec_src(0) = sqrt(1.0 - qvec_src(1) * qvec_src(1) -
                     qvec_src(2) * qvec_src(2) - qvec_src(3) * qvec_src(3));

  Eigen::Vector3d tvec_src(src(3), src(4), src(5));
  Eigen::Vector4d qvec_dst;
  Eigen::Vector3d tvec_dst;
  InvertPose(qvec_src, tvec_src, &qvec_dst, &tvec_dst);
  dst.setZero(6);
  dst(0) = 2.0 * qvec_dst(1);
  dst(1) = 2.0 * qvec_dst(2);
  dst(2) = 2.0 * qvec_dst(3);
  dst(3) = tvec_dst(0);
  dst(4) = tvec_dst(1);
  dst(5) = tvec_dst(2);
  return true;
}

}  // namespace colmap