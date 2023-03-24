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

bool CovEulerZYXToQuaternion::Transform(const Eigen::Vector3d& euler_angles,
                                        const Eigen::Matrix3d& cov_euler,
                                        Eigen::Vector4d& qvec,
                                        Eigen::Matrix4d& cov_qvec) const {
  Eigen::VectorXd res_qvec;
  Eigen::MatrixXd res_cov;
  if (!TransformImpl(euler_angles, cov_euler, res_qvec, res_cov)) return false;
  qvec(0) = res_qvec(0);
  qvec(1) = res_qvec(1);
  qvec(2) = res_qvec(2);
  qvec(3) = res_qvec(3);
  cov_qvec = res_cov;
  return true;
}

bool CovEulerZYXToQuaternion::TransformPoint(const Eigen::VectorXd& src,
                                             Eigen::VectorXd& dst) const {
  if (src.size() != 3) return false;
  dst.setZero(4);
  const Eigen::Matrix3d R = EulerAnglesToRotationMatrix(src(0), src(1), src(2));
  dst = RotationMatrixToQuaternion(R);
  return true;
}
}  // namespace colmap