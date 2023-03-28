#define TEST_NAME "base/covariance_transform"
#include "util/testing.h"

#include "base/covariance_transform.h"
#include "base/pose.h"
#include "util/math.h"
#include "util/random.h"

#include <iostream>

using namespace colmap;

BOOST_AUTO_TEST_CASE(TestEulerZYXToQuaternionToEulerZYX) {
  const size_t kNumTests = 100;
  for (size_t i = 0; i < kNumTests; i++) {
    Eigen::Vector3d euler(DegToRad(RandomReal(-50.0, 50.0)),
                          DegToRad(RandomReal(-50.0, 50.0)),
                          DegToRad(RandomReal(-50.0, 50.0)));
    //Eigen::Vector3d euler(DegToRad(10.0), DegToRad(5.0), DegToRad(-8.0));
    Eigen::Matrix3d cov_euler = Eigen::Matrix3d::Identity();
    // cov_euler(0, 0) = std::pow(DegToRad(RandomReal(-5.0, 5.0)), 2);
    // cov_euler(1, 1) = std::pow(DegToRad(RandomReal(-5.0, 5.0)), 2);
    // cov_euler(2, 2) = std::pow(DegToRad(RandomReal(-5.0, 5.0)), 2);
    cov_euler(0, 0) = 1e-4;
    cov_euler(1, 1) = 1e-4;
    cov_euler(2, 2) = 1e-4;
    Eigen::Vector4d qvec;
    Eigen::Matrix3d cov_qvec;

    Eigen::Vector4d ref_qvec = RotationMatrixToQuaternion(
        EulerAnglesToRotationMatrix(euler(0), euler(1), euler(2)));

    CovEulerZYXToQuaternion cov_tform_euler2quat;
    BOOST_CHECK(
        cov_tform_euler2quat.Transform(euler, cov_euler, qvec, cov_qvec));
    BOOST_CHECK(qvec.isApprox(ref_qvec, 1e-6));

    std::cout << "ref qvec: " << ref_qvec.transpose() << std::endl;
    std::cout << "qvec: " << qvec.transpose() << std::endl;

    // Converting back to euler
    Eigen::Vector3d euler_out;
    Eigen::Matrix3d cov_euler_out;
    CovQuaternionToEulerZYX cov_tform_quat2euler;
    BOOST_CHECK(cov_tform_quat2euler.Transform(qvec, cov_qvec, euler_out,
                                               cov_euler_out));
    BOOST_CHECK(euler.isApprox(euler_out, 1e-6));
    BOOST_CHECK(cov_euler.isApprox(cov_euler_out, 1e-6));
  }
}