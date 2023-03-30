#define TEST_NAME "base/covariance_transform"
#include "util/testing.h"

#include "base/covariance_transform.h"
#include "base/pose.h"
#include "util/math.h"
#include "util/random.h"

#include <iostream>

using namespace colmap;

BOOST_AUTO_TEST_CASE(TestCovEulerZYXToQuaternionToEulerZYX) {
  const size_t kNumTests = 100;
  for (size_t i = 0; i < kNumTests; i++) {
    Eigen::Vector3d euler(DegToRad(RandomReal(-50.0, 50.0)),
                          DegToRad(RandomReal(-50.0, 50.0)),
                          DegToRad(RandomReal(-50.0, 50.0)));
    // Eigen::Vector3d euler(DegToRad(10.0), DegToRad(5.0), DegToRad(-8.0));
    Eigen::Matrix3d cov_euler = Eigen::Matrix3d::Identity();
    // cov_euler(0, 0) = std::pow(DegToRad(RandomReal(-5.0, 5.0)), 2);
    // cov_euler(1, 1) = std::pow(DegToRad(RandomReal(-5.0, 5.0)), 2);
    // cov_euler(2, 2) = std::pow(DegToRad(RandomReal(-5.0, 5.0)), 2);
    cov_euler(0, 0) = 1e-6;
    cov_euler(1, 1) = 1e-6;
    cov_euler(2, 2) = 1e-6;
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

BOOST_AUTO_TEST_CASE(TestCovPoseInverse) {
  const size_t kNumTests = 100;
  for (size_t i = 0; i < kNumTests; i++) {
    Eigen::Vector3d euler(DegToRad(RandomReal(-50.0, 50.0)),
                          DegToRad(RandomReal(-50.0, 50.0)),
                          DegToRad(RandomReal(-50.0, 50.0)));
    Eigen::Vector4d qvec = RotationMatrixToQuaternion(
        EulerAnglesToRotationMatrix(euler(0), euler(1), euler(2)));
    Eigen::Vector3d tvec(RandomReal(-20.0, 20.0), RandomReal(-20.0, 20.0),
                         RandomReal(-20.0, 20.0));
    Eigen::Matrix3d cov_qvec = Eigen::Matrix3d::Identity();
    cov_qvec(0, 0) = 1e-4;
    cov_qvec(1, 1) = 1e-4;
    cov_qvec(2, 2) = 1e-4;

    Eigen::Matrix3d cov_tvec = Eigen::Matrix3d::Identity();
    cov_tvec(0, 0) = 1e-4;
    cov_tvec(1, 1) = 1e-4;
    cov_tvec(2, 2) = 1e-4;

    Eigen::Vector4d ref_inv_qvec;
    Eigen::Vector3d ref_inv_tvec;
    InvertPose(qvec, tvec, &ref_inv_qvec, &ref_inv_tvec);

    // Transform covariance
    Eigen::Vector4d inv_qvec;
    Eigen::Vector3d inv_tvec;
    Eigen::Matrix3d cov_inv_qvec;
    Eigen::Matrix3d cov_inv_tvec;

    CovPoseInverse cov_tform_pose_inverse;
    BOOST_CHECK(cov_tform_pose_inverse.Transform(qvec, tvec, cov_qvec, cov_tvec,
                                                 inv_qvec, inv_tvec,
                                                 cov_inv_qvec, cov_inv_tvec));
    BOOST_CHECK(inv_qvec.isApprox(ref_inv_qvec, 1e-4));
    BOOST_CHECK(inv_tvec.isApprox(ref_inv_tvec, 1e-4));

    std::cout << "ref inv qvec: " << ref_inv_qvec.transpose() << std::endl;
    std::cout << "inv qvec: " << inv_qvec.transpose() << std::endl;
    std::cout << "ref inv tvec: " << ref_inv_tvec.transpose() << std::endl;
    std::cout << "inv tvec: " << inv_tvec.transpose() << std::endl;

    // Converting back
    Eigen::Vector4d qvec_back;
    Eigen::Vector3d tvec_back;
    Eigen::Matrix3d cov_qvec_back;
    Eigen::Matrix3d cov_tvec_back;
    BOOST_CHECK(cov_tform_pose_inverse.Transform(
        inv_qvec, inv_tvec, cov_inv_qvec, cov_inv_tvec, qvec_back, tvec_back,
        cov_qvec_back, cov_tvec_back));

    BOOST_CHECK(qvec_back.isApprox(qvec, 1e-4));
    BOOST_CHECK(tvec_back.isApprox(tvec, 1e-4));
    BOOST_CHECK(cov_qvec_back.isApprox(cov_qvec, 1e-4));
    BOOST_CHECK(cov_tvec_back.isApprox(cov_tvec, 1e-4));

    std::cout << "ref cov qvec: \n" << cov_qvec << std::endl;
    std::cout << "cov qvec: \n" << cov_qvec_back << std::endl;

    std::cout << "ref cov tvec: \n" << cov_tvec << std::endl;
    std::cout << "cov tvec: \n" << cov_tvec_back << std::endl;
  }
}