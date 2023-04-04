#include <iostream>

#include <Eigen/Dense>

#include "base/covariance_transform.h"
#include "base/pose.h"
#include "util/math.h"
#include "util/pose_prior_utils.h"

using namespace colmap;

int main(int argc, char* argv[]) {
  if (false) {
    // Eigen::Vector3d tvec_c2w(1000.0, 0, 0);
    // Eigen::Matrix3d cov_tvec_c2w = Eigen::Matrix3d::Identity();
    // Eigen::Vector4d qvec_c2w;
    // Eigen::Matrix3d cov_qvec_c2w;

    // cov_tvec_c2w(0, 0) = 1e-8;
    // cov_tvec_c2w(1, 1) = 1e-8;
    // cov_tvec_c2w(2, 2) = 1e-8;

    // Eigen::Vector3d euler_c2w(DegToRad(0.0), DegToRad(0.0), DegToRad(0.0));
    // Eigen::Matrix3d cov_euler_c2w = Eigen::Matrix3d::Identity();
    // cov_euler_c2w(0, 0) = 1e-8;
    // cov_euler_c2w(1, 1) = std::pow(DegToRad(5.0), 2);
    // // cov_euler_c2w(2, 2) = std::pow(DegToRad(20.0), 2);
    // cov_euler_c2w(2, 2) = 1e-8;

    // CovEulerZYXToQuaternion cov_tform_euler2quat;
    // cov_tform_euler2quat.Transform(euler_c2w, cov_euler_c2w, qvec_c2w,
    //                                cov_qvec_c2w);

    // std::cout << "qvec c2w: \n" << qvec_c2w.transpose() << std::endl;
    // std::cout << "cov qvec c2w: \n" << cov_qvec_c2w << std::endl;
    // std::cout << "tvec c2w: \n" << tvec_c2w.transpose() << std::endl;
    // std::cout << "cov tvec c2w: \n" << cov_tvec_c2w << std::endl;

    // std::cout << "======================================" << std::endl;
    // std::cout << "Covariance transform inverse the pose " << std::endl;
    // std::cout << "======================================" << std::endl;
    // Eigen::Vector4d qvec_w2c_ref;
    // Eigen::Vector3d tvec_w2c_ref;

    // InvertPose(qvec_c2w, tvec_c2w, &qvec_w2c_ref, &tvec_w2c_ref);

    // std::cout << "qvec w2c ref: \n" << qvec_w2c_ref.transpose() << std::endl;
    // std::cout << "tvec w2c ref: \n" << tvec_w2c_ref.transpose() << std::endl;

    // Eigen::Vector4d qvec_w2c;
    // Eigen::Vector3d tvec_w2c;
    // Eigen::Matrix3d cov_qvec_w2c;
    // Eigen::Matrix3d cov_tvec_w2c;

    // CovPoseInverse cov_tform_pose_inverse;
    // cov_tform_pose_inverse.Transform(qvec_c2w, tvec_c2w, cov_qvec_c2w,
    //                                  cov_tvec_c2w, qvec_w2c, tvec_w2c,
    //                                  cov_qvec_w2c, cov_tvec_w2c);

    // std::cout << "qvec w2c: \n" << qvec_w2c.transpose() << std::endl;
    // std::cout << "cov qvec w2c: \n" << cov_qvec_w2c << std::endl;
    // std::cout << "tvec w2c: \n" << tvec_w2c.transpose() << std::endl;
    // std::cout << "cov tvec w2c: \n" << cov_tvec_w2c << std::endl;

    // Eigen::Vector3d euler0(DegToRad(5.0), DegToRad(4.0), DegToRad(-4.0));
    // Eigen::Vector3d delta_euler(DegToRad(0.7), DegToRad(0.), DegToRad(0.));

    // Eigen::Vector3d res_euler = euler0 + delta_euler;

    // Eigen::Matrix3d R0 =
    //     EulerAnglesToRotationMatrix(euler0(0), euler0(1), euler0(2));
    // Eigen::Matrix3d R_delta = EulerAnglesToRotationMatrix(
    //     DegToRad(0.7), DegToRad(0.4), DegToRad(-0.6));

    // Eigen::Matrix3d R_res = R_delta * R0;

    // std::cout << "res euler: \n"
    //           << EulerAnglesToRotationMatrix(res_euler(0), res_euler(1),
    //                                          res_euler(2))
    //           << std::endl;
    // std::cout << "res R : \n" << R_res << std::endl;
  }

  if (false) {
    Eigen::Vector4d qvec(1.0, 0.0, 0.0, 0.0);
    Eigen::Vector3d tvec(0.0, 0.0, 0.0);

    Eigen::Matrix7d cov = Eigen::Matrix7d::Identity();

    Eigen::Vector4d qvec_rel(1.0, 0.0, 0.0, 0.0);
    Eigen::Vector3d tvec_rel(0.0, 0.0, 0.0);

    Eigen::Matrix7d cov_rel = Eigen::Matrix7d::Identity();
    cov_rel *= 1e-20;

    Eigen::Vector4d qvec_res, qvec_ref;
    Eigen::Vector3d tvec_res, tvec_ref;

    Eigen::Matrix7d cov_res;
    ConcatenatePoses(qvec, tvec, qvec_ref, tvec_rel, &qvec_ref, &tvec_ref);

    CovPoseTransform cov_pose_tform;
    cov_pose_tform.Transform(qvec, tvec, cov, qvec_rel, tvec_rel, cov_rel,
                             qvec_res, tvec_res, cov_res);

    std::cout << "Ref qvec: " << qvec_ref.transpose() << std::endl;
    std::cout << "Ref tvec: " << tvec_ref.transpose() << std::endl;

    std::cout << "Res qvec: " << qvec_res.transpose() << std::endl;
    std::cout << "Res tvec: " << tvec_res.transpose() << std::endl;

    std::cout << "Cov res: \n" << cov_res << std::endl;
  }

  if (true) {
    PosePrior pose_prior_utils;
    Eigen::Vector4d qvec_w2p;
    Eigen::Vector3d tvec_w2p;
    Eigen::Matrix7d cov_w2p;
    pose_prior_utils.Read(
        "/media/mshe/DATA/MyFile/GEOMAR/projects/omv_src/colmap-project/"
        "dataset/new_auv_sets/Luise_258/reconstruction/pose_priors_5/"
        "AL583_0078_GMR_CAM-78_20221027_132428.224.csv",
        &qvec_w2p, &tvec_w2p, &cov_w2p);

    std::cout << "qvec w2p: " << qvec_w2p.transpose() << std::endl;
    std::cout << "tvec w2p: " << tvec_w2p.transpose() << std::endl;

    std::cout << "cov:" << std::endl;
    std::cout << cov_w2p << std::endl;
    std::cout << "information:" << std::endl;
    std::cout << cov_w2p.inverse() << std::endl;
  }
  return true;
}