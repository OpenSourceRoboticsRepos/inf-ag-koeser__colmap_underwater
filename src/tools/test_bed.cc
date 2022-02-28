// Copyright (c) 2018, ETH Zurich and UNC Chapel Hill.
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
#include <iostream>

#include <Eigen/Dense>
#include <ceres/rotation.h>

#include "base/pose.h"
#include "util/math.h"

using namespace colmap;

int main(int argc, char** argv) {
  if (false) {
    const Eigen::Vector3d std_rotation(DegToRad(10.0), DegToRad(10.0),
                                       DegToRad(10.0));
    const Eigen::Vector3d std_translation(0.2, 0.2, 0.2);

    int method = 2;

    // Set information matrix
    Eigen::Matrix<double, 6, 6> information =
        Eigen::Matrix<double, 6, 6>::Identity();
    if (method == 1) {
      information(0, 0) = 1.0 / (std_translation(0) * std_translation(0));
      information(1, 1) = 1.0 / (std_translation(1) * std_translation(1));
      information(2, 2) = 1.0 / (std_translation(2) * std_translation(2));
      information(3, 3) = 1.0 / (std_rotation(0) * std_rotation(0));
      information(4, 4) = 1.0 / (std_rotation(1) * std_rotation(1));
      information(5, 5) = 1.0 / (std_rotation(2) * std_rotation(2));
    } else if (method == 2) {
      Eigen::Vector4d std_qvec =
          RotationMatrixToQuaternion(EulerAnglesToRotationMatrix(
              std_rotation(0), std_rotation(1), std_rotation(2)));
      information(0, 0) = 1.0 / (std_translation(0) * std_translation(0));
      information(1, 1) = 1.0 / (std_translation(1) * std_translation(1));
      information(2, 2) = 1.0 / (std_translation(2) * std_translation(2));
      information(3, 3) = 1.0 / (4.0 * std_qvec(1) * std_qvec(1));
      information(4, 4) = 1.0 / (4.0 * std_qvec(2) * std_qvec(2));
      information(5, 5) = 1.0 / (4.0 * std_qvec(3) * std_qvec(3));
    }

    // information = Eigen::Matrix<double, 6, 6>::Identity() * 40000;
    Eigen::Matrix<double, 6, 6> sqrt_information = information.llt().matrixL();

    Eigen::Vector3d translation_error(0.01, 0.01, 0.01);
    Eigen::Vector3d rotation_error(DegToRad(10.0), DegToRad(10.0),
                                   DegToRad(10.0));

    Eigen::Vector4d qvec_error =
        RotationMatrixToQuaternion(EulerAnglesToRotationMatrix(
            rotation_error(0), rotation_error(1), rotation_error(2)));
    Eigen::Vector3d angle_axis_error;
    ceres::QuaternionToAngleAxis(qvec_error.data(), angle_axis_error.data());
    Eigen::Vector6d pose_error;
    pose_error(0) = translation_error(0);
    pose_error(1) = translation_error(1);
    pose_error(2) = translation_error(2);
    pose_error(3) = 2.0 * qvec_error(1);
    pose_error(4) = 2.0 * qvec_error(2);
    pose_error(5) = 2.0 * qvec_error(3);

    Eigen::Vector6d weighted_pose_error = pose_error;
    weighted_pose_error.applyOnTheLeft(sqrt_information);

    std::cout << "sqrt information: \n" << information << std::endl;
    std::cout << "         error: " << pose_error.transpose() << std::endl;
    std::cout << "weighted error: " << weighted_pose_error.transpose()
              << std::endl;
  }
  return 0;
}