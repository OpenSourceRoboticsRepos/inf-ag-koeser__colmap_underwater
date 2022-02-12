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

#include "base/pose.h"
#include "util/math.h"

using namespace colmap;

int main(int argc, char** argv) {
  const double rx = DegToRad(1.0);
  const double ry = DegToRad(1.0);
  const double rz = DegToRad(1.0);

  const double tx = 0.03;

  Eigen::Vector4d qvec =
      RotationMatrixToQuaternion(EulerAnglesToRotationMatrix(rx, ry, rz));

  std::cout << "qvec: " << qvec << std::endl;

  const double r_t_scale_0 = rx * tx / (tx * 2.0 * qvec(1));
  const double r_t_scale_1 = ry * tx / (tx * 2.0 * qvec(2));
  const double r_t_scale_2 = rz * tx / (tx * 2.0 * qvec(3));
  std::cout << "r_t_scale_0: " << r_t_scale_0 << std::endl;
  std::cout << "r_t_scale_1: " << r_t_scale_1 << std::endl;
  std::cout << "r_t_scale_2: " << r_t_scale_2 << std::endl;

  //std::cout << "lhs: " << tx * 1.0 / (tx * tx) << std::endl;
  

  Eigen::Matrix<double, 6, 6> information =
      Eigen::Matrix<double, 6, 6>::Identity();

  Eigen::Vector3d rotation_error(DegToRad(1.0), DegToRad(1.0),
                                       DegToRad(1.0));
  Eigen::Vector3d translation_error(0.01, 0.01, 0.01);

  Eigen::Vector4d qvec_error = RotationMatrixToQuaternion(EulerAnglesToRotationMatrix(rotation_error(0), rotation_error(1), rotation_error(2)));

  information(0, 0) = 1.0 / (0.3 * 0.3);
  information(1, 1) = 1.0 / (0.3 * 0.3);
  information(2, 2) = 1.0 / (0.3 * 0.3);
  information(3, 3) = 1.0 / (DegToRad(10.0) * DegToRad(10.0));
  information(4, 4) = 1.0 / (DegToRad(10.0) * DegToRad(10.0));
  information(5, 5) = 1.0 / (DegToRad(10.0) * DegToRad(10.0));

  Eigen::Matrix<double, 6, 6> sqrt_information = information.llt().matrixL();

  std::cout << "sqrt_info1: \n" << sqrt_information << std::endl;

  Eigen::Matrix<double, 6, 1> error, weighted_error;
  error(0) = translation_error(0);
  error(1) = translation_error(1);
  error(2) = translation_error(2);
  error(3) = 2.0 * qvec_error(1);
  error(4) = 2.0 * qvec_error(2);
  error(5) = 2.0 * qvec_error(3);

  weighted_error = error;
  weighted_error.applyOnTheLeft(sqrt_information);

  std::cout << "         error: " << error.transpose() << std::endl;
  std::cout << "weighted error: " << weighted_error.transpose() << std::endl;

  return 0;
}