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

#include "base/camera.h"
#include "util/logging.h"
#include "util/misc.h"
#include "util/random.h"

using namespace colmap;

int main(int argc, char** argv) {
  InitializeGlog(argv);
  PrintHeading1("Test bed");

  std::vector<double> camera_params = {
      870.3055459345984,     869.8407608478258,    648,
      514,     -0.113777498894935,   0.083360259956171,
      0.0004585327547922456, 0.0001801356854219933};
  // std::vector<double> camera_params = {870, 870, 640, 520, 0.0, 0.0, 0.0,
  // 0.0};
  std::vector<double> non_svp_params = {
      0.0, 0.003, 0.001, 0.05, 0.007, 1.003, 1.473, 1.333};

  Camera camera;
  camera.SetModelIdFromName("OPENCV");
  camera.SetParams(camera_params);
  camera.SetNonSvpModelIdFromName("THICK_SPHERICAL_REFRACTION");
  camera.SetNonSvpParams(non_svp_params);
  Eigen::Vector2d image_point(648, 514);

  const double depth = 0.0;
  Eigen::Vector3d world_point =
      camera.ImageToWorldPointNonSvp(image_point, depth);

  Eigen::Vector2d image_proj = camera.WorldToImageNonSvp(world_point);
  std::cout << "world point: " << world_point.transpose() << "\n";
  std::cout << "image point: " << image_proj.transpose() << "\n";
  
  // for (double x = -0.5; x <= 0.5; x += 0.1) {
  //   for (double y = -0.5; y <= 0.5; y += 0.1) {
  //     for (double z = 0.01; z <= 0.04; z += 0.1) {
  //       Eigen::Vector3d world_point(x, y, z);
  //       const double depth = world_point.norm();
  //       Eigen::Vector2d image_proj = camera.WorldToImageNonSvp(world_point);

  //       Eigen::Vector3d world_point2 =
  //           camera.ImageToWorldPointNonSvp(image_proj, depth);

  //       CHECK_LT(std::abs(world_point(0) - world_point2(0)), 1e-6);
  //       CHECK_LT(std::abs(world_point(1) - world_point2(1)), 1e-6);
  //       CHECK_LT(std::abs(world_point(2) - world_point2(2)), 1e-6);
  //     }
  //   }
  // }

  // for (double x = 0.0; x < 1280; x += 9.9) {
  //   for (double y = 0.0; y < 1000; y += 9.9) {
  //     const double depth = RandomReal(0.01, 0.04);
  //     Eigen::Vector2d image_point(x, y);
  //     Eigen::Vector3d world_point =
  //         camera.ImageToWorldPointNonSvp(image_point, depth);
  //     Eigen::Vector2d image_proj = camera.WorldToImageNonSvp(world_point);
  //     CHECK_LT(std::abs(image_point(0) - image_proj(0)), 1e-6);
  //     CHECK_LT(std::abs(image_point(1) - image_proj(1)), 1e-6);
  //   }
  // }
}