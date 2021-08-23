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

#include "util/logging.h"
#include "util/math.h"
#include "util/misc.h"

#ifdef GDAL_ENABLED
#include "util/geo_conversion.h"
#endif

using namespace colmap;

int main(int argc, char** argv) {
  InitializeGlog(argv);
  PrintHeading1("Test bed");

  Eigen::Vector2d pos1(6.03348e+6, 577847);
  Eigen::Vector2d pos2(6.03348e+6, 577848);

  Eigen::Vector2d mov(pos2 - pos1);

  std::cout << "movement: " << mov.transpose() << std::endl;

  Eigen::Vector3d dir(mov(0), mov(1), 0.0);

  // double yaw = 0.350689;

  // Eigen::Matrix3d Rz = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();


  // Eigen::Vector3d heading_auv(1.0, 0.0, 0.0);

  // Eigen::Vector3d heading_world = Rz * heading_auv;

  // std::cout << "direction vector: " << dir.normalized().transpose() << std::endl;

  // std::cout << "heading_world: " << heading_world.normalized().transpose() << std::endl;
}