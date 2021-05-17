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
#include <mutex>
#include <thread>

#include "base/camera.h"
#include "util/logging.h"
#include "util/math.h"
#include "util/misc.h"
#include "util/random.h"

using namespace colmap;

void TestComputeRefraction() {
  size_t num_tests = 1000;
  for (size_t tt = 0; tt < num_tests; tt++) {
    // random n1 and n2
    double n1 = RandomReal(0.5, 2.0);
    double n2 = RandomReal(0.5, 2.0);
    std::cout << "n1: " << n1 << " , n2: " << n2 << "\n";

    Eigen::Vector3d normal(0.0, 0.0, -1.0);
    Eigen::Vector3d v(0.0, 0.0, 1.0);
    // cricle angle calculation
    double angle_max = 80.0;
    if (n1 > n2) {
      double critical_angle = RadToDeg(std::asin(n2 / n1));
      angle_max = critical_angle;
    }

    double angle = RandomReal(-angle_max, angle_max);
    Eigen::Matrix3d R =
        Eigen::AngleAxisd(DegToRad(angle), Eigen::Vector3d(0.0, 1.0, 0.0))
            .toRotationMatrix();
    v = R * v;
    double theta1 = std::acos(v.dot(-1.0 * normal));
    ComputeRefraction(normal, n1, n2, &v);

    double theta2 = std::acos(v.dot(normal));
    double left = sin(theta1) * n1;
    double right = sin(theta2) * n2;

    std::cout << "left: " << left << " , right: " << right << "\n";
  }
}

void TestRayPlaneIntersectionNaive() {
  Eigen::Vector3d ori(0.6, 2.3, -0.9);
  Eigen::Vector3d dir(0.7, 0.4, 0.3);
  Eigen::Vector3d normal(1.0, -2.3, -0.7);
  normal = -1.0 * normal;
  Eigen::Vector3d p0(3.2, 4.8, -6.3);
  double distance = (ori - p0).norm();
  double d;
  bool is_intersect = RayPlaneIntersection(ori, dir.normalized(), normal.normalized(), distance, &d);
  Eigen::Vector3d point = ori + d * dir;
  
  std::cout << "is_intersect: " << is_intersect << "\n";
  std::cout << "distance: " << d << "\n";
  std::cout << point.transpose() << "\n";
}

int main(int argc, char** argv) {
  InitializeGlog(argv);
  PrintHeading1("Test bed");
  TestRayPlaneIntersectionNaive();
}