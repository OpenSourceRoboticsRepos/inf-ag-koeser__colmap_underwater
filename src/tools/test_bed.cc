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

#include "base/camera_models.h"
#include "base/ray3d.h"
#include "util/logging.h"
#include "util/math.h"
#include "util/misc.h"

#include <mutex>
#include <thread>

using namespace colmap;

int main(int argc, char** argv) {
  InitializeGlog(argv);
  PrintHeading1("Test bed");

  Eigen::Vector3d v(0.0, 0.02, 0.99);
  v.normalize();
  
  Eigen::Vector3d oc(0.0, 0.0, 2.0);
  double r = 1.0;

  Ray3D ray(Eigen::Vector3d(0.0, 0.0, 0.0), v);
  double dmin, dmax;
  int num_int = RaySphereIntersection(ray, oc, r, &dmin, &dmax);

  std::cout << "number of intersection: " << num_int << "\n";

  std::cout << "p1: " << ray.At(dmin).transpose() << "\n";
  std::cout << "p2: " << ray.At(dmax).transpose() << "\n";

  std::cout << "l.dot(l): " << v.dot(v) << "\n";
}