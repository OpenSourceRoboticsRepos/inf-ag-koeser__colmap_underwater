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

#ifdef GDAL_ENABLED
#include <util/geo_conversion.h>
#endif

using namespace colmap;

void TestNonSvpImageToWorld() {
  Camera camera;
  camera.SetModelIdFromName("PINHOLE");
  std::vector<double> camera_params{960.0, 960.0, 500,   500};
  camera.SetParams(camera_params);

  std::vector<double> non_svp_params{0.001, 0.002, 0.03, 0.05,
                                     0.007, 1.0,   1.5,  1.33};
  camera.SetNonSvpModelIdFromName("THICK_SPHERICAL_REFRACTION");
  camera.SetNonSvpParams(non_svp_params);

  Eigen::Vector2d image_point(0.0001, 0.0004);
  Ray3D ray = camera.ImageToWorldNonSvp(image_point);
  std::cout << ray.ori.transpose() << " , " << ray.dir.transpose() << "\n";

  Eigen::Vector3d world_point = camera.ImageToWorldPointNonSvp(image_point, 2.0);
  
  Eigen::Vector2d image_proj = camera.WorldToImageNonSvp(world_point);

  std::cout << "world point:      " << world_point.transpose() << "\n";
  std::cout << "image point:      " << image_point.transpose() << "\n";
  std::cout << "image projection: " << image_proj.transpose() << "\n";

  std::cout << "print epsilon: " << std::numeric_limits<double>::epsilon() << "\n";

}

void TestRaySphereIntersection() {
  Ray3D ray;
  ray.dir = Eigen::Vector3d(0.0, 0.0, 1.0);
  Eigen::Vector3d center(0.0, 0.0, 3.0);
  double r = 1.0;
  double dmin, dmax;
  int num = RaySphereIntersection(ray.ori, ray.dir, center, r, &dmin, &dmax);

  std::cout << "dmin: " << dmin << " , point: " << ray.At(dmin).transpose()
            << "\n";
  std::cout << "dmax: " << dmax << " , point: " << ray.At(dmax).transpose()
            << "\n";
}

void Test(const Eigen::Vector3d& vec){
  std::cout << vec << "\n";
}

int main(int argc, char** argv) {
  InitializeGlog(argv);
  PrintHeading1("Test bed");
  TestNonSvpImageToWorld();

  //TestRaySphereIntersection();

}