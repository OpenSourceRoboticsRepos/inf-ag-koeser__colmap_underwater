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
#include "util/geo_conversion.h"
#endif

using namespace colmap;

// Eigen::Matrix3d OuterProduct(const Eigen::Vector3d& v1, const
// Eigen::Vector3d& v2) {
//   Eigen::Matrix3d res;
//   res(0,0) = v1(0) * v2(0); res(0,1) = v1(0) * v2(1);
//   res(1,0) = v1(1) * v2(0); res(1,1) = v1(1) * v2(1);
//   res(2,0) = v1(1) * v2(0); res(2,1) = v1(2) * v2(1);
//   v1.kno
// }

int main(int argc, char** argv) {
  InitializeGlog(argv);
  PrintHeading1("Test bed");

#ifdef GDAL_ENABLED
  GeoConversion geo(1, true);

  std::cout << geo.GetUTMZone() << std::endl;
#else
  std::cerr << "ERROR: GDAL is disabled, you can not do this unless you enable "
               "it in CMake"
            << std::endl;
#endif
}