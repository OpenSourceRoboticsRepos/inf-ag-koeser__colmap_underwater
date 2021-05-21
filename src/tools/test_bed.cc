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

using namespace colmap;

int main(int argc, char** argv) {
  InitializeGlog(argv);
  PrintHeading1("Test bed");
  std::vector<double> camera_params = {
      870.3055459345984,     869.8407608478258,    648.0598537201613,
      514.4855082312688,     -0.113777498894935,   0.083360259956171,
      0.0004585327547922456, 0.0001801356854219933};
  std::vector<double> non_svp_params = {0.0,   0.0,   -1.0,  0.05,
                                        0.007, 1.003, 1.523, 1.333};

  Camera camera;
  camera.SetWidth(1280);
  camera.SetHeight(1024);
  camera.SetModelIdFromName("OPENCV");
  camera.SetParams(camera_params);
  camera.SetNonSvpModelIdFromName("THICK_PLANAR_REFRACTION");
  camera.SetNonSvpParams(non_svp_params);

  Camera target_camera = camera.GetClosestSvpCameraModel(5.0, 10.0);

  std::cout << "original camera parameters: \n"
            << camera.ParamsToString() << std::endl;
  std::cout << "target camera parameters: \n"
            << target_camera.ParamsToString() << std::endl;
}