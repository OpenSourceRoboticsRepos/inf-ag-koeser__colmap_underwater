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
#include "base/camera_non_svp_models.h"
#include "util/logging.h"
#include "util/misc.h"
#include "util/random.h"

using namespace colmap;

void TestFunc() {
  int non_svp_model_id = 1;
  int model_id = 0;
#define CAMERA_COMBINATION_MODEL_CASE(CameraNonSvpModel, CameraModel) \
  if (non_svp_model_id == CameraNonSvpModel::kNonSvpModelId &&        \
      model_id == CameraModel::kModelId) {                            \
    std::cout << CameraNonSvpModel::non_svp_model_name << " , "       \
              << CameraModel::model_name << std::endl;                \
  } else

  CAMERA_COMBINATION_MODEL_IF_ELSE_CASES

#undef CAMERA_COMBINATION_MODEL_CASE
}

#ifndef TEST_MACRO_FUNCTION
#define TEST_MACRO_FUNCTION(a, b) std::cout << a << std::endl;

#endif
int main(int argc, char** argv) {
  InitializeGlog(argv);
  PrintHeading1("Test bed");

  TestFunc();

  TEST_MACRO_FUNCTION("Haha", );
}