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
// SUBSTITUTE GOODS OR SERVICESCOLMAP_ADD_TES>T; LOSS OF USE, DATA, OR PROFITS;
// OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
// WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
// OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF
// ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// Author: Johannes L. Schoenberger (jsch-at-demuc-dot-de)

#define TEST_NAME "base/ray3d_test"
#include "util/testing.h"

#include "base/ray3d.h"

using namespace colmap;

BOOST_AUTO_TEST_CASE(TestDefault) {
  Ray3D ray3D;
  BOOST_CHECK_EQUAL(ray3D.ori[0], 0.0);
  BOOST_CHECK_EQUAL(ray3D.ori[1], 0.0);
  BOOST_CHECK_EQUAL(ray3D.ori[2], 0.0);
  BOOST_CHECK_EQUAL(ray3D.dir[0], 0.0);
  BOOST_CHECK_EQUAL(ray3D.dir[1], 0.0);
  BOOST_CHECK_EQUAL(ray3D.dir[2], 1.0);

  Ray3D ray3D2(Eigen::Vector3d(0.2, 0.1, 0.5), Eigen::Vector3d(1.0, -0.4, 3.0));
  BOOST_CHECK_EQUAL(ray3D2.ori[0], 0.2);
  BOOST_CHECK_EQUAL(ray3D2.ori[1], 0.1);
  BOOST_CHECK_EQUAL(ray3D2.ori[2], 0.5);
  BOOST_CHECK_EQUAL(ray3D2.dir[0],
                    Eigen::Vector3d(1.0, -0.4, 3.0).normalized()[0]);
  BOOST_CHECK_EQUAL(ray3D2.dir[1],
                    Eigen::Vector3d(1.0, -0.4, 3.0).normalized()[1]);
  BOOST_CHECK_EQUAL(ray3D2.dir[2],
                    Eigen::Vector3d(1.0, -0.4, 3.0).normalized()[2]);

  BOOST_CHECK_EQUAL(ray3D2.dir.norm(), 1.0);

  Eigen::Vector3d point = Eigen::Vector3d(0.2, 0.1, 0.5) +
                          0.3 * Eigen::Vector3d(1.0, -0.4, 3.0).normalized();

  BOOST_CHECK_EQUAL(ray3D2.At(0.3)[0], point[0]);
  BOOST_CHECK_EQUAL(ray3D2.At(0.3)[1], point[1]);
  BOOST_CHECK_EQUAL(ray3D2.At(0.3)[2], point[2]);
}


