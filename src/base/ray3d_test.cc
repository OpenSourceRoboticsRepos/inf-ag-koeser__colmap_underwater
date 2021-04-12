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
  BOOST_CHECK_EQUAL(ray3D.OriX(), 0);
  BOOST_CHECK_EQUAL(ray3D.OriY(), 0);
  BOOST_CHECK_EQUAL(ray3D.OriZ(), 0);
  BOOST_CHECK_EQUAL(ray3D.Dir()[0], 0);
  BOOST_CHECK_EQUAL(ray3D.Dir()[1], 0);
  BOOST_CHECK_EQUAL(ray3D.Dir()[2], 1.0);

  BOOST_CHECK_EQUAL(ray3D.Ori()[0], ray3D.OriX());
  BOOST_CHECK_EQUAL(ray3D.Ori()[1], ray3D.OriY());
  BOOST_CHECK_EQUAL(ray3D.Ori()[2], ray3D.OriZ());

  const Eigen::Vector3d ori_new(1.0, -2.3, 1.5);
  Eigen::Vector3d dir_new(-1.6, 2.3, 0.2);
  ray3D.SetOri(ori_new);
  ray3D.SetDir(dir_new);
  dir_new.normalize();

  BOOST_CHECK_EQUAL(ray3D.OriX(), ori_new.x());
  BOOST_CHECK_EQUAL(ray3D.OriY(), ori_new.y());
  BOOST_CHECK_EQUAL(ray3D.OriZ(), ori_new.z());

  BOOST_CHECK_EQUAL(ray3D.Dir()[0], dir_new.x());
  BOOST_CHECK_EQUAL(ray3D.Dir()[1], dir_new.y());
  BOOST_CHECK_EQUAL(ray3D.Dir()[2], dir_new.z());
}

BOOST_AUTO_TEST_CASE(TestRayDirectionNormalization) {
  const Eigen::Vector3d dir_init = Eigen::Vector3d(1.2, 0.2, -0.3);
  Ray3D ray3D(Eigen::Vector3d(0.0, 0.0, 0.0), dir_init);
  Eigen::Vector3d dir = ray3D.Dir();
  BOOST_CHECK_EQUAL(dir.norm(), 1.0);

  const Eigen::Vector3d dir_init2 = Eigen::Vector3d(0.6, -0.9, -1.3);
  Ray3D ray3D2(Eigen::Vector3d(0.0, 0.0, 0.0), dir_init2);
  Eigen::Vector3d dir2 = ray3D2.Dir();
  BOOST_CHECK_EQUAL(dir2.norm(), 1.0);
}