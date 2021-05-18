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

#define TEST_NAME "base/camera_non_svp_models"
#include "util/testing.h"

#include "base/camera_non_svp_models.h"

using namespace colmap;

template <typename CameraNonSvpModel, typename CameraModel>
void TestWorldToImageToWorld(const std::vector<double>& non_svp_params,
                             const std::vector<double>& camera_params,
                             const Eigen::Vector3d& world_point0) {
  double x, y, xx, yy;
  Eigen::Vector3d world_point1, world_point2;
  const double depth = world_point0.norm();
  CameraNonSvpModel::template WorldToImage<CameraModel, double>(
      non_svp_params.data(), camera_params.data(), world_point0, &x, &y);
  CameraNonSvpModelWorldToImage(
      CameraModel::model_id, CameraNonSvpModel::non_svp_model_id, camera_params,
      non_svp_params, world_point0, &xx, &yy);
  BOOST_CHECK_EQUAL(x, xx);
  BOOST_CHECK_EQUAL(y, yy);
  CameraNonSvpModel::template ImageToWorldPoint<CameraModel, double>(
      non_svp_params.data(), camera_params.data(), x, y, depth, &world_point1);
  CameraNonSvpModelImageToWorldPoint(
      CameraModel::model_id, CameraNonSvpModel::non_svp_model_id, camera_params,
      non_svp_params, xx, yy, &world_point2);
  BOOST_CHECK_EQUAL(world_point1(0), world_point2(0));
  BOOST_CHECK_EQUAL(world_point1(1), world_point2(1));
  BOOST_CHECK_EQUAL(world_point1(2), world_point2(2));
  BOOST_CHECK_LT(std::abs(world_point1(0) - world_point0(0)), 1e-6);
  BOOST_CHECK_LT(std::abs(world_point1(1) - world_point0(1)), 1e-6);
  BOOST_CHECK_LT(std::abs(world_point1(2) - world_point0(2)), 1e-6);
  BOOST_CHECK_LT(std::abs(world_point2(0) - world_point0(0)), 1e-6);
  BOOST_CHECK_LT(std::abs(world_point2(1) - world_point0(1)), 1e-6);
  BOOST_CHECK_LT(std::abs(world_point2(2) - world_point0(2)), 1e-6);
}

template <typename CameraNonSvpModel, typename CameraModel>
void TestImageToWorldToImage(const std::vector<double>& non_svp_params,
                             const std::vector<double>& camera_params,
                             const double x0, const double y0,
                             const double depth) {
  Eigen::Vector3d world_point1;
  Eigen::Vector3d world_point2;
  double x, y;
  CameraNonSvpModel::template ImageToWorldPoint<CameraModel, double>(
      non_svp_params.data(), camera_params.data(), x0, y0, depth,
      &world_point1);
  CameraNonSvpModelImageToWorldPoint(
      CameraModel::model_id, CameraNonSvpModel::non_svp_model_id, camera_params,
      non_svp_params, x0, y0, depth, &world_point2);
  BOOST_CHECK_EQUAL(world_point1(0), world_point1(0));
  BOOST_CHECK_EQUAL(world_point1(1), world_point1(1));
  BOOST_CHECK_EQUAL(world_point1(2), world_point1(2));
  CameraNonSvpModel::template WorldToImage<CameraModel, double>(
      non_svp_params.data(), camera_params.data(), world_point1, &x, &y);
  BOOST_CHECK_LT(std::abs(x - x0), 1e-6);
  BOOST_CHECK_LT(std::abs(y - y0), 1e-6);
}
