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

#ifndef COLMAP_SRC_BASE_CAMERA_NON_SVP_MODELS_H_
#define COLMAP_SRC_BASE_CAMERA_NON_SVP_MODELS_H_

#include <iostream>

#include <cfloat>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Dense>

#include <ceres/ceres.h>

#include "base/camera_models.h"
#include "base/ray3d.h"

namespace colmap {
// This file defines several different non-single-view-point camera models and
// arbitrary new non-single-view-point camera models can added by the following
// steps:

static const int kInvalidCameraNonSvpModelId = -1;

#ifndef CAMERA_NON_SVP_MODEL_DEFINITIONS
#define CAMERA_NON_SVP_MODEL_DEFINITIONS(                                    \
    non_svp_model_id_value, non_svp_model_name_value, num_params_value)      \
  static const int kNonSvpModelId = non_svp_model_id_value;                  \
  static const size_t kNumParams = num_params_value;                         \
  static const int non_svp_model_id;                                         \
  static const std::string non_svp_model_name;                               \
  static const size_t num_params;                                            \
  static const std::string params_info;                                      \
                                                                             \
  static inline int InitializeNonSvpModelId() {                              \
    return non_svp_model_id_value;                                           \
  };                                                                         \
  static inline std::string InitializeNonSvpModelName() {                    \
    return non_svp_model_name_value;                                         \
  }                                                                          \
  static inline size_t InitializeNumParams() { return num_params_value; }    \
  static inline std::string InitializeNonSvpModelParamsInfo();               \
                                                                             \
  template <typename CameraModel, typename T>                                \
  static void ImageToWorld(                                                  \
      const T* non_svp_params, const T* camera_params, const T x, const T y, \
      Eigen::Matrix<T, 3, 1>* ray_ori, Eigen::Matrix<T, 3, 1>* ray_dir);     \
                                                                             \
  template <typename CameraModel, typename T>                                \
  static void WorldToImage(const T* non_svp_params, const T* camera_params,  \
                           const Eigen::Matrix<T, 3, 1>& world_point, T* x,  \
                           T* y);
#endif

#ifndef CAMERA_NON_SVP_MODEL_CASES
#define CAMERA_NON_SVP_MODEL_CASES \
  CAMERA_NON_SVP_MODEL_CASE(DoubleLayerSphericalRefractiveInterface)
#endif

#ifndef CAMERA_NON_SVP_MODEL_SWITCH_CASES
#define CAMERA_NON_SVP_MODEL_SWITCH_CASES         \
  CAMERA_NON_SVP_MODEL_CASES                      \
  default:                                        \
    CAMERA_NON_SVP_MODEL_DOES_NOT_EXIST_EXCEPTION \
    break;
#endif

#define CAMERA_NON_SVP_MODEL_DOES_NOT_EXIST_EXCEPTION \
  throw std::domain_error("Camera Non-SVP model does not exist");

// The "Curiously Recurring Template Pattern" (CRTP) is used here, so that we
// can reuse some shared functionality between all camera models -
// defined in the BaseCameraModel.
template <typename CameraNonSvpModel>
struct BaseCameraNonSvpModel {
  template <typename T>
  static inline void SomeTestFunction();
};

// double layer dome port camera model
//
// Parameter list is expected in the following order:
//
// Cx, Cy, Cz, int_radius, int_thick, na, ng, nw (Cx, Cy, Cz is the spherical
// center in the local camera coordinate system)
//
struct DoubleLayerSphericalRefractiveInterface
    : public BaseCameraNonSvpModel<DoubleLayerSphericalRefractiveInterface> {
  CAMERA_NON_SVP_MODEL_DEFINITIONS(0, "THICK_SPHERICAL_REFRACTION", 8)
};

// Check whether non-single-view-point camera with given name or identifier
// exists
bool ExistsCameraNonSvpModelWithName(const std::string& non_svp_model_name);
bool ExistsCameraNonSvpModelWithId(const int non_svp_model_id);

// Covnert camera non-single-view-point model to unique model identifier
//
// @param name      Unique name of non-SVP camera model
//
// @return          Unique identifier of non-SVP camera model
int CameraNonSvpModelNameToId(const std::string& non_svp_model_name);

// Convert camera non-single-view-point model unique identifier to name
//
// @param model_id  Unique identifier of non-SVP camera model
//
// @param           Unique name of non-SVP camera model
std::string CameraNonSvpModelIdToName(const int non_svp_model_id);

// Get human-readable information about the non-SVP parameter vector order
//
// @param model_id   Unique identifier of non-SVP camera model
std::string CameraNonSvpModelParamsInfo(const int non_svp_model_id);

// Get the total number of parameters of a non-SVP camera model
//
// @param       Unique identifier of non-SVP camera model
size_t CameraNonSvpModelNumParams(const int non_svp_model_id);

// Check whether parameters are valid, i.e. the parameter vector has
// the correct dimensions that match the specified non-SVP camera model.
//
// @param model_id      Unique identifier of non-SVP camera model.
// @param params        Array of camera parameters.
bool CameraNonSvpModelVerifyParams(const int non_svp_model_id,
                                   const std::vector<double>& params);

// Transform image coordinates to 3D ray in camera coordinate system using
// Non-SVP camera model.
//
// This is the inverse of `CameraNonSvpModelWorldToImage`.
//
// @param model_id              Unique identifier of camera model.
// @param non_svp_model_id      Unique identifier of non-SVP camera model
// @param camera_params         Array of camera parameters.
// @param non_svp_params        Array of non-SVP model parameters.
// @param x, y                  Image coordinates in pixels.
// @param ray_ori, ray_dir      Output ray in camera system as origin and unit
// direction.
inline void CameraNonSvpModelImageToWorld(
    const int model_id, const int non_svp_model_id,
    const std::vector<double>& camera_params,
    const std::vector<double>& non_svp_params, const double x, const double y,
    Eigen::Vector3d* ray_ori, Eigen::Vector3d* ray_dir);

// Transform world coordinates in camera coordinate system to image coordinates.
//
// This is the inverse of `CameraNonSvpModelImageToWorld`.
//
// @param model_id              Unique model_id of camera model as defined in
//                              `CAMERA_MODEL_NAME_TO_CODE`.
// @param non_svp_model_id      Unique identifier of non-SVP camera model
// @param camera_params         Array of camera parameters.
// @param non_svp_params        Array of non-SVP model parameters.
// @param world_point           Coordinates in camera system as (x, y, z).
// @param x, y                  Output image coordinates in pixels.
inline void CameraNonSvpModelWorldToImage(
    const int model_id, const int non_svp_model_id,
    const std::vector<double>& camera_params,
    const std::vector<double>& non_svp_params,
    const Eigen::Vector3d& world_point, double* x, double* y);

////////////////////////////////////////////////////////////////////////////////
// Implementation
////////////////////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////////////////////
// BaseCameraNonSvpModel
template <typename CameraNonSvpModel>
template <typename T>
void BaseCameraNonSvpModel<CameraNonSvpModel>::SomeTestFunction() {}

////////////////////////////////////////////////////////////////////////////////
// DoubleLayerSphericalRefractiveInterface
std::string
DoubleLayerSphericalRefractiveInterface::InitializeNonSvpModelParamsInfo() {
  return "Cx, Cy, Cz, int_radius, int_thick, na, ng, nw";
}

template <typename CameraModel, typename T>
void DoubleLayerSphericalRefractiveInterface::ImageToWorld(
    const T* non_svp_params, const T* camera_params, const T x, const T y,
    Eigen::Matrix<T, 3, 1>* ray_ori, Eigen::Matrix<T, 3, 1>* ray_dir) {
  CameraModel::ImageToWorld(camera_params, x, y, &(*ray_dir)(0),
                            &(*ray_dir)(1));
  (*ray_dir).normalize();
  const Eigen::Matrix<T, 3, 1> sphere_center(
      non_svp_params[0], non_svp_params[1], non_svp_params[2]);
  const T int_radius = non_svp_params[3];
  const T int_thick = non_svp_params[4];
  const T na = non_svp_params[5];
  const T ng = non_svp_params[6];
  const T nw = non_svp_params[7];

  T dmin, dmax;
  int num_intersects = RaySphereIntersection(*ray_ori, *ray_dir, sphere_center,
                                             int_radius, &dmin, &dmax);

  // no intersection with sphereical refraction interface
  if (num_intersects == 0) return;
  *ray_ori += dmax * *ray_dir;

  Eigen::Matrix<T, 3, 1> normal = sphere_center - *ray_ori;
  normal.normalize();

  ComputeRefraction(normal, na, ng, ray_dir);

  if (int_thick > std::numeric_limits<T>::epsilon()) {
    // if it is a thick spherical refraction layer
    num_intersects =
        RaySphereIntersection(*ray_ori, *ray_dir, sphere_center,
                              T(int_radius + int_thick), &dmin, &dmax);
    *ray_ori += dmax * *ray_dir;
    normal = sphere_center - *ray_ori;
    normal.normalize();
    ComputeRefraction(normal, ng, nw, ray_dir);
  }
  return;
}

template <typename CameraModel, typename T>
void DoubleLayerSphericalRefractiveInterface::WorldToImage(
    const T* non_svp_params, const T* camera_params,
    const Eigen::Matrix<T, 3, 1>& world_point, T* x, T* y) {
  std::cout
      << "Calling DoubleLayerSphericalRefractiveInterface::WorldToImage()\n"
      << " , current CameraModel: " << CameraModel::model_name << "\n";
}

////////////////////////////////////////////////////////////////////////////////

void CameraNonSvpModelImageToWorld(const int model_id,
                                   const int non_svp_model_id,
                                   const std::vector<double>& camera_params,
                                   const std::vector<double>& non_svp_params,
                                   const double x, const double y,
                                   Eigen::Vector3d* ray_ori,
                                   Eigen::Vector3d* ray_dir) {
  if (non_svp_model_id == 0) {
    // non-SVP case 0: DoubleLayerSphericalRefractiveInterface
    switch (model_id) {
#define CAMERA_MODEL_CASE(CameraModel)                                        \
  case CameraModel::kModelId:                                                 \
    DoubleLayerSphericalRefractiveInterface::ImageToWorld<CameraModel>(       \
        non_svp_params.data(), camera_params.data(), x, y, ray_ori, ray_dir); \
    break;

      CAMERA_MODEL_SWITCH_CASES

#undef CAMERA_MODEL_CASE
    }
  } else {
    CAMERA_NON_SVP_MODEL_DOES_NOT_EXIST_EXCEPTION
  }
}

void CameraNonSvpModelWorldToImage(const int model_id,
                                   const int non_svp_model_id,
                                   const std::vector<double>& camera_params,
                                   const std::vector<double>& non_svp_params,
                                   const Eigen::Vector3d& world_point,
                                   double* x, double* y) {
  if (non_svp_model_id == 0) {
    // non-SVP case 0: DoubleLayerSphericalRefractiveInterface
    switch (model_id) {
#define CAMERA_MODEL_CASE(CameraModel)                                   \
  case CameraModel::kModelId:                                            \
    DoubleLayerSphericalRefractiveInterface::WorldToImage<CameraModel>(  \
        non_svp_params.data(), camera_params.data(), world_point, x, y); \
    break;

      CAMERA_MODEL_SWITCH_CASES

#undef CAMERA_MODEL_CASE
    }
  } else {
    CAMERA_NON_SVP_MODEL_DOES_NOT_EXIST_EXCEPTION
  }
}

}  // namespace colmap

#endif