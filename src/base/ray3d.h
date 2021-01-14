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

#ifndef COLMAP_SRC_BASE_RAY3D_H_
#define COLMAP_SRC_BASE_RAY3D_H_

#include <Eigen/Core>

#include "util/alignment.h"

namespace colmap {

// 3D ray class to represent the ray in 3D space
class Ray3D{
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Ray3D();
  Ray3D(const Eigen::Vector3d & ori , const Eigen::Vector3d & dir);

  // Ray origion
  inline const Eigen::Vector3d& Ori() const;
  inline Eigen::Vector3d& Ori();
  inline double OriX() const;
  inline double OriY() const;
  inline double OriZ() const;
  inline void SetOri(const Eigen::Vector3d& ori);

  // Ray direction
  inline const Eigen::Vector3d& Dir() const;
  inline Eigen::Vector3d& Dir();
  inline double DirX() const;
  inline double DirY() const;
  inline double DirZ() const;
  inline void SetDir(const Eigen::Vector3d& dir);

 private:
  // The 3D position of the ray origion
  Eigen::Vector3d ori_;
  
  // The 3D direction vector of the ray, the direction vector has a unit length
  Eigen::Vector3d dir_;
};

////////////////////////////////////////////////////////////////////////////////
// Implementation
////////////////////////////////////////////////////////////////////////////////

const Eigen::Vector3d& Ray3D::Ori() const { return ori_; }

const Eigen::Vector3d& Ray3D::Dir() const { return dir_; }

Eigen::Vector3d& Ray3D::Ori() { return ori_; }

Eigen::Vector3d& Ray3D::Dir() { return dir_; }

double Ray3D::OriX() const { return ori_.x(); }

double Ray3D::OriY() const { return ori_.y(); }

double Ray3D::OriZ() const { return ori_.z(); }

double Ray3D::DirX() const { return dir_.x(); }

double Ray3D::DirY() const { return dir_.y(); }

double Ray3D::DirZ() const { return dir_.z(); }

void Ray3D::SetOri(const Eigen::Vector3d& ori) { ori_ = ori; }

void Ray3D::SetDir(const Eigen::Vector3d& dir) { dir_ = dir.normalized(); }


} // namespace colmap

EIGEN_DEFINE_STL_VECTOR_SPECIALIZATION_CUSTOM(colmap::Ray3D)

#endif  // COLMAP_SRC_BASE_RAY3D_H_
