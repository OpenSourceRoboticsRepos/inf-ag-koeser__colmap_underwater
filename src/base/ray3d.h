// OMV

#ifndef COLMAP_SRC_BASE_RAY3D_H_
#define COLMAP_SRC_BASE_RAY3D_H_

#include <Eigen/Dense>

#include "util/alignment.h"

namespace colmap {

// 3D ray class to represent the viewing ray from the image pixel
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
