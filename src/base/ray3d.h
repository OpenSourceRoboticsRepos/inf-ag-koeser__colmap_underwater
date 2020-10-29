// OMV

#ifndef COLMAP_SRC_BASE_RAY3D_H_
#define COLMAP_SRC_BASE_RAY3D_H_

#include <Eigen/Dense>

namespace colmap {

// 3D ray class to represent the viewing ray from the image pixel
class Ray3D{
 public:

  Ray3D();
  Ray3D(const Eigen::Vector3d & ori , const Eigen::Vector3d & dir):
      ori_(ori) , dir_(dir){
  }

  // Ray origion
  inline const Eigen::Vector3d& ORI() const;
  inline Eigen::Vector3d& ORI();
  inline double X() const;
  inline double Y() const;
  inline double Z() const;
  inline void SetOri(const Eigen::Vector3d& ori);

  // Ray direction
  inline const Eigen::Vector3d& DIR() const;
  inline Eigen::Vector3d& DIR();
  inline double VX() const;
  inline double VY() const;
  inline double VZ() const;
  inline void SetDir(const Eigen::Vector3d& dir);

 private:
  // The 3D position of the ray origion
  Eigen::Vector3d ori_;
  
  // The 3D direction vector of the ray
  Eigen::Vector3d dir_;
};

////////////////////////////////////////////////////////////////////////////////
// Implementation
////////////////////////////////////////////////////////////////////////////////

const Eigen::Vector3d& Ray3D::ORI() const { return ori_; }

const Eigen::Vector3d& Ray3D::DIR() const { return dir_; }

Eigen::Vector3d& Ray3D::ORI() { return ori_; }

Eigen::Vector3d& Ray3D::DIR() { return dir_; }

double Ray3D::X() const { return ori_.x(); }

double Ray3D::Y() const { return ori_.y(); }

double Ray3D::Z() const { return ori_.z(); }

double Ray3D::VX() const { return dir_.x(); }

double Ray3D::VY() const { return dir_.y(); }

double Ray3D::VZ() const { return dir_.z(); }

void Ray3D::SetOri(const Eigen::Vector3d& ori) { ori_ = ori; }

void Ray3D::SetDir(const Eigen::Vector3d& dir) { dir_ = dir; }


} // namespace colmap

#endif  // COLMAP_SRC_BASE_RAY3D_H_
