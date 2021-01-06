// OMV

#include "base/ray3d.h"

namespace colmap {

Ray3D::Ray3D() : ori_(0.0, 0.0, 0.0), dir_(0.0, 0.0, 1.0) {}

Ray3D::Ray3D(const Eigen::Vector3d & ori , const Eigen::Vector3d & dir):
    ori_(ori) , dir_(dir){
        dir_.normalize();
}


}
