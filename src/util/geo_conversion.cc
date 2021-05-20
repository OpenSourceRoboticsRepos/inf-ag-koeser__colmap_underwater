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

#include "util/geo_conversion.h"

namespace colmap {

GeoConversion::GeoConversion(int utm_zone = -1, bool is_north = true) {
  OGRErr ogrerror = WGS84_.SetWellKnownGeogCS("WGS84");
  CHECK(ogrerror == OGRERR_NONE);

  // earth center = (0,0,0)
  ogrerror = Cartesian_.SetFromUserInput("EPSG:4978");
  if (ogrerror != OGRERR_NONE) {
    std::cerr << "ERROR: cartesian code not recognized by gdal, error code is "
              << ogrerror << std::endl;
  }

  CHECK(ogrerror == OGRERR_NONE);
  ogrerror = UTM_.SetWellKnownGeogCS("WGS84");
  CHECK(ogrerror == OGRERR_NONE);

  // set up gdal transformations and cache them
  pGPS_to_Cartesian_ = OGRCreateCoordinateTransformation(&WGS84_, &Cartesian_);
  CHECK(pGPS_to_Cartesian_ != nullptr);
  pCartesian_to_GPS_ = OGRCreateCoordinateTransformation(&Cartesian_, &WGS84_);
  CHECK(pCartesian_to_GPS_ != nullptr);

  // set up gdal utm transforms, if utm zone was specified
  pUTM_to_GPS_ = nullptr;
  pGPS_to_UTM_ = nullptr;
  // cache transformation for this utm zone
  SetUTMZone(utm_zone, is_north);
}

GeoConversion::~GeoConversion() {
  if (pUTM_to_GPS_ != nullptr) delete pUTM_to_GPS_;
  if (pGPS_to_UTM_ != nullptr) delete pGPS_to_UTM_;
  delete pGPS_to_Cartesian_;
  delete pCartesian_to_GPS_;
}

void GeoConversion::SetUTMZone(int zone, bool is_north = true) {
  // OMVASSERT(zone <= 60);
  utm_zone_ = zone;
  is_north_ = is_north;
  ComputeUTMTransformations();
}

double GeoConversion::ApproximateGeodesicDistanceOnSphere(
    const double& latitude1, const double& longitude1, const double& latitude2,
    const double& longitude2) const {
  // compute direction vectors of points on ellpsoid
  Eigen::Vector3d p1 = WGS84ToCartesian(latitude1, longitude1, 0);
  Eigen::Vector3d p2 = WGS84ToCartesian(latitude2, longitude2, 0);
  p1.normalize();
  p2.normalize();
  // compute angle through scalar product of normalized direction vectors
  double angle = acos(p1.dot(p2));
  // full circumference is 2*pi*r, but we only have "angle" instead of 2pi
  // average earth radius 6371 km is used, result is in m
  return angle * AVERAGE_EARTH_RADIUS_M;
}

Eigen::Vector3d GeoConversion::WGS84ToCartesian(
    const double& latitude_degree, const double& longitude_degree,
    const double& height = 0.0) const {
  // gdal wants degrees, but swapped order !
  Eigen::Vector3d wgs84(longitude_degree, latitude_degree, height);

  if (!pGPS_to_Cartesian_->Transform(1, &(wgs84[0]), &(wgs84[1]),
                                     &(wgs84[2]))) {
    std::cerr << "ERROR: coordinate transform failed" << std::endl;
    wgs84 = Eigen::Vector3d::Zero();
  }
  return wgs84;
}

Eigen::Vector3d GeoConversion::CartesianToWGS84(
    const Eigen::Vector3d& euc) const {
  Eigen::Vector3d wgs84(euc);

  if (!pCartesian_to_GPS_->Transform(1, &(wgs84[0]), &(wgs84[1]),
                                     &(wgs84[2]))) {
    std::cerr << "ERROR: coordinate transform failed" << std::endl;
    wgs84 = Eigen::Vector3d::Zero();
  }
  // gdal returns degrees, but swapped order !
  double swapbuffer = wgs84[0];
  wgs84[0] = wgs84[1];
  wgs84[1] = swapbuffer;

  return wgs84;
}

int GeoConversion::GetCartesianNorthAndGravityVectors(
    const double& latitude_degree, const double& longitude_degree,
    Eigen::Vector3d& north, Eigen::Vector3d& gravity) const {
  int returnvalue = 0;
  gravity = WGS84ToCartesian(latitude_degree, longitude_degree);
  Eigen::Vector3d northpole(WGS84ToCartesian(90.0, 0.0));
  Eigen::Vector3d northvector(northpole - gravity);
  gravity.normalize();
  // remove components in direction of gravity from northvector
  if (latitude_degree < 0.0) {
    // southern hemisphere
    gravity *= -1.0;
    // north = northvector - gravity. .OuterProduct(gravity) * northvector;
  } else {
    // northern hemisphere
    // north = northvector - gravity.OuterProduct(gravity) * northvector;
    gravity *= -1.0;
  }

  if (north.norm() < 1e-5) {
    returnvalue = 1;  // we are at the north pole !
    north = Eigen::Vector3d(1.0, 0.0, 0.0);
  }
  north.normalize();
  // make sure north is orthogonal to gravity !
  CHECK(fabs(north.dot(gravity)) < 1e-5);

  return returnvalue;
}

}  // namespace colmap