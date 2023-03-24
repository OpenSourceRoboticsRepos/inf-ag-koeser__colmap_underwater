#include "util/pose_prior_utils.h"

#include "base/gps.h"
#include "util/misc.h"

#ifdef GDAL_ENABLED
#include "util/geo_conversion.cc"
#endif

namespace colmap {

PosePrior::PosePrior(const bool normalize_tvec_priors)
    : normalize_tvec_priors_(normalize_tvec_priors),
      global_tvec_prior_offset_(-999999.9, -999999.9, -999999.9) {}

bool PosePrior::Read(const std::string& path, Eigen::Vector4d* qvec_prior,
                     Eigen::Vector3d* tvec_prior,
                     Eigen::Matrix4d* cov_qvec_prior,
                     Eigen::Matrix3d* cov_tvec_prior) {
  if (!ExistsFile(path)) {
    return false;
  }

  std::ifstream file(path);
  std::string csv_header, csv;
  std::getline(file, csv_header);

  auto csv_header_values = CSVToVector<std::string>(csv_header);

  // auto iter_long =
  //     std::distance(csv_header_values.begin(),
  //                   std::find(csv_header_values.begin(),
  //                             csv_header_values.end(), "longitude"));
  // auto iter_lat = std::distance(csv_header_values.begin(),
  //                               std::find(csv_header_values.begin(),
  //                                         csv_header_values.end(),
  //                                         "latitude"));
  // auto iter_depth = std::distance(
  //     csv_header_values.begin(),
  //     std::find(csv_header_values.begin(), csv_header_values.end(),
  //     "depth"));
  // auto iter_yaw = std::distance(
  //     csv_header_values.begin(),
  //     std::find(csv_header_values.begin(), csv_header_values.end(), "yaw"));
  // auto iter_pitch = std::distance(
  //     csv_header_values.begin(),
  //     std::find(csv_header_values.begin(), csv_header_values.end(),
  //     "pitch"));
  // auto iter_roll = std::distance(
  //     csv_header_values.begin(),
  //     std::find(csv_header_values.begin(), csv_header_values.end(), "roll"));
  auto iter_lon =
      std::distance(csv_header_values.begin(),
                    std::find(csv_header_values.begin(),
                              csv_header_values.end(), "Longitude [deg]"));
  auto iter_lat =
      std::distance(csv_header_values.begin(),
                    std::find(csv_header_values.begin(),
                              csv_header_values.end(), "Latitude [deg]"));
  // In the AUV-mapping scenario, we extract depth instead of altitude since the
  // altitude is a relative measure of distance from the vehicle body to the
  // object's surface.
  auto iter_depth =
      std::distance(csv_header_values.begin(),
                    std::find(csv_header_values.begin(),
                              csv_header_values.end(), "Depth [m]"));
  auto iter_yaw =
      std::distance(csv_header_values.begin(),
                    std::find(csv_header_values.begin(),
                              csv_header_values.end(), "Yaw [rad]"));
  auto iter_pitch =
      std::distance(csv_header_values.begin(),
                    std::find(csv_header_values.begin(),
                              csv_header_values.end(), "Pitch [rad]"));
  auto iter_roll =
      std::distance(csv_header_values.begin(),
                    std::find(csv_header_values.begin(),
                              csv_header_values.end(), "Roll [rad]"));

  // Particularly, GEOMAR's robots measure position covariance in NED coordinate system.
  auto iter_north_std =
      std::distance(csv_header_values.begin(),
                    std::find(csv_header_values.begin(),
                              csv_header_values.end(), "North SD [m]"));
  auto iter_east_std =
      std::distance(csv_header_values.begin(),
                    std::find(csv_header_values.begin(),
                              csv_header_values.end(), "East SD [m]"));
  auto iter_depth_std =
      std::distance(csv_header_values.begin(),
                    std::find(csv_header_values.begin(),
                              csv_header_values.end(), "Depth SD [m]"));

  auto iter_yaw_std =
      std::distance(csv_header_values.begin(),
                    std::find(csv_header_values.begin(),
                              csv_header_values.end(), "Yaw SD [rad]"));
  auto iter_pitch_std =
      std::distance(csv_header_values.begin(),
                    std::find(csv_header_values.begin(),
                              csv_header_values.end(), "Pitch SD [rad]"));
  auto iter_roll_std =
      std::distance(csv_header_values.begin(),
                    std::find(csv_header_values.begin(),
                              csv_header_values.end(), "Roll SD [rad]"));
  std::getline(file, csv);

  auto csv_values = CSVToVector<std::string>(csv);

  bool read_cov = true;
  if (iter_north_std == iter_east_std || iter_north_std == iter_depth_std ||
      iter_north_std == iter_yaw_std || iter_north_std == iter_roll_std ||
      iter_north_std == iter_pitch_std) {
    read_cov = false;
  }

  double lat = std::stold(csv_values.at(iter_lat).c_str());
  double lon = std::stold(csv_values.at(iter_lon).c_str());
  double depth = std::stold(csv_values.at(iter_depth).c_str());
  double yaw = std::stold(csv_values.at(iter_yaw).c_str());
  double pitch = std::stold(csv_values.at(iter_pitch).c_str());
  double roll = std::stold(csv_values.at(iter_roll).c_str());

  cov_qvec_prior->setZero();
  cov_tvec_prior->setZero();

  if (read_cov) {
    double n_std = std::stold(csv_values.at(iter_north_std).c_str());
    double e_std = std::stold(csv_values.at(iter_east_std).c_str());
    double d_std = std::stold(csv_values.at(iter_depth_std).c_str());
    double yaw_std = std::stold(csv_values.at(iter_yaw_std).c_str());
    double pitch_std = std::stold(csv_values.at(iter_pitch_std).c_str());
    double roll_std = std::stold(csv_values.at(iter_roll_std).c_str());

    cov_tvec_prior->setIdentity();
    (*cov_tvec_prior)(0, 0) = std::pow(n_std, 2);
    (*cov_tvec_prior)(1, 1) = std::pow(e_std, 2);
    (*cov_tvec_prior)(2, 2) = std::pow(d_std, 2);

    cov_qvec_prior->setIdentity();
  }

  // Tvec prior to world.
  Eigen::Vector3d tvec_p2w;

#ifdef GDAL_ENABLED

  // Converting Lat,Long to UTM coordinate system.
  // image->TvecPrior(0) = UTM_northing (utm.y)
  // image->TvecPrior(1) = UTM_easting (utm.x)
  // image->TvecPrior(2) = depth or (AVERAGE_WATER_DEPTH - altitude)
  // GeoConversion geo_conversion;  // todo set zone
  // int utm_zone = geo_conversion.ComputeUTMZone(longitude);
  // geo_conversion.SetUTMZone(utm_zone);
  // auto position_utm = geo_conversion.WGS84ToUTM(longitude, latitude, depth);

  // tvec_p2w[0] = position_utm.y();
  // tvec_p2w[1] = position_utm.x();
  // tvec_p2w[2] = position_utm.z();

  GPSTransform gps_transform;

  std::vector<Eigen::Vector3d> ells(1);
  ells[0](0) = lat;
  ells[0](1) = lon;
  ells[0](2) = depth;

  const auto xyzs = gps_transform.EllToXYZ(ells);
  tvec_p2w[0] = xyzs[0](0);
  tvec_p2w[1] = xyzs[0](1);
  tvec_p2w[2] = xyzs[0](2);
#else
  tvec_p2w[0] = latitude;
  tvec_p2w[1] = longitude;
  tvec_p2w[2] = depth;
#endif

  if (normalize_tvec_priors_) {
    if (global_tvec_prior_offset_[0] == -999999.9 &&
        global_tvec_prior_offset_[1] == -999999.9 &&
        global_tvec_prior_offset_[2] == -999999.9) {
      global_tvec_prior_offset_ = tvec_p2w;
    }
    tvec_p2w -= global_tvec_prior_offset_;
  }

  // Read yaw, pitch, roll and compute rotation out of it:
  // yaw: rotation around Z-axis
  // pitch: rotation around Y-axis
  // roll: rotation around X-axis
  // Rotation matrix is computed as: R = Rz * Ry * Rx ("ZYX" order)
  // Note: This rotation matrix rotates a point in the prior coordinate
  // system to the world coordinate system

  const Eigen::Matrix3d R_p2w = EulerAnglesToRotationMatrix(roll, pitch, yaw);

  const Eigen::Vector4d qvec_p2w = RotationMatrixToQuaternion(R_p2w);
  InvertPose(qvec_p2w, tvec_p2w, qvec_prior, tvec_prior);

  file.close();
  return true;
}
}  // namespace colmap