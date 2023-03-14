#include "util/pose_prior_utils.h"

#include "util/misc.h"

#ifdef GDAL_ENABLED
#include "util/geo_conversion.cc"
#endif

namespace colmap {

PosePrior::PosePrior(const bool normalize_tvec_priors)
    : normalize_tvec_priors_(normalize_tvec_priors),
      global_tvec_prior_offset_(-999999.9, -999999.9, -999999.9) {}

bool PosePrior::Read(const std::string& path, Eigen::Vector4d* qvec_prior,
                     Eigen::Vector3d* tvec_prior) {
  if (!ExistsFile(path)) {
    return false;
  }

  std::ifstream file(path);
  std::string csv_header, csv;
  std::getline(file, csv_header);

  auto csv_header_values = CSVToVector<std::string>(csv_header);

  auto iter_long =
      std::distance(csv_header_values.begin(),
                    std::find(csv_header_values.begin(),
                              csv_header_values.end(), "longitude"));
  auto iter_lat = std::distance(csv_header_values.begin(),
                                std::find(csv_header_values.begin(),
                                          csv_header_values.end(), "latitude"));
  auto iter_depth = std::distance(
      csv_header_values.begin(),
      std::find(csv_header_values.begin(), csv_header_values.end(), "depth"));
  auto iter_yaw = std::distance(
      csv_header_values.begin(),
      std::find(csv_header_values.begin(), csv_header_values.end(), "yaw"));
  auto iter_pitch = std::distance(
      csv_header_values.begin(),
      std::find(csv_header_values.begin(), csv_header_values.end(), "pitch"));
  auto iter_roll = std::distance(
      csv_header_values.begin(),
      std::find(csv_header_values.begin(), csv_header_values.end(), "roll"));
  //   auto iter_long =
  //       std::distance(csv_header_values.begin(),
  //                     std::find(csv_header_values.begin(),
  //                               csv_header_values.end(), "Longitude [deg]"));
  //   auto iter_lat =
  //       std::distance(csv_header_values.begin(),
  //                     std::find(csv_header_values.begin(),
  //                               csv_header_values.end(), "Latitude [deg]"));
  //   auto iter_depth =
  //       std::distance(csv_header_values.begin(),
  //                     std::find(csv_header_values.begin(),
  //                               csv_header_values.end(), "Depth [m]"));
  //   auto iter_yaw =
  //       std::distance(csv_header_values.begin(),
  //                     std::find(csv_header_values.begin(),
  //                               csv_header_values.end(), "Yaw [rad]"));
  //   auto iter_pitch =
  //       std::distance(csv_header_values.begin(),
  //                     std::find(csv_header_values.begin(),
  //                               csv_header_values.end(), "Pitch [rad]"));
  //   auto iter_roll =
  //       std::distance(csv_header_values.begin(),
  //                     std::find(csv_header_values.begin(),
  //                               csv_header_values.end(), "Roll [rad]"));

  std::getline(file, csv);

  auto csv_values = CSVToVector<std::string>(csv);

  double latitude = std::stold(csv_values.at(iter_lat).c_str());
  double longitude = std::stold(csv_values.at(iter_long).c_str());
  double depth = std::stold(csv_values.at(iter_depth).c_str());
  double yaw = std::stold(csv_values.at(iter_yaw).c_str());
  double pitch = std::stold(csv_values.at(iter_pitch).c_str());
  double roll = std::stold(csv_values.at(iter_roll).c_str());

  // Tvec prior to world.
  Eigen::Vector3d tvec_p2w;

#ifdef GDAL_ENABLED

  // Converting Lat,Long to UTM coordinate system.
  // image->TvecPrior(0) = UTM_northing (utm.y)
  // image->TvecPrior(1) = UTM_easting (utm.x)
  // image->TvecPrior(2) = depth or (AVERAGE_WATER_DEPTH - altitude)
  GeoConversion geo_conversion;  // todo set zone
  int utm_zone = geo_conversion.ComputeUTMZone(longitude);
  geo_conversion.SetUTMZone(utm_zone);
  auto position_utm = geo_conversion.WGS84ToUTM(longitude, latitude, depth);

  tvec_p2w[0] = position_utm.y();
  tvec_p2w[1] = position_utm.x();
  tvec_p2w[2] = position_utm.z();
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
  // yaw: rotation around z-axis
  // pitch: rotation around y-axis
  // roll: rotation around x-axis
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