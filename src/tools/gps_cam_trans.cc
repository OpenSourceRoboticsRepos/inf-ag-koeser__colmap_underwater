
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include "base/database_cache.h"
#include "base/reconstruction.h"
#include "controllers/incremental_mapper.h"
#include "util/misc.h"
#include "util/option_manager.h"

using namespace colmap;

typedef std::function<int(int, char**)> command_func_t;

int GPSCamTrans(int argc, char** argv);

bool EstimateSimilarityTransformToPoseCenterPriors(
    const DatabaseCache* database_cache, const Reconstruction* reconstruction,
    SimilarityTransform3* tform);

int main(int argc, char** argv) {
  GPSCamTrans(argc, argv);
  return 0;
}

int GPSCamTrans(int argc, char** argv) {
  std::string input_path;
  std::string output_path;

  OptionManager options;
  options.AddDatabaseOptions();
  options.AddRequiredOption("input_path", &input_path);
  options.AddRequiredOption("output_path", &output_path);
  options.Parse(argc, argv);

  PrintHeading1("Loading reconstruction");
  Reconstruction reconstruction;
  reconstruction.Read(input_path);

  PrintHeading1("Loading database");

  Database database(*options.database_path);

  std::unordered_set<std::string> image_names;
  const size_t min_num_matches =
      static_cast<size_t>(options.mapper->min_num_matches);

  DatabaseCache database_cache;
  database_cache.Load(database, min_num_matches,
                      options.mapper->ignore_watermarks, image_names);
  
  SimilarityTransform3 tform;
  if(reconstruction.NumRegImages() < 5){
    std::cerr << "ERROR: no enough images for similarity transformation" << std::endl;
    return false;
  }
  EstimateSimilarityTransformToPoseCenterPriors(&database_cache, &reconstruction, &tform);

  std::cout << "Estimated Sim(3): " << std::endl;

  std::cout << "Rotation:" << tform.Rotation() << std::endl;
  std::cout << "translation:" << tform.Translation() << std::endl;
  std::cout << "Scale:" << tform.Scale() << std::endl;

  PrintHeading1("Sim3 Transform");
  
  reconstruction.Transform(tform);

  
  reconstruction.WriteText(output_path);
  return 0;
}

bool EstimateSimilarityTransformToPoseCenterPriors(
    const DatabaseCache* database_cache, const Reconstruction* reconstruction,
    SimilarityTransform3* tform) {
  // Collect current registered camera centers
  std::vector<Eigen::Vector3d> camera_centers;
  std::vector<Eigen::Vector3d> pose_center_priors;
  const std::vector<image_t> reg_image_ids = reconstruction->RegImageIds();

  for (const image_t& image_id : reg_image_ids) {
    const Image& image = reconstruction->Image(image_id);
    const Image& image_database = database_cache->Image(image_id);
    if (!image_database.HasTvecPrior()) continue;
    Eigen::Vector3d camera_center = image.ProjectionCenter();
    const Eigen::Vector3d& pose_center_prior = image_database.TvecPrior();
    camera_centers.push_back(camera_center);
    pose_center_priors.push_back(pose_center_prior);
  }

  const int min_num_inliers = 3;
  if (pose_center_priors.size() < min_num_inliers) return false;

  // Robustly estimate transformation using RANSAC.
  RANSACOptions ransac_options;
  ransac_options.max_error = 10;
  LORANSAC<SimilarityTransformEstimator<3>, SimilarityTransformEstimator<3>>
      loransac(ransac_options);

  const auto report = loransac.Estimate(camera_centers, pose_center_priors);

  if (report.support.num_inliers < min_num_inliers) {
    bool res = tform->Estimate(camera_centers, pose_center_priors);
    return res;
  } else {
    *tform = SimilarityTransform3(report.model);
    return true;
  }
}