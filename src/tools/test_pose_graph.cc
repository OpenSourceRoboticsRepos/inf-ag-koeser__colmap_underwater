#include "base/reconstruction.h"
#include "controllers/incremental_mapper.h"
#include "sfm/incremental_mapper.h"
#include "util/misc.h"
#include "util/option_manager.h"

using namespace colmap;

int main(int argc, char* argv[]) {
  colmap::PrintHeading1("Testing Pose Graph");

  std::string output_path;

  OptionManager options;
  options.AddDatabaseOptions();
  options.AddRequiredOption("output_path", &output_path);
  options.Parse(argc, argv);

  PrintHeading2("Loading database");

  Database database(*options.database_path);

  std::unordered_set<std::string> image_names;
  const size_t min_num_matches =
      static_cast<size_t>(options.mapper->min_num_matches);

  DatabaseCache database_cache;
  database_cache.Load(database, min_num_matches,
                      options.mapper->ignore_watermarks, image_names);

  IncrementalMapper mapper(&database_cache);

  // Start a new reconstruction.
  Reconstruction reconstruction;
  mapper.BeginReconstruction(&reconstruction);

  // hard code set the camera-to-prior transformation
  reconstruction.SetApplyTransformCameraToPrior(true);
  reconstruction.SetQvecCameraToPrior(
      Eigen::Vector4d(0.722767, 0.00166579, -0.0164141, 0.690895));
  reconstruction.SetTvecCameraToPrior(
      Eigen::Vector3d(0.1147, -0.0719943, 1.19599));

  IncrementalMapper::Options mapper_options;
  mapper_options.init_min_tri_angle = 0.0;
  mapper_options.init_max_forward_motion = 1.0;

  // Set all images in reconstruction as registered
  PrintHeading2("Initializing pose graph");
  for (const auto& image_iter : reconstruction.Images()) {
    Image& image = reconstruction.Image(image_iter.first);
    image.SetRegistered(true);
  }

  PrintHeading2("Preparing optimization");
  PoseGraphOptimizationOptions pgo_options =
      options.mapper->GlobalPoseGraphOptimization();

  pgo_options.solver_options.function_tolerance /= 10;
  pgo_options.solver_options.gradient_tolerance /= 10;
  pgo_options.solver_options.parameter_tolerance /= 10;
  pgo_options.solver_options.max_num_iterations = 500;
  pgo_options.solver_options.max_linear_solver_iterations = 200;

  pgo_options.use_smooth_motion_constraint = true;
  pgo_options.use_two_view_geometry = false;
  reconstruction.SetOptimizeTransformCameraToPrior(false);

  // Run pose graph
  mapper.EstimateInitialGlobalPoseGraph(mapper_options, pgo_options);

  // Run second time with two-view geometry.
  pgo_options.use_two_view_geometry = true;
  //mapper.EstimateInitialGlobalPoseGraph(mapper_options, pgo_options);

  if (reconstruction.ApplyTransformCameraToPrior() &&
      reconstruction.OptimizeTransformCameraToPrior()) {
    std::cout << "Optimized camera-to-prior transformation: \n"
              << "Qvec: " << reconstruction.QvecCameraToPrior().transpose()
              << " , Tvec: " << reconstruction.TvecCameraToPrior().transpose()
              << std::endl;
  }
  // Output
  reconstruction.WriteText(output_path);

  return 0;
}