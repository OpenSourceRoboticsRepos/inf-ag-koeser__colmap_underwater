#include "hybrid_mapper.h"

#include "base/scene_clustering.h"
#include "optim/pose_graph_optimizer.h"
#include "util/misc.h"

namespace colmap {
namespace {

void AdjustGlobalBundle(const IncrementalMapperOptions& options,
                        IncrementalMapper* mapper) {
  BundleAdjustmentOptions custom_ba_options = options.GlobalBundleAdjustment();

  const size_t num_reg_images = mapper->GetReconstruction().NumRegImages();

  // Use stricter convergence criteria for first registered images.
  const size_t kMinNumRegImagesForFastBA = 10;
  if (num_reg_images < kMinNumRegImagesForFastBA) {
    custom_ba_options.solver_options.function_tolerance /= 10;
    custom_ba_options.solver_options.gradient_tolerance /= 10;
    custom_ba_options.solver_options.parameter_tolerance /= 10;
    custom_ba_options.solver_options.max_num_iterations *= 2;
    custom_ba_options.solver_options.max_linear_solver_iterations = 200;
  }

  if (options.ba_refine_intrin_after_num_images > 0 &&
      num_reg_images >
          static_cast<size_t>(options.ba_refine_intrin_after_num_images)) {
    custom_ba_options.refine_focal_length = true;
    custom_ba_options.refine_principal_point = true;
    custom_ba_options.refine_extra_params = true;
  }

  if (num_reg_images <
      static_cast<size_t>(options.ba_refine_camera_to_prior_after_num_images)) {
    custom_ba_options.refine_camera_to_prior = false;
  }

  PrintHeading1("Global bundle adjustment");
  mapper->AdjustGlobalBundle(options.Mapper(), custom_ba_options);
}

void IterativeGlobalRefinement(const IncrementalMapperOptions& options,
                               IncrementalMapper* mapper) {
  PrintHeading1("Retriangulation");
  CompleteAndMergeTracks(options, mapper);
  std::cout << "  => Retriangulated observations: "
            << mapper->Retriangulate(options.Triangulation()) << std::endl;

  for (int i = 0; i < options.ba_global_max_refinements; ++i) {
    const size_t num_observations =
        mapper->GetReconstruction().ComputeNumObservations();
    size_t num_changed_observations = 0;
    AdjustGlobalBundle(options, mapper);
    num_changed_observations += CompleteAndMergeTracks(options, mapper);
    num_changed_observations += FilterPoints(options, mapper);
    const double changed =
        num_observations == 0
            ? 0
            : static_cast<double>(num_changed_observations) / num_observations;
    std::cout << StringPrintf("  => Changed observations: %.6f", changed)
              << std::endl;
    if (changed < options.ba_global_max_refinement_change) {
      break;
    }
  }

  FilterImages(options, mapper);
}

}  // namespace

HybridMapper::Options HybridMapperController::Options::Mapper() const {
  HybridMapper::Options options;
  options.num_workers = num_workers;
  options.re_max_num_images = re_max_num_images;
  options.re_max_distance = re_max_distance;
  options.pgo_rel_pose_multi = pgo_rel_pose_multi;
  options.pgo_abs_pose_multi = pgo_abs_pose_multi;
  options.pgo_smooth_multi = pgo_smooth_multi;
  return options;
}

bool HybridMapperController::Options::Check() const {
  CHECK_OPTION_GE(num_workers, -1);
  CHECK_OPTION_GE(max_num_weak_area_revisit, 0);
  CHECK_OPTION_GT(re_max_num_images, 0);
  CHECK_OPTION_GT(re_max_distance, 0);
  CHECK_OPTION_GE(pgo_rel_pose_multi, 0);
  CHECK_OPTION_GE(pgo_abs_pose_multi, 0);
  CHECK_OPTION_GE(pgo_smooth_multi, 0);
  return true;
}

HybridMapperController::HybridMapperController(
    const Options& options, const SceneClustering::Options& clustering_options,
    const IncrementalMapperOptions& mapper_options,
    ReconstructionManager* reconstruction_manager)
    : options_(options),
      clustering_options_(clustering_options),
      mapper_options_(mapper_options),
      reconstruction_manager_(reconstruction_manager) {
  CHECK(options_.Check());
  CHECK(mapper_options_.Check());
}

void HybridMapperController::Run() {
  if (!LoadDatabase()) {
    return;
  }

  // Initialize a global reconstruction by the pose priors and triangulate a
  // coarse scene.
  PrintHeading1("Initialize global reconstruction");

  // Create a temporary global reconstruction and register all images as their
  // pose priors.
  Reconstruction global_recon;
  // Set T_camera_to_prior if pose prior is used in reconstruction.
  if (mapper_options_.use_pose_prior &&
      !mapper_options_.T_camera_to_prior.empty()) {
    const std::vector<double> params =
        CSVToVector<double>(mapper_options_.T_camera_to_prior);
    global_recon.QvecCameraToPrior() =
        Eigen::Vector4d(params[0], params[1], params[2], params[3])
            .normalized();
    global_recon.TvecCameraToPrior() =
        Eigen::Vector3d(params[4], params[5], params[6]);
  }
  HybridMapper hybrid_mapper(mapper_options_, &database_cache_,
                             options_.database_path, options_.image_path);
  hybrid_mapper.BeginReconstruction(&global_recon);

  //////////////////////////////////////////////////////////////////////////////
  // Cluster scene
  //////////////////////////////////////////////////////////////////////////////
  {
    Database database(options_.database_path);
    hybrid_mapper.PartitionScene(clustering_options_, database);
  }
  //////////////////////////////////////////////////////////////////////////////
  // Reconstruct clusters
  //////////////////////////////////////////////////////////////////////////////

  PrintHeading1("Reconstructing clusters");
  hybrid_mapper.ReconstructClusters(options_.Mapper());

  for (size_t i = 0; i < options_.max_num_weak_area_revisit; i++) {
    PrintHeading1("Reconstructing weak areas");
    hybrid_mapper.ReconstructWeakArea(options_.Mapper());
  }

  PrintHeading1("Global pose graph optimization");
  hybrid_mapper.GlobalPoseGraphOptim(options_.Mapper());

  PrintHeading1("Reconstruct inlier tracks");
  hybrid_mapper.ReconstructInlierTracks(options_.Mapper());

  PrintHeading1("Print view graph stats");
  hybrid_mapper.PrintViewGraphStats();

  //////////////////////////////////////////////////////////////////////////////
  // Bundle ad ustment
  //////////////////////////////////////////////////////////////////////////////

  // PrintHeading1("Final global bundle adjustment");

  // // This TearDown is necessary as it cleans up the image pair stats and so on.
  // global_recon.TearDown();

  // IncrementalMapper inc_mapper(&database_cache_);
  // inc_mapper.BeginReconstruction(&global_recon);

  // //FilterPoints(mapper_options_, &inc_mapper);

  // IterativeGlobalRefinement(mapper_options_, &inc_mapper);

  // if (mapper_options_.extract_colors) {
  //   PrintHeading1("Extracting color");
  //   global_recon.ExtractColorsForAllImages(options_.image_path);
  // }

  // hybrid_mapper.EndReconstruction();

  size_t reconstruction_idx = reconstruction_manager_->Add();
  reconstruction_manager_->Get(reconstruction_idx) = global_recon;

  // Debug, output the merged reconstruction.
  // auto& reconstruction_managers = hybrid_mapper.GetReconstructionManagers();
  // CHECK_EQ(reconstruction_managers.size(), 1);
  // *reconstruction_manager_ =
  // std::move(reconstruction_managers.begin()->second);

  // Debug, output all clustered reconstructions
  // auto& reconstruction_managers = hybrid_mapper.GetReconstructionManagers();
  // for (const auto& cluster_el : reconstruction_managers) {
  //   for (size_t i = 0; i < cluster_el.second.Size(); i++) {
  //     const Reconstruction& recon = cluster_el.second.Get(i);
  //     const size_t idx = reconstruction_manager_->Add();
  //     reconstruction_manager_->Get(idx) = recon;
  //   }
  // }
  std::cout << std::endl;
  GetTimer().PrintMinutes();
}

bool HybridMapperController::LoadDatabase() {
  PrintHeading1("Loading database");

  std::unordered_set<std::string> image_names;
  Database database(options_.database_path);
  Timer timer;
  timer.Start();
  database_cache_.Load(database, mapper_options_.min_num_matches,
                       mapper_options_.ignore_watermarks, image_names);
  std::cout << std::endl;
  timer.PrintMinutes();

  std::cout << std::endl;

  if (database_cache_.NumImages() == 0) {
    std::cout << "WARNING: No images with matches found in the database."
              << std::endl
              << std::endl;
    return false;
  }

  return true;
}

}  // namespace colmap