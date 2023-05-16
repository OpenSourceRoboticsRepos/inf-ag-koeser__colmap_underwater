#include "hybrid_mapper.h"

#include "base/scene_clustering.h"
#include "optim/pose_graph_optimizer.h"
#include "util/misc.h"

namespace colmap {
namespace {
void InitializeReconstruction(const IncrementalMapperOptions& mapper_options,
                              DatabaseCache* database_cache,
                              Reconstruction* reconstruction) {
  // Set T_camera_to_prior if pose prior is used in reconstruction.
  if (mapper_options.use_pose_prior &&
      !mapper_options.T_camera_to_prior.empty()) {
    const std::vector<double> params =
        CSVToVector<double>(mapper_options.T_camera_to_prior);
    reconstruction->QvecCameraToPrior() =
        Eigen::Vector4d(params[0], params[1], params[2], params[3])
            .normalized();
    reconstruction->TvecCameraToPrior() =
        Eigen::Vector3d(params[4], params[5], params[6]);
  }
  for (const auto& image_el : database_cache->Images()) {
    reconstruction->AddImage(image_el.second);
    Image& image = reconstruction->Image(image_el.first);
    Eigen::Vector4d qvec_p2c, qvec_w2c;
    Eigen::Vector3d tvec_p2c, tvec_w2c;
    InvertPose(reconstruction->QvecCameraToPrior(),
               reconstruction->TvecCameraToPrior(), &qvec_p2c, &tvec_p2c);
    ConcatenatePoses(image.QvecPrior(), image.TvecPrior(), qvec_p2c, tvec_p2c,
                     &qvec_w2c, &tvec_w2c);
    image.SetQvec(qvec_w2c);
    image.SetTvec(tvec_w2c);

    reconstruction->RegisterImage(image_el.first);
  }
}

std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>
ComputeEqualPartsBounds(const Reconstruction& reconstruction,
                        const Eigen::Vector3i& split) {
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> bounds;
  const auto bbox = reconstruction.ComputeBoundingBox();
  const Eigen::Vector3d extent = bbox.second - bbox.first;
  const Eigen::Vector3d offset(extent(0) / split(0), extent(1) / split(1),
                               extent(2) / split(2));

  for (int k = 0; k < split(2); ++k) {
    for (int j = 0; j < split(1); ++j) {
      for (int i = 0; i < split(0); ++i) {
        Eigen::Vector3d min_bound(bbox.first(0) + i * offset(0),
                                  bbox.first(1) + j * offset(1),
                                  bbox.first(2) + k * offset(2));
        bounds.emplace_back(min_bound, min_bound + offset);
      }
    }
  }

  return bounds;
}

// Parition reconstruction into sub-models based on the current reconstruction
// code adapted from model.cc.
void PartitionReconstruction(Reconstruction* reconstruction) {
  const std::string output_path =
      "/data1/mshe/MyFile/GEOMAR/projects/omv_src/colmap-project/dataset/"
      "new_auv_sets/Luise_258/reconstruction_subset/result/new_method/sparse/"
      "partitions/";
  std::vector<Reconstruction> tile_recons;
  std::string split_params = "1, 2, 1";
  int min_reg_images = 10;
  int min_num_points = 100;
  double overlap_ratio = 0.0;
  double min_area_ratio = 0.0;

  auto parts = CSVToVector<int>(split_params);
  Eigen::Vector3i split(1, 1, 1);
  for (size_t i = 0; i < parts.size(); ++i) {
    split(i) = parts[i];
    if (split(i) < 1) {
      std::cerr << "ERROR: Cannot split in less than 1 parts for dim " << i
                << std::endl;
      return;
    }
  }
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> exact_bounds;
  exact_bounds = ComputeEqualPartsBounds(*reconstruction, split);

  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> bounds;
  for (const auto& bbox : exact_bounds) {
    const Eigen::Vector3d padding =
        (overlap_ratio * (bbox.second - bbox.first));
    bounds.emplace_back(bbox.first - padding, bbox.second + padding);
  }
  const size_t num_parts = bounds.size();
  std::cout << StringPrintf(" => Splitting to %d parts", num_parts)
            << std::endl;

  auto SplitReconstruction = [&](const int idx) {
    Reconstruction tile_recon = reconstruction->Crop(bounds[idx]);
    // calculate area covered by model as proportion of box area
    auto bbox_extent = bounds[idx].second - bounds[idx].first;
    auto model_bbox = tile_recon.ComputeBoundingBox();
    auto model_extent = model_bbox.second - model_bbox.first;
    double area_ratio =
        (model_extent(0) * model_extent(1)) / (bbox_extent(0) * bbox_extent(1));
    int tile_num_points = tile_recon.NumPoints3D();

    std::string name = std::to_string(idx);
    const bool include_tile =
        area_ratio >= min_area_ratio &&       //
        tile_num_points >= min_num_points &&  //
        tile_recon.NumRegImages() >= static_cast<size_t>(min_reg_images);

    if (include_tile) {
      std::cout << StringPrintf(
                       "Parition reconstruction %s with %d images, %d points, "
                       "and %.2f%% area coverage",
                       name.c_str(), tile_recon.NumRegImages(), tile_num_points,
                       100.0 * area_ratio)
                << std::endl;
      tile_recons.push_back(tile_recon);
      const std::string reconstruction_path = JoinPaths(output_path, name);
      CreateDirIfNotExists(reconstruction_path);
      tile_recon.Write(reconstruction_path);
    } else {
      std::cout << StringPrintf(
                       "Skipping reconstruction %s with %d images, %d points, "
                       "and %.2f%% area coverage",
                       name.c_str(), tile_recon.NumRegImages(), tile_num_points,
                       100.0 * area_ratio)
                << std::endl;
    }
  };

  ThreadPool thread_pool(GetEffectiveNumThreads(-1));
  for (size_t idx = 0; idx < num_parts; ++idx) {
    thread_pool.AddTask(SplitReconstruction, idx);
  }
  thread_pool.Wait();
}

void ExtractImagePairStats(
    std::unordered_map<const SceneClustering::Cluster*, ReconstructionManager>*
        reconstruction_managers,
    std::unordered_map<const SceneClustering::Cluster*,
                       std::vector<std::unordered_map<
                           image_pair_t, Reconstruction::ImagePairStat>>>&
        image_pair_stats,
    const IncrementalMapperOptions& mapper_options,
    const std::string& database_path,
    const std::unordered_map<image_t, std::string>& image_id_to_name) {
  for (auto& cluster_el : *reconstruction_managers) {
    if (cluster_el.second.Size() > 0) {
      DatabaseCache database_cache;
      Database database(database_path);
      std::unordered_set<std::string> image_names;
      image_pair_stats.insert(std::make_pair(
          cluster_el.first,
          std::vector<std::unordered_map<image_pair_t,
                                         Reconstruction::ImagePairStat>>()));
      for (const auto image_id : cluster_el.first->image_ids) {
        image_names.insert(image_id_to_name.at(image_id));
      }

      database_cache.Load(database, mapper_options.min_num_matches,
                          mapper_options.ignore_watermarks, image_names);

      for (size_t i = 0; i < cluster_el.second.Size(); i++) {
        Reconstruction& recon = cluster_el.second.Get(i);
        recon.Load(database_cache);
        recon.SetUp(&database_cache.CorrespondenceGraph());
        const auto& image_pairs = recon.ImagePairs();
        image_pair_stats[cluster_el.first].push_back(image_pairs);
        recon.TearDown();
      }
    }
  }
}

void EstimateGlobalPoseGraph(
    std::unordered_map<const SceneClustering::Cluster*, ReconstructionManager>*
        reconstruction_managers,
    std::unordered_map<const SceneClustering::Cluster*,
                       std::vector<std::unordered_map<
                           image_pair_t, Reconstruction::ImagePairStat>>>*
        image_pair_stats,
    Reconstruction* global_recon) {
  PoseGraphOptimizer pgo_optim(global_recon);

  const int kMinNumCorrs = 15;

  Eigen::Matrix6d information = Eigen::Matrix6d::Identity();

  size_t num_rel = 0, num_abs = 0;

  for (auto& cluster_el : *reconstruction_managers) {
    for (size_t i = 0; i < cluster_el.second.Size(); i++) {
      const Reconstruction& recon = cluster_el.second.Get(i);

      std::unordered_set<image_t> reg_image_ids(recon.RegImageIds().begin(),
                                                recon.RegImageIds().end());

      const auto& image_pairs = (*image_pair_stats)[cluster_el.first][i];

      for (const auto& image_pair : image_pairs) {
        image_t image_id1;
        image_t image_id2;
        Database::PairIdToImagePair(image_pair.first, &image_id1, &image_id2);

        if (image_pair.second.num_tri_corrs > kMinNumCorrs &&
            reg_image_ids.count(image_id1) > 0 &&
            reg_image_ids.count(image_id2) > 0) {
          const Image& image1 = recon.Image(image_id1);
          const Image& image2 = recon.Image(image_id2);
          const Eigen::Vector4d& qvec1 = image1.Qvec();
          const Eigen::Vector3d& tvec1 = image1.Tvec();
          const Eigen::Vector4d& qvec2 = image2.Qvec();
          const Eigen::Vector3d& tvec2 = image2.Tvec();

          Eigen::Vector4d qvec12;
          Eigen::Vector3d tvec12;
          ComputeRelativePose(qvec1, tvec1, qvec2, tvec2, &qvec12, &tvec12);

          pgo_optim.AddRelativePose(image_id1, image_id2, qvec12, tvec12,
                                    information, nullptr);
          num_rel++;
        }
      }
    }
  }

  const std::vector<image_t>& reg_image_ids = global_recon->RegImageIds();
  Eigen::Vector4d qvec_p2c;
  Eigen::Vector3d tvec_p2c;
  InvertPose(global_recon->QvecCameraToPrior(),
             global_recon->TvecCameraToPrior(), &qvec_p2c, &tvec_p2c);

  // I tend to be careful when adding absolute pose constraints into pose graph.
  // using 1e-4 to keep them a low weight.
  information *= 1e-4;

  for (const image_t image_id : reg_image_ids) {
    Image& image = global_recon->Image(image_id);

    Eigen::Vector4d qvec_measured;
    Eigen::Vector3d tvec_measured;
    ConcatenatePoses(image.QvecPrior(), image.TvecPrior(), qvec_p2c, tvec_p2c,
                     &qvec_measured, &tvec_measured);
    pgo_optim.AddAbsolutePose(image_id, qvec_measured, tvec_measured,
                              information, nullptr);
    num_abs++;
  }

  std::cout << "  => Added " << num_rel << " relative pose constraints and "
            << num_abs << " absolute pose constraints into pose graph"
            << std::endl;

  pgo_optim.Solve();
}

void CorrectAndRefine3DPoints(
    std::unordered_map<const SceneClustering::Cluster*, ReconstructionManager>*
        reconstruction_managers,
    const Reconstruction& global_recon,
    const IncrementalMapperOptions& mapper_options) {
  // For each sub-reconstruction in the cluster, reset the registered image
  // poses as the global reconstruction optimized by global pose graph.
  for (auto& cluster_el : *reconstruction_managers) {
    for (size_t i = 0; i < cluster_el.second.Size(); i++) {
      Reconstruction& recon = cluster_el.second.Get(i);

      std::unordered_set<point3D_t> corrected_point3D_ids;

      const std::vector<image_t>& reg_image_ids = recon.RegImageIds();
      for (const image_t image_id : reg_image_ids) {
        if (!global_recon.IsImageRegistered(image_id)) {
          continue;
        }
        Image& image = recon.Image(image_id);
        const Eigen::Vector4d qvec_old = image.Qvec();
        const Eigen::Vector3d tvec_old = image.Tvec();
        image.SetQvec(global_recon.Image(image_id).Qvec());
        image.SetTvec(global_recon.Image(image_id).Tvec());

        Eigen::Vector4d qvec_new2world;
        Eigen::Vector3d tvec_new2world;
        InvertPose(image.Qvec(), image.Tvec(), &qvec_new2world,
                   &tvec_new2world);

        // Correct for 3D points that are observed by this camera
        for (const Point2D& point2D : image.Points2D()) {
          if (point2D.HasPoint3D() &&
              corrected_point3D_ids.count(point2D.Point3DId()) == 0) {
            Point3D& point3D = recon.Point3D(point2D.Point3DId());
            Eigen::Vector3d xyz_local =
                QuaternionRotatePoint(qvec_old, point3D.XYZ());
            xyz_local += tvec_old;
            Eigen::Vector3d xyz_new =
                QuaternionRotatePoint(qvec_new2world, xyz_local);
            xyz_new += tvec_new2world;
            point3D.XYZ() = xyz_new;
            corrected_point3D_ids.insert(point2D.Point3DId());
          }
        }
      }
      std::cout << "  => Refine corrected 3D points" << std::endl;
      // Refine all 3D points of this sub-reconstruction.
      auto ba_options = mapper_options.GlobalBundleAdjustment();
      ba_options.refine_focal_length = false;
      ba_options.refine_principal_point = false;
      ba_options.refine_extra_params = false;
      ba_options.refine_extrinsics = false;

      // Configure bundle adjustment to adjust only 3D points.
      BundleAdjustmentConfig ba_config;
      for (const image_t image_id : reg_image_ids) {
        ba_config.AddImage(image_id);
      }

      recon.FilterObservationsWithNegativeDepth();
      BundleAdjuster bundle_adjuster(ba_options, ba_config);
      CHECK(bundle_adjuster.Solve(&recon));
    }
  }
}

void Triangulate(const IncrementalMapperOptions& mapper_options,
                 IncrementalMapper* mapper) {
  const auto tri_options = mapper_options.Triangulation();

  const std::vector<image_t>& reg_image_ids =
      mapper->GetReconstruction().RegImageIds();
  PrintHeading2("Triangulating images");
  for (size_t i = 0; i < reg_image_ids.size(); i++) {
    const image_t image_id = reg_image_ids[i];
    mapper->TriangulateImage(tri_options, image_id);
  }
  // Re-triangulation
  CompleteAndMergeTracks(mapper_options, mapper);
}

void MergeClusters(
    const SceneClustering::Cluster& cluster,
    std::unordered_map<const SceneClustering::Cluster*, ReconstructionManager>*
        reconstruction_managers) {
  // Extract all reconstructions from all child clusters.
  std::vector<Reconstruction*> reconstructions;
  for (const auto& child_cluster : cluster.child_clusters) {
    if (!child_cluster.child_clusters.empty()) {
      MergeClusters(child_cluster, reconstruction_managers);
    }

    auto& reconstruction_manager = reconstruction_managers->at(&child_cluster);
    for (size_t i = 0; i < reconstruction_manager.Size(); ++i) {
      reconstructions.push_back(&reconstruction_manager.Get(i));
    }
  }

  // Try to merge all child cluster reconstruction.
  while (reconstructions.size() > 1) {
    bool merge_success = false;
    for (size_t i = 0; i < reconstructions.size(); ++i) {
      for (size_t j = 0; j < i; ++j) {
        const double kMaxReprojError = 8.0;
        if (reconstructions[i]->Merge(*reconstructions[j], kMaxReprojError,
                                      false)) {
          reconstructions.erase(reconstructions.begin() + j);
          merge_success = true;
          break;
        }
      }

      if (merge_success) {
        break;
      }
    }

    if (!merge_success) {
      break;
    }
  }

  // Insert a new reconstruction manager for merged cluster.
  auto& reconstruction_manager = (*reconstruction_managers)[&cluster];
  for (const auto& reconstruction : reconstructions) {
    reconstruction_manager.Add();
    reconstruction_manager.Get(reconstruction_manager.Size() - 1) =
        *reconstruction;
  }

  // Delete all merged child cluster reconstruction managers.
  for (const auto& child_cluster : cluster.child_clusters) {
    reconstruction_managers->erase(&child_cluster);
  }
}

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

  if (options.ba_refine_all_after_num_images > 0 &&
      num_reg_images >
          static_cast<size_t>(options.ba_refine_all_after_num_images)) {
    custom_ba_options.refine_focal_length = true;
    custom_ba_options.refine_principal_point = true;
    custom_ba_options.refine_extra_params = true;
    custom_ba_options.refine_camera_to_prior = true;
  }

  const size_t kMinNumRegImagesForCam2PriorRefine = 200;
  if (num_reg_images < kMinNumRegImagesForCam2PriorRefine) {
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

bool HybridMapperController::Options::Check() const {
  CHECK_OPTION_GT(init_num_trials, -1);
  CHECK_OPTION_GE(num_workers, -1);
  return true;
}

HybridMapperController::HybridMapperController(
    const Options& options, const SceneClustering::Options& clustering_options,
    const IncrementalMapperOptions& mapper_options,
    const std::string& image_path, const std::string& database_path,
    ReconstructionManager* reconstruction_manager)
    : options_(options),
      clustering_options_(clustering_options),
      mapper_options_(mapper_options),
      image_path_(image_path),
      database_path_(database_path),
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

  InitializeReconstruction(mapper_options_, &database_cache_, &global_recon);

  PrintHeading1("Partitioning the scene");

  //////////////////////////////////////////////////////////////////////////////
  // Cluster scene
  //////////////////////////////////////////////////////////////////////////////

  std::unordered_map<image_t, std::string> image_id_to_name;

  Database database(database_path_);

  std::cout << "Reading images..." << std::endl;
  const auto images = database.ReadAllImages();
  for (const auto& image : images) {
    image_id_to_name.emplace(image.ImageId(), image.Name());
  }

  SceneClustering scene_clustering =
      SceneClustering::Create(clustering_options_, database);

  auto leaf_clusters = scene_clustering.GetLeafClusters();

  size_t total_num_images = 0;
  for (size_t i = 0; i < leaf_clusters.size(); ++i) {
    total_num_images += leaf_clusters[i]->image_ids.size();
    std::cout << StringPrintf("  Cluster %d with %d images", i + 1,
                              leaf_clusters[i]->image_ids.size())
              << std::endl;
  }

  std::cout << StringPrintf("Clusters have %d images", total_num_images)
            << std::endl;

  //////////////////////////////////////////////////////////////////////////////
  // Reconstruct clusters
  //////////////////////////////////////////////////////////////////////////////

  PrintHeading1("Reconstructing clusters");

  // Determine the number of workers and threads per worker.
  const int kMaxNumThreads = -1;
  const int num_eff_threads = GetEffectiveNumThreads(kMaxNumThreads);
  const int kDefaultNumWorkers = 8;
  const int num_eff_workers =
      options_.num_workers < 1
          ? std::min(static_cast<int>(leaf_clusters.size()),
                     std::min(kDefaultNumWorkers, num_eff_threads))
          : options_.num_workers;
  const int num_threads_per_worker =
      std::max(1, num_eff_threads / num_eff_workers);

  // Function to reconstruct one cluster using incremental mapping.
  auto ReconstructCluster = [&, this](
                                const SceneClustering::Cluster& cluster,
                                ReconstructionManager* reconstruction_manager) {
    if (cluster.image_ids.empty()) {
      return;
    }

    IncrementalMapperOptions custom_options = mapper_options_;
    // Allow multiple models in a cluster to be reconstructed.
    custom_options.multiple_models = true;
    custom_options.max_model_overlap = 3;
    custom_options.init_num_trials = options_.init_num_trials;
    if (custom_options.num_threads < 0) {
      custom_options.num_threads = num_threads_per_worker;
    }

    for (const auto image_id : cluster.image_ids) {
      custom_options.image_names.insert(image_id_to_name.at(image_id));
    }

    IncrementalMapperController mapper(&custom_options, image_path_,
                                       database_path_, reconstruction_manager);
    mapper.Start();
    mapper.Wait();
  };

  // Start reconstructing the bigger clusters first for resource usage.
  std::sort(leaf_clusters.begin(), leaf_clusters.end(),
            [](const SceneClustering::Cluster* cluster1,
               const SceneClustering::Cluster* cluster2) {
              return cluster1->image_ids.size() > cluster2->image_ids.size();
            });

  // Start the reconstruction workers.

  std::unordered_map<const SceneClustering::Cluster*, ReconstructionManager>
      reconstruction_managers;
  reconstruction_managers.reserve(leaf_clusters.size());

  ThreadPool thread_pool(num_eff_workers);
  for (const auto& cluster : leaf_clusters) {
    thread_pool.AddTask(ReconstructCluster, *cluster,
                        &reconstruction_managers[cluster]);
  }
  thread_pool.Wait();

  std::unordered_map<const SceneClustering::Cluster*,
                     std::vector<std::unordered_map<
                         image_pair_t, Reconstruction::ImagePairStat>>>
      image_pair_stats;

  ExtractImagePairStats(&reconstruction_managers, image_pair_stats,
                        mapper_options_, database_path_, image_id_to_name);

  ////////////////////////////////////////////////////////////////////////////
  // Estimate global pose graph
  ////////////////////////////////////////////////////////////////////////////
  PrintHeading1("Estimating global pose graph");

  EstimateGlobalPoseGraph(&reconstruction_managers, &image_pair_stats,
                          &global_recon);

  /// Debug: This is to write out each sub-reconstruction from the clustewrs.
  // for (const auto& cluster : leaf_clusters) {
  //   auto& reconstruction_manager = reconstruction_managers.at(cluster);
  //   for (size_t i = 0; i < reconstruction_manager.Size(); i++) {
  //     reconstruction_manager_->Add();
  //     reconstruction_manager_->Get(reconstruction_manager_->Size() - 1) =
  //         reconstruction_manager.Get(i);
  //   }
  // }
  // // Add the global reconstruction to the manager.
  // reconstruction_manager_->Add();
  // reconstruction_manager_->Get(reconstruction_manager_->Size() - 1) =
  //     global_recon;

  PrintHeading1("Correct and refine 3D points");
  CorrectAndRefine3DPoints(&reconstruction_managers, global_recon,
                           mapper_options_);

  PrintHeading1("Merging clusters");
  MergeClusters(*scene_clustering.GetRootCluster(), &reconstruction_managers);

  CHECK_EQ(reconstruction_managers.size(), 1);
  *reconstruction_manager_ = std::move(reconstruction_managers.begin()->second);

  // Now, delete the global recon and swtich to the final global recon
  global_recon.TearDown();

  //////////////////////////////////////////////////////////////////////////////
  // Bundle adjustment
  //////////////////////////////////////////////////////////////////////////////

  PrintHeading1("Final global bundle adjustment");

  Reconstruction& final_global_recon =
      reconstruction_manager_->Get(reconstruction_manager_->Size() - 1);
  IncrementalMapper mapper(&database_cache_);
  mapper.BeginReconstruction(&final_global_recon);

  IterativeGlobalRefinement(mapper_options_, &mapper);

  if (mapper_options_.extract_colors) {
    PrintHeading1("Extracting color");
    final_global_recon.ExtractColorsForAllImages(image_path_);
  }

  std::cout << std::endl;
  GetTimer().PrintMinutes();
}

bool HybridMapperController::LoadDatabase() {
  PrintHeading1("Loading database");

  std::unordered_set<std::string> image_names;
  Database database(database_path_);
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