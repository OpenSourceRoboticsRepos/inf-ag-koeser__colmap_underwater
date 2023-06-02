#include "hybrid_mapper.h"

#include "base/pose.h"
#include "estimators/triangulation.h"
#include "optim/pose_graph_optimizer.h"
#include "util/threading.h"

namespace colmap {

HybridMapper::HybridMapper(const IncrementalMapperOptions& mapper_options,
                           const DatabaseCache* database_cache,
                           const std::string& database_path,
                           const std::string& image_path)
    : mapper_options_(mapper_options),
      database_cache_(database_cache),
      database_path_(database_path),
      image_path_(image_path),
      reconstruction_(nullptr),
      scene_clustering_(nullptr) {}

void HybridMapper::BeginReconstruction(Reconstruction* reconstruction) {
  CHECK(reconstruction_ == nullptr);
  reconstruction_ = reconstruction;
  reconstruction_->Load(*database_cache_);
  reconstruction_->SetUp(&database_cache_->CorrespondenceGraph());

  // Initialize all camera poses as their pose priors.
  for (const auto& image_el : reconstruction_->Images()) {
    Image& image = reconstruction_->Image(image_el.first);
    Eigen::Vector4d qvec_p2c, qvec_w2c;
    Eigen::Vector3d tvec_p2c, tvec_w2c;
    InvertPose(reconstruction_->QvecCameraToPrior(),
               reconstruction_->TvecCameraToPrior(), &qvec_p2c, &tvec_p2c);
    ConcatenatePoses(image.QvecPrior(), image.TvecPrior(), qvec_p2c, tvec_p2c,
                     &qvec_w2c, &tvec_w2c);
    image.SetQvec(qvec_w2c);
    image.SetTvec(tvec_w2c);

    reconstruction_->RegisterImage(image_el.first);

    num_registrations_.emplace(image_el.first, 0);
  }

  // Read view graph stats from database.
  upgraded_image_pair_stats_.clear();
  image_pair_stats_.clear();

  for (const auto& image_pair : reconstruction_->ImagePairs()) {
    image_pair_stats_.emplace(image_pair.first,
                              image_pair.second.num_total_corrs);
  }
}

void HybridMapper::EndReconstruction() {
  CHECK_NOTNULL(reconstruction_);

  reconstruction_->TearDown();
  reconstruction_ = nullptr;

  num_registrations_.clear();
  image_pair_stats_.clear();
  upgraded_image_pair_stats_.clear();
  image_id_to_name_.clear();
}

const std::unordered_map<const SceneClustering::Cluster*,
                         ReconstructionManager>&
HybridMapper::GetReconstructionManagers() const {
  return reconstruction_managers_;
}
std::unordered_map<const SceneClustering::Cluster*, ReconstructionManager>&
HybridMapper::GetReconstructionManagers() {
  return reconstruction_managers_;
}

void HybridMapper::PartitionScene(
    const SceneClustering::Options& clustering_options,
    const Database& database) {
  scene_clustering_ = std::make_unique<SceneClustering>(
      SceneClustering::Create(clustering_options, database));

  std::cout << "Reading images..." << std::endl;

  const auto images = database.ReadAllImages();
  for (const auto& image : images) {
    image_id_to_name_.emplace(image.ImageId(), image.Name());
  }
}

void HybridMapper::ReconstructClusters(const int num_workers,
                                       const int init_num_trials) {
  auto leaf_clusters = scene_clustering_->GetLeafClusters();

  size_t total_num_images = 0;
  for (size_t i = 0; i < leaf_clusters.size(); ++i) {
    total_num_images += leaf_clusters[i]->image_ids.size();
    std::cout << StringPrintf("  Cluster %d with %d images", i + 1,
                              leaf_clusters[i]->image_ids.size())
              << std::endl;
    std::cout << std::endl;
    std::cout << "Image ids of cluster " << i << ":";
    for (const image_t image_id : leaf_clusters[i]->image_ids) {
      std::cout << " " << image_id;
    }
    std::cout << std::endl;
  }

  std::cout << StringPrintf("Clusters have %d images", total_num_images)
            << std::endl;

  // Determine the number of workers and threads per worker.
  const int kMaxNumThreads = -1;
  const int num_eff_threads = GetEffectiveNumThreads(kMaxNumThreads);
  const int kDefaultNumWorkers = 8;
  const int num_eff_workers =
      num_workers < 1 ? std::min(static_cast<int>(leaf_clusters.size()),
                                 std::min(kDefaultNumWorkers, num_eff_threads))
                      : num_workers;
  const int num_threads_per_worker =
      std::max(1, num_eff_threads / num_eff_workers);

  IncrementalMapperOptions mapper_options = mapper_options_;
  // Allow multiple models in a cluster to be reconstructed.
  mapper_options.multiple_models = true;
  mapper_options.max_model_overlap = 3;
  mapper_options.init_num_trials = init_num_trials;
  if (mapper_options.num_threads < 0) {
    mapper_options.num_threads = num_threads_per_worker;
  }

  // Start reconstructing the bigger clusters first for resource usage.
  std::sort(leaf_clusters.begin(), leaf_clusters.end(),
            [](const SceneClustering::Cluster* cluster1,
               const SceneClustering::Cluster* cluster2) {
              return cluster1->image_ids.size() > cluster2->image_ids.size();
            });

  // Start the reconstruction workers.
  reconstruction_managers_.reserve(leaf_clusters.size());

  ThreadPool thread_pool(num_eff_workers);
  for (const auto& cluster : leaf_clusters) {
    thread_pool.AddTask(&HybridMapper::ReconstructCluster, this, mapper_options,
                        cluster->image_ids, &reconstruction_managers_[cluster]);
  }
  thread_pool.Wait();

  // Extract upgraded view graph stats after reconstructing clusters.
  std::cout << "  => Extracting the upgraded view graph" << std::endl;

  std::vector<const Reconstruction*> sub_recons;
  for (const auto& cluster_el : reconstruction_managers_) {
    if (cluster_el.second.Size() > 0) {
      for (size_t i = 0; i < cluster_el.second.Size(); i++) {
        const Reconstruction& recon = cluster_el.second.Get(i);
        sub_recons.push_back(&recon);
      }
    }
  }
  ExtractViewGraphStats(sub_recons, num_registrations_,
                        upgraded_image_pair_stats_);
}

void HybridMapper::ReconstructWeakArea(const int init_num_trials) {
  // Collect for weakly reconstructed iamges.
  std::unordered_set<image_t> weak_image_ids;
  for (const auto& image : num_registrations_) {
    if (image.second == 0) {
      weak_image_ids.insert(image.first);
      std::cout << "Image " << image.first
                << " is not registered in any clusters" << std::endl;
    }
  }

  // Find image pairs who have sufficient amount of inlier correspondences,
  // however no shared observations.
  const size_t kMinNumMatchesAsWeak =
      static_cast<size_t>(2.0 * mapper_options_.min_num_matches);
  const double re_min_ratio = mapper_options_.Triangulation().re_min_ratio;
  for (const auto& image_pair : image_pair_stats_) {
    size_t num_shared_observations = 0;
    if (upgraded_image_pair_stats_.count(image_pair.first)) {
      num_shared_observations = upgraded_image_pair_stats_.at(image_pair.first);
    }
    const double tri_ratio = static_cast<double>(num_shared_observations) /
                             static_cast<double>(image_pair.second);
    if (tri_ratio > re_min_ratio || image_pair.second < kMinNumMatchesAsWeak) {
      continue;
    }
    image_t image_id1, image_id2;
    Database::PairIdToImagePair(image_pair.first, &image_id1, &image_id2);
    weak_image_ids.insert(image_id1);
    weak_image_ids.insert(image_id2);

    std::cout << "image pair " << image_id1 << " -- " << image_id2
              << " is weak, " << num_shared_observations << " / "
              << image_pair.second << std::endl;
  }

  std::cout << "Total number of weakly reconstructed images: "
            << weak_image_ids.size() << std::endl;
  for (const image_t image_id : weak_image_ids) {
    std::cout << "image " << image_id << " is weak" << std::endl;
  }

  std::vector<image_t> image_ids(weak_image_ids.begin(), weak_image_ids.end());
  ReconstructionManager reconstruction_manager;

  IncrementalMapperOptions mapper_options = mapper_options_;
  mapper_options.multiple_models = true;
  mapper_options.max_model_overlap = 3;
  mapper_options.min_model_size = 3;
  mapper_options.init_num_trials = init_num_trials;

  ReconstructCluster(mapper_options, image_ids, &reconstruction_manager);

  std::vector<const Reconstruction*> sub_recons;
  std::cout << "Number of reconstructions: " << reconstruction_manager.Size()
            << std::endl;
  for (size_t i = 0; i < reconstruction_manager.Size(); i++) {
    const Reconstruction& recon = reconstruction_manager.Get(i);
    sub_recons.push_back(&recon);
  }

  std::unordered_map<image_pair_t, size_t> image_pair_stats;
  std::unordered_map<image_t, size_t> num_registrations;
  ExtractViewGraphStats(sub_recons, num_registrations, image_pair_stats);

  // Add the new view graph to the current upgraded image pair stats
  for (const auto& image : num_registrations) {
    num_registrations[image.first] += image.second;
  }
}

void HybridMapper::ExtractViewGraphStats(
    const std::vector<const Reconstruction*>& reconstructions,
    std::unordered_map<image_t, size_t>& num_registrations,
    std::unordered_map<image_pair_t, size_t>& image_pair_stats) {
  // After reconstructing clusters, collect for new image pair stats.
  const CorrespondenceGraph& correspondence_graph =
      database_cache_->CorrespondenceGraph();

  for (const Reconstruction* recon : reconstructions) {
    const std::vector<image_t>& reg_image_ids = recon->RegImageIds();

    for (const image_t image_id : reg_image_ids) {
      const Image& image = recon->Image(image_id);

      num_registrations[image_id]++;

      for (point2D_t point2D_idx = 0; point2D_idx < image.NumPoints2D();
           ++point2D_idx) {
        if (image.Point2D(point2D_idx).HasPoint3D()) {
          const Point2D& point2D = image.Point2D(point2D_idx);
          const std::vector<CorrespondenceGraph::Correspondence>& corrs =
              correspondence_graph.FindCorrespondences(image_id, point2D_idx);

          for (const auto& corr : corrs) {
            if (!recon->ExistsImage(corr.image_id) ||
                !recon->IsImageRegistered(corr.image_id)) {
              continue;
            }
            const Image& corr_image = recon->Image(corr.image_id);
            const Point2D& corr_point2D = corr_image.Point2D(corr.point2D_idx);
            corr_image.Point2D(corr.point2D_idx);

            // Update number of shared 3D points between image pairs and
            // make sure to only count the correspondences once (not twice
            // forward and backward).
            if (point2D.Point3DId() == corr_point2D.Point3DId() &&
                image_id < corr.image_id) {
              const image_pair_t pair_id =
                  Database::ImagePairToPairId(image_id, corr.image_id);
              if (image_pair_stats.count(pair_id) > 0) {
                image_pair_stats.at(pair_id) += 1;
              } else {
                image_pair_stats.emplace(pair_id, 1);
              }
            }
          }
        }
      }
    }  // End for all images.

  }  // End for all reconstructions.
}

void HybridMapper::GlobalPoseGraphOptim() {
  PoseGraphOptimizer pgo_optim(reconstruction_);

  // Reuse some of the options from BundleAdjustment.
  BundleAdjustmentOptions ba_options = mapper_options_.GlobalBundleAdjustment();

  Eigen::Matrix6d information = Eigen::Matrix6d::Identity();

  Eigen::Matrix3d cov_rot = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d cov_tvec = Eigen::Matrix3d::Identity();
  cov_rot(0, 0) = std::pow(ba_options.pose_prior_std[0], 2);
  cov_rot(1, 1) = std::pow(ba_options.pose_prior_std[1], 2);
  cov_rot(2, 2) = std::pow(ba_options.pose_prior_std[2], 2);
  cov_tvec(0, 0) = std::pow(ba_options.pose_prior_std[3], 2);
  cov_tvec(1, 1) = std::pow(ba_options.pose_prior_std[4], 2);
  cov_tvec(2, 2) = std::pow(ba_options.pose_prior_std[5], 2);
  information.block<3, 3>(0, 0) = cov_rot.inverse();
  information.block<3, 3>(3, 3) = cov_tvec.inverse();

  size_t num_rel = 0, num_abs = 0;

  for (const auto& cluster_el : reconstruction_managers_) {
    for (size_t i = 0; i < cluster_el.second.Size(); i++) {
      const Reconstruction& recon = cluster_el.second.Get(i);

      for (const auto& image_pair : upgraded_image_pair_stats_) {
        image_t image_id1;
        image_t image_id2;
        Database::PairIdToImagePair(image_pair.first, &image_id1, &image_id2);

        if (!recon.ExistsImage(image_id1) || !recon.ExistsImage(image_id2) ||
            !recon.IsImageRegistered(image_id1) ||
            !recon.IsImageRegistered(image_id2)) {
          continue;
        }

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

  const std::vector<image_t>& reg_image_ids = reconstruction_->RegImageIds();
  Eigen::Vector4d qvec_p2c;
  Eigen::Vector3d tvec_p2c;
  InvertPose(reconstruction_->QvecCameraToPrior(),
             reconstruction_->TvecCameraToPrior(), &qvec_p2c, &tvec_p2c);

  for (const image_t image_id : reg_image_ids) {
    Image& image = reconstruction_->Image(image_id);

    Eigen::Vector4d qvec_measured;
    Eigen::Vector3d tvec_measured;
    ConcatenatePoses(image.QvecPrior(), image.TvecPrior(), qvec_p2c, tvec_p2c,
                     &qvec_measured, &tvec_measured);
    // pgo_optim.AddAbsolutePose(image_id, qvec_measured, tvec_measured,
    //                           information, nullptr);
    num_abs++;
  }

  std::cout << "  => Added " << num_rel << " relative and " << num_abs
            << " absolute pose graph constraints" << std::endl;

  pgo_optim.Solve();
}

void HybridMapper::ReconstructInlierTracks() {
  // First merge all sub-reconstructions to collect for all tracks.
  MergeClusters();
  // Collect for all inlier tracks and re-estimate them using the optimized
  // poses.

  const Reconstruction& merged_recon =
      reconstruction_managers_.begin()->second.Get(0);

  // Re-use some options from IncrementalTriangulator.
  IncrementalTriangulator::Options tri_options =
      mapper_options_.Triangulation();

  const auto& points3Ds = merged_recon.Points3D();
  for (const auto& point3D_el : points3Ds) {
    if (point3D_el.second.Track().Length() < 2 ||
        (point3D_el.second.Track().Length() == 2 &&
         tri_options.ignore_two_view_tracks)) {
      continue;
    }
    const Track& track = point3D_el.second.Track();
    TriangulateTrack(tri_options, track);
  }

  // Bundle adjust the triangulated 3D points.
  auto ba_options = mapper_options_.GlobalBundleAdjustment();
  ba_options.refine_focal_length = false;
  ba_options.refine_principal_point = false;
  ba_options.refine_extra_params = false;
  ba_options.refine_extrinsics = false;

  // Configure bundle adjustment to adjust only 3D points.
  BundleAdjustmentConfig ba_config;
  for (const image_t image_id : reconstruction_->RegImageIds()) {
    ba_config.AddImage(image_id);
  }

  reconstruction_->FilterObservationsWithNegativeDepth();
  BundleAdjuster bundle_adjuster(ba_options, ba_config);
  CHECK(bundle_adjuster.Solve(reconstruction_));
}

void HybridMapper::ReconstructCluster(
    const IncrementalMapperOptions& mapper_options,
    const std::vector<image_t>& image_ids,
    ReconstructionManager* reconstruction_manager) {
  if (image_ids.empty()) {
    return;
  }

  IncrementalMapperOptions custom_options = mapper_options;
  for (const auto image_id : image_ids) {
    custom_options.image_names.insert(image_id_to_name_.at(image_id));
  }

  IncrementalMapperController mapper(&custom_options, image_path_,
                                     database_path_, reconstruction_manager);
  mapper.Start();
  mapper.Wait();
}

bool HybridMapper::TriangulateTrack(
    const IncrementalTriangulator::Options& tri_options, const Track& track) {
  // Setup data for triangulation estimation.
  std::vector<TriangulationEstimator::PointData> point_data;
  point_data.resize(track.Length());
  std::vector<TriangulationEstimator::PoseData> pose_data;
  pose_data.resize(track.Length());
  for (size_t i = 0; i < track.Length(); i++) {
    const TrackElement& track_el = track.Element(i);
    const Image& image = reconstruction_->Image(track_el.image_id);
    const Point2D& point2D = image.Point2D(track_el.point2D_idx);
    const Camera& camera = reconstruction_->Camera(image.CameraId());

    point_data[i].point = point2D.XY();
    point_data[i].point_normalized = camera.ImageToWorld(point_data[i].point);
    pose_data[i].proj_matrix = image.ProjectionMatrix();
    pose_data[i].proj_center = image.ProjectionCenter();
    pose_data[i].camera = &camera;
  }

  // Setup estimation options.
  EstimateTriangulationOptions tri_est_options;
  tri_est_options.min_tri_angle = DegToRad(tri_options.min_angle);
  tri_est_options.residual_type =
      TriangulationEstimator::ResidualType::ANGULAR_ERROR;
  tri_est_options.ransac_options.max_error =
      DegToRad(tri_options.create_max_angle_error);
  tri_est_options.ransac_options.confidence = 0.9999;
  tri_est_options.ransac_options.min_inlier_ratio = 0.02;
  tri_est_options.ransac_options.max_num_trials = 10000;

  // Enforce exhaustive sampling for small track lengths.
  const size_t kExhaustiveSamplingThreshold = 15;
  if (point_data.size() <= kExhaustiveSamplingThreshold) {
    tri_est_options.ransac_options.min_num_trials =
        NChooseK(point_data.size(), 2);
  }

  // Estimate triangulation.
  Eigen::Vector3d xyz;
  std::vector<char> inlier_mask;
  if (!EstimateTriangulation(tri_est_options, point_data, pose_data,
                             &inlier_mask, &xyz)) {
    return 0;
  }

  Track new_track;
  new_track.Reserve(track.Length());
  for (size_t i = 0; i < inlier_mask.size(); ++i) {
    if (inlier_mask[i]) {
      new_track.AddElement(track.Element(i));
    }
  }

  // Add estimated point to reconstruction.
  reconstruction_->AddPoint3D(xyz, std::move(new_track));
  return true;
}

void HybridMapper::MergeClusters() {
  MergeClusters(*scene_clustering_->GetRootCluster());
}

void HybridMapper::MergeClusters(const SceneClustering::Cluster& cluster) {
  // Extract all reconstructions from all child clusters.
  std::vector<Reconstruction*> reconstructions;
  for (const auto& child_cluster : cluster.child_clusters) {
    if (!child_cluster.child_clusters.empty()) {
      MergeClusters(child_cluster);
    }

    auto& reconstruction_manager = reconstruction_managers_.at(&child_cluster);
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
        if (reconstructions[i]->Merge(*reconstructions[j], kMaxReprojError)) {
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
  auto& reconstruction_manager = reconstruction_managers_[&cluster];
  for (const auto& reconstruction : reconstructions) {
    reconstruction_manager.Add();
    reconstruction_manager.Get(reconstruction_manager.Size() - 1) =
        *reconstruction;
  }

  // Delete all merged child cluster reconstruction managers.
  for (const auto& child_cluster : cluster.child_clusters) {
    reconstruction_managers_.erase(&child_cluster);
  }
}

}  // namespace colmap