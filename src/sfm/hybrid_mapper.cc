#include "hybrid_mapper.h"

#include "base/pose.h"
#include "estimators/triangulation.h"
#include "optim/pose_graph_optimizer.h"
#include "util/misc.h"
#include "util/threading.h"

namespace colmap {

bool HybridMapper::Options::Check() const {
  CHECK_OPTION_GT(re_max_num_images, 0);
  CHECK_OPTION_GT(re_max_distance, 0);
  CHECK_OPTION_GE(pgo_rel_pose_multi, 0);
  CHECK_OPTION_GE(pgo_abs_pose_multi, 0);
  CHECK_OPTION_GE(pgo_smooth_multi, 0);
  return true;
}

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

const Reconstruction& HybridMapper::GetReconstruction() const {
  CHECK_NOTNULL(reconstruction_);
  return *reconstruction_;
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

void HybridMapper::ReconstructClusters(const Options& options) {
  auto leaf_clusters = scene_clustering_->GetLeafClusters();

  size_t total_num_images = 0;
  for (size_t i = 0; i < leaf_clusters.size(); ++i) {
    total_num_images += leaf_clusters[i]->image_ids.size();
    std::cout << StringPrintf("  Cluster %d with %d images", i + 1,
                              leaf_clusters[i]->image_ids.size())
              << std::endl;
    std::cout << std::endl;
  }

  std::cout << StringPrintf("Clusters have %d images", total_num_images)
            << std::endl;

  // Determine the number of workers and threads per worker.
  const int kMaxNumThreads = -1;
  const int num_eff_threads = GetEffectiveNumThreads(kMaxNumThreads);
  const int kDefaultNumWorkers = 8;
  const int num_eff_workers =
      options.num_workers < 1
          ? std::min(static_cast<int>(leaf_clusters.size()),
                     std::min(kDefaultNumWorkers, num_eff_threads))
          : options.num_workers;
  const int num_threads_per_worker =
      std::max(1, num_eff_threads / num_eff_workers);

  IncrementalMapperOptions mapper_options = mapper_options_;
  // Allow multiple models in a cluster to be reconstructed.
  mapper_options.multiple_models = true;
  mapper_options.min_model_size = 3;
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

  {
    database_.Open(database_path_);
    ThreadPool thread_pool(num_eff_workers);
    for (const auto& cluster : leaf_clusters) {
      thread_pool.AddTask(&HybridMapper::ReconstructCluster, this,
                          mapper_options, cluster->image_ids,
                          &reconstruction_managers_[cluster]);
    }
    thread_pool.Wait();
    database_.Close();
  }

  std::vector<const Reconstruction*> sub_recons;
  for (const auto& cluster_el : reconstruction_managers_) {
    for (size_t i = 0; i < cluster_el.second.Size(); i++) {
      sub_recons.push_back(&cluster_el.second.Get(i));
    }
  }
  ExtractViewGraphStats(sub_recons);
}

void HybridMapper::ReconstructWeakArea(const Options& options) {
  // Collect for weakly reconstructed iamges.
  std::unordered_set<image_t> weak_image_ids;
  for (const auto& image : num_registrations_) {
    if (image.second == 0) {
      weak_image_ids.insert(image.first);
    }
  }

  // Find image pairs who have sufficient amount of inlier correspondences,
  // however not enough shared observations.
  const size_t kMinNumMatchesAsWeak =
      static_cast<size_t>(4.0 * mapper_options_.min_num_matches);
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
  }

  if (weak_image_ids.size() > 0) {
    std::cout << "  => Identified ";
    for (const image_t image_id : weak_image_ids) {
      std::cout << " " << image_id;
    }
    std::cout << " as weak areas, and try to revisit these areas" << std::endl;
  } else {
    std::cout << "  => No weak area identified, continue reconstruction"
              << std::endl;
    return;
  }

  std::unordered_map<image_t, std::vector<image_t>> weak_area_clusters =
      FindLocalAreas(weak_image_ids, options.re_max_num_images,
                     options.re_max_distance);

  std::cout << "  => Searched " << weak_area_clusters.size()
            << " clusters of images to revisit" << std::endl;

  size_t wr_cnt = 0;
  for (const auto& weak_area : weak_area_clusters) {
    std::cout << "Weak area " << wr_cnt << ", center image " << weak_area.first
              << ", contains images:";
    for (size_t j = 0; j < weak_area.second.size(); j++) {
      std::cout << " " << weak_area.second[j];
    }
    std::cout << std::endl;
    wr_cnt++;
  }

  // Determine the number of workers and threads per worker.
  const int kMaxNumThreads = -1;
  const int num_eff_threads = GetEffectiveNumThreads(kMaxNumThreads);
  const int kDefaultNumWorkers = 8;
  const int num_eff_workers =
      options.num_workers < 1
          ? std::min(static_cast<int>(weak_area_clusters.size()),
                     std::min(kDefaultNumWorkers, num_eff_threads))
          : options.num_workers;
  const int num_threads_per_worker =
      std::max(1, num_eff_threads / num_eff_workers);

  IncrementalMapperOptions mapper_options = mapper_options_;
  mapper_options.multiple_models = true;
  mapper_options.min_model_size = 3;
  if (mapper_options.num_threads < 0) {
    mapper_options.num_threads = num_threads_per_worker;
  }

  std::unordered_map<image_t, ReconstructionManager> weak_area_reconstructions;
  weak_area_reconstructions.reserve(weak_area_clusters.size());

  {
    database_.Open(database_path_);
    ThreadPool thread_pool(num_eff_workers);
    for (const auto& cluster : weak_area_clusters) {
      // Use the weak image id as one of the initial image pair.
      mapper_options.init_image_id1 = cluster.first;
      thread_pool.AddTask(&HybridMapper::ReconstructCluster, this,
                          mapper_options, cluster.second,
                          &weak_area_reconstructions[cluster.first]);
    }
    thread_pool.Wait();
    database_.Close();
  }

  std::vector<const Reconstruction*> sub_recons;
  for (const auto& cluster_el : weak_area_reconstructions) {
    for (size_t i = 0; i < cluster_el.second.Size(); i++) {
      sub_recons.push_back(&cluster_el.second.Get(i));
    }
  }
  ExtractViewGraphStats(sub_recons);

  // Save the reconstruction results.
  for (auto& cluster : weak_area_reconstructions) {
    weak_area_reconstructions_.emplace_back(std::move(cluster.second));
  }
  for (const auto& recons : weak_area_reconstructions_) {
    for (size_t i = 0; i < recons.Size(); i++) {
      const Reconstruction& recon = recons.Get(i);
      std::cout << "WR recon: " << i << " contains images:";
      const std::vector<image_t>& reg_image_ids = recon.RegImageIds();
      for (const auto& image_id : reg_image_ids) {
        std::cout << " " << image_id;
      }
      std::cout << std::endl;
    }
  }
}

void HybridMapper::ExtractViewGraphStats(
    const std::vector<const Reconstruction*>& reconstructions) {
  // After reconstructing clusters, collect for new image pair stats.
  const CorrespondenceGraph& correspondence_graph =
      database_cache_->CorrespondenceGraph();

  for (const Reconstruction* recon : reconstructions) {
    const std::vector<image_t>& reg_image_ids = recon->RegImageIds();

    for (const image_t image_id : reg_image_ids) {
      const Image& image = recon->Image(image_id);

      num_registrations_[image_id]++;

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
              if (upgraded_image_pair_stats_.count(pair_id) > 0) {
                upgraded_image_pair_stats_.at(pair_id) += 1;
              } else {
                upgraded_image_pair_stats_.emplace(pair_id, 1);
              }
            }
          }
        }
      }
    }  // End for all images.

  }  // End for all reconstructions.
}

void HybridMapper::GlobalPoseGraphOptim(const Options& options) {
  PoseGraphOptimizer pgo_optim(reconstruction_);

  // Reuse some of the options from BundleAdjustment.
  BundleAdjustmentOptions ba_options = mapper_options_.GlobalBundleAdjustment();

  Eigen::Matrix6d information = Eigen::Matrix6d::Identity();
  size_t num_rel = 0, num_abs = 0, num_smooth = 0;

  // Collect for all sub-reconstructions.
  std::vector<const Reconstruction*> sub_recons;
  for (const auto& cluster_el : reconstruction_managers_) {
    for (size_t i = 0; i < cluster_el.second.Size(); i++) {
      const Reconstruction& recon = cluster_el.second.Get(i);
      sub_recons.push_back(&recon);
    }
  }

  // Collect for new sub-recons from weak area reconstructions.
  for (size_t i = 0; i < weak_area_reconstructions_.size(); i++) {
    const auto& recons = weak_area_reconstructions_[i];
    for (size_t j = 0; j < recons.Size(); j++) {
      const Reconstruction& recon = recons.Get(j);
      sub_recons.push_back(&recon);
    }
  }

  // DEBUG mode: write out the stats of pose graph relative constraints.
  std::unordered_map<image_pair_t, size_t> pgo_rel_stats;
  // for(const auto& image_pair: image_pair_stats_){
  //   pgo_rel_stats.emplace(image_pair.first, 0);
  // }

  for (const Reconstruction* recon : sub_recons) {
    for (const auto& image_pair : upgraded_image_pair_stats_) {
      image_t image_id1;
      image_t image_id2;
      Database::PairIdToImagePair(image_pair.first, &image_id1, &image_id2);

      if (!recon->ExistsImage(image_id1) || !recon->ExistsImage(image_id2) ||
          !recon->IsImageRegistered(image_id1) ||
          !recon->IsImageRegistered(image_id2)) {
        continue;
      }

      const Image& image1 = recon->Image(image_id1);
      const Image& image2 = recon->Image(image_id2);

      const Eigen::Vector4d& qvec1 = image1.Qvec();
      const Eigen::Vector3d& tvec1 = image1.Tvec();
      const Eigen::Vector4d& qvec2 = image2.Qvec();
      const Eigen::Vector3d& tvec2 = image2.Tvec();

      Eigen::Vector4d qvec12;
      Eigen::Vector3d tvec12;
      ComputeRelativePose(qvec1, tvec1, qvec2, tvec2, &qvec12, &tvec12);
      pgo_optim.AddRelativePose(image_id1, image_id2, qvec12, tvec12,
                                information * options.pgo_rel_pose_multi,
                                nullptr);
      num_rel++;
      if(pgo_rel_stats.count(image_pair.first) == 0){
        pgo_rel_stats.emplace(std::make_pair(image_pair.first, 1));
      }else{
        pgo_rel_stats.at(image_pair.first) += 1;
      }
    }
  }

  std::cout << "Saving pgo rel stats to files" << std::endl;
  std::ofstream file("pgo_rel_stats.txt", std::ios_base::out);

  file << reconstruction_->Images().size() << std::endl;
  for (const auto& image_it : reconstruction_->Images()) {
    const Eigen::Vector3d& position = image_it.second.ProjectionCenter();
    file << image_it.first << " " << position[0] << " " << -position[1]
         << std::endl;
  }
  file << pgo_rel_stats.size() << std::endl;
  for (const auto& image_pair : pgo_rel_stats) {
    image_t image_id1;
    image_t image_id2;
    Database::PairIdToImagePair(image_pair.first, &image_id1, &image_id2);
    file << image_id1 << " " << image_id2 << " " << image_pair.second
         << std::endl;
  }
  file.close();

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
    pgo_optim.AddAbsolutePose(image_id, qvec_measured, tvec_measured,
                              information * options.pgo_abs_pose_multi,
                              nullptr);
    num_abs++;
  }

  // For images that have no constraint at all, i.e. not registered in any of
  // the clsuters. Also for image pairs if they are still considered as a weak
  // image pair, add a smoothness contraint and a relative motion from the
  // navigation data.
  std::unordered_set<image_t> weak_image_ids;
  for (const auto& image : num_registrations_) {
    if (image.second == 0) {
      weak_image_ids.insert(image.first);
    }
  }

  // Find image pairs who have sufficient amount of inlier correspondences,
  // however no shared observations.
  const size_t kMinNumMatchesAsWeak =
      static_cast<size_t>(4.0 * mapper_options_.min_num_matches);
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
  }

  if (weak_image_ids.size() > 0) {
    std::cout << "  => Identified ";
    for (const image_t image_id : weak_image_ids) {
      std::cout << " " << image_id;
    }
    std::cout
        << " as weak images, add smooth motion constraints to these images"
        << std::endl;
  }

  // Sort input images by their names.
  std::vector<image_t> ordered_image_ids = reg_image_ids;
  std::sort(ordered_image_ids.begin(), ordered_image_ids.end(),
            [&](const image_t image_id1, const image_t image_id2) {
              const Image& image1 = reconstruction_->Image(image_id1);
              const Image& image2 = reconstruction_->Image(image_id2);
              return image1.Name() < image2.Name();
            });

  for (const image_t image_id : weak_image_ids) {
    // Look for its previous image and its next image.
    size_t pos = 0;
    for (size_t i = 0; i < ordered_image_ids.size(); i++) {
      if (ordered_image_ids[i] == image_id) {
        pos = i;
        break;
      }
    }
    if (pos == 0) {
      // The first image in the list.
      image_t image_id_next = ordered_image_ids[pos + 1];

      const Image& image = reconstruction_->Image(image_id);
      const Image& image_next = reconstruction_->Image(image_id_next);

      Eigen::Vector4d qvec_w2c, qvec_w2c_next;
      Eigen::Vector3d tvec_w2c, tvec_w2c_next;
      const Eigen::Vector4d& qvec_w2p = image.QvecPrior();
      const Eigen::Vector3d& tvec_w2p = image.TvecPrior();

      ConcatenatePoses(qvec_w2p, tvec_w2p, qvec_p2c, tvec_p2c, &qvec_w2c,
                       &tvec_w2c);

      const Eigen::Vector4d& qvec_w2p_next = image_next.QvecPrior();
      const Eigen::Vector3d& tvec_w2p_next = image_next.TvecPrior();

      ConcatenatePoses(qvec_w2p_next, tvec_w2p_next, qvec_p2c, tvec_p2c,
                       &qvec_w2c_next, &tvec_w2c_next);

      Eigen::Vector4d qvec_measured;
      Eigen::Vector3d tvec_measured;
      ComputeRelativePose(qvec_w2c, tvec_w2c, qvec_w2c_next, tvec_w2c_next,
                          &qvec_measured, &tvec_measured);
      pgo_optim.AddRelativePose(
          image_id, image_id_next, qvec_measured, tvec_measured,
          information * options.pgo_smooth_multi, nullptr);
    } else if (pos == ordered_image_ids.size() - 1) {
      // The last image in the list.
      image_t image_id_prev = ordered_image_ids[pos - 1];

      const Image& image_prev = reconstruction_->Image(image_id_prev);
      const Image& image = reconstruction_->Image(image_id);

      Eigen::Vector4d qvec_w2c_prev, qvec_w2c;
      Eigen::Vector3d tvec_w2c_prev, tvec_w2c;

      const Eigen::Vector4d& qvec_w2p_prev = image_prev.QvecPrior();
      const Eigen::Vector3d& tvec_w2p_prev = image_prev.TvecPrior();
      ConcatenatePoses(qvec_w2p_prev, tvec_w2p_prev, qvec_p2c, tvec_p2c,
                       &qvec_w2c_prev, &tvec_w2c_prev);

      const Eigen::Vector4d& qvec_w2p = image.QvecPrior();
      const Eigen::Vector3d& tvec_w2p = image.TvecPrior();
      ConcatenatePoses(qvec_w2p, tvec_w2p, qvec_p2c, tvec_p2c, &qvec_w2c,
                       &tvec_w2c);

      Eigen::Vector4d qvec_measured;
      Eigen::Vector3d tvec_measured;
      ComputeRelativePose(qvec_w2c_prev, tvec_w2c_prev, qvec_w2c, tvec_w2c,
                          &qvec_measured, &tvec_measured);
      pgo_optim.AddRelativePose(
          image_id_prev, image_id, qvec_measured, tvec_measured,
          information * options.pgo_smooth_multi, nullptr);
    } else {
      image_t image_id_prev = ordered_image_ids[pos - 1];
      image_t image_id_next = ordered_image_ids[pos + 1];

      const Image& image_prev = reconstruction_->Image(image_id_prev);
      const Image& image = reconstruction_->Image(image_id);
      const Image& image_next = reconstruction_->Image(image_id_next);

      Eigen::Vector4d qvec_w2c_prev, qvec_w2c, qvec_w2c_next;
      Eigen::Vector3d tvec_w2c_prev, tvec_w2c, tvec_w2c_next;

      const Eigen::Vector4d& qvec_w2p_prev = image_prev.QvecPrior();
      const Eigen::Vector3d& tvec_w2p_prev = image_prev.TvecPrior();
      const Eigen::Vector4d& qvec_w2p = image.QvecPrior();
      const Eigen::Vector3d& tvec_w2p = image.TvecPrior();
      const Eigen::Vector4d& qvec_w2p_next = image_next.QvecPrior();
      const Eigen::Vector3d& tvec_w2p_next = image_next.TvecPrior();

      ConcatenatePoses(qvec_w2p_prev, tvec_w2p_prev, qvec_p2c, tvec_p2c,
                       &qvec_w2c_prev, &tvec_w2c_prev);
      ConcatenatePoses(qvec_w2p, tvec_w2p, qvec_p2c, tvec_p2c, &qvec_w2c,
                       &tvec_w2c);
      ConcatenatePoses(qvec_w2p_next, tvec_w2p_next, qvec_p2c, tvec_p2c,
                       &qvec_w2c_next, &tvec_w2c_next);

      Eigen::Vector4d qvec_measured_prev;
      Eigen::Vector3d tvec_measured_prev;
      Eigen::Vector4d qvec_measured_next;
      Eigen::Vector3d tvec_measured_next;

      ComputeRelativePose(qvec_w2c_prev, tvec_w2c_prev, qvec_w2c, tvec_w2c,
                          &qvec_measured_prev, &tvec_measured_prev);
      ComputeRelativePose(qvec_w2c, tvec_w2c, qvec_w2c_next, tvec_w2c_next,
                          &qvec_measured_next, &tvec_measured_next);

      // pgo_optim.AddRelativePose(image_id_prev, image_id, qvec_measured_prev,
      //                           tvec_measured_prev, information, nullptr);
      // pgo_optim.AddRelativePose(image_id, image_id_next, qvec_measured_next,
      //                           tvec_measured_next, information, nullptr);

      // And additionally add smooth motion term.
      pgo_optim.AddSmoothMotion(image_id_prev, image_id, image_id_next,
                                information * options.pgo_smooth_multi,
                                nullptr);
      num_smooth++;
    }
  }

  std::cout << "  => Pose graph constraints:\n"
            << "Relative pose: " << num_rel << "\n"
            << "Absolute pose: " << num_abs << "\n"
            << "Smooth motion: " << num_smooth << std::endl;
  pgo_optim.Solve();
}

void HybridMapper::UpdateSubReconstructions() {
  // Collect for all sub-reconstructions.
  std::vector<Reconstruction*> sub_recons;
  for (auto& cluster_el : reconstruction_managers_) {
    for (size_t i = 0; i < cluster_el.second.Size(); i++) {
      Reconstruction& recon = cluster_el.second.Get(i);
      sub_recons.push_back(&recon);
    }
  }

  // Collect for new sub-recons from weak area reconstructions.
  for (size_t i = 0; i < weak_area_reconstructions_.size(); i++) {
    auto& recons = weak_area_reconstructions_[i];
    for (size_t j = 0; j < recons.Size(); j++) {
      Reconstruction& recon = recons.Get(j);
      sub_recons.push_back(&recon);
    }
  }

  for (Reconstruction* recon : sub_recons) {
    const std::vector<image_t>& reg_image_ids = recon->RegImageIds();

    std::unordered_set<point3D_t> updated_point3D_ids;

    for (const image_t image_id : reg_image_ids) {
      if (!reconstruction_->IsImageRegistered(image_id)) {
        continue;
      }

      Image& image = recon->Image(image_id);
      const Eigen::Vector4d qvec_old = image.Qvec();
      const Eigen::Vector3d tvec_old = image.Tvec();

      const Eigen::Vector4d qvec_new = reconstruction_->Image(image_id).Qvec();
      const Eigen::Vector3d tvec_new = reconstruction_->Image(image_id).Tvec();

      Eigen::Vector4d qvec_new2world;
      Eigen::Vector3d tvec_new2world;
      InvertPose(qvec_new, tvec_new, &qvec_new2world, &tvec_new2world);

      for (const Point2D& point2D : image.Points2D()) {
        if (point2D.HasPoint3D() &&
            updated_point3D_ids.count(point2D.Point3DId()) == 0) {
          Point3D& point3D = recon->Point3D(point2D.Point3DId());
          Eigen::Vector3d xyz_local =
              QuaternionRotatePoint(qvec_old, point3D.XYZ());
          xyz_local += tvec_old;
          Eigen::Vector3d xyz_new =
              QuaternionRotatePoint(qvec_new2world, xyz_local);
          xyz_new += tvec_new2world;
          point3D.SetXYZ(xyz_new);
          updated_point3D_ids.insert(point2D.Point3DId());
        }
      }

      // Update the image pose.
      image.SetQvec(qvec_new);
      image.SetTvec(tvec_new);
    }

    // Refine all 3D points of this sub-reconstruction.
    auto ba_options = mapper_options_.GlobalBundleAdjustment();
    ba_options.refine_focal_length = false;
    ba_options.refine_principal_point = false;
    ba_options.refine_extra_params = false;
    ba_options.refine_extrinsics = false;
    ba_options.solver_options.minimizer_progress_to_stdout = false;
    ba_options.print_summary = false;

    // Configure bundle adjustment to adjust only 3D points.
    BundleAdjustmentConfig ba_config;
    for (const image_t image_id : reg_image_ids) {
      ba_config.AddImage(image_id);
    }

    recon->FilterObservationsWithNegativeDepth();
    BundleAdjuster bundle_adjuster(ba_options, ba_config);
    CHECK(bundle_adjuster.Solve(recon));
  }
}

void HybridMapper::ReconstructInlierTracks(
    const HybridMapper::Options& options) {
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
  std::cout << "  => Re-triangulating " << points3Ds.size() << " 3D points"
            << std::endl;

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

const std::unordered_map<const SceneClustering::Cluster*,
                         ReconstructionManager>&
HybridMapper::GetReconstructionManagers() const {
  return reconstruction_managers_;
}
std::unordered_map<const SceneClustering::Cluster*, ReconstructionManager>&
HybridMapper::GetReconstructionManagers() {
  return reconstruction_managers_;
}

const std::unordered_map<image_pair_t, size_t>&
HybridMapper::UpgradedImagePairStats() const {
  return upgraded_image_pair_stats_;
}
const std::unordered_map<image_t, size_t>& HybridMapper::NumRegistrations()
    const {
  return num_registrations_;
}

void HybridMapper::PrintViewGraphStats() const {
  std::unordered_set<image_t> un_registered_image_ids;

  for (const auto& image : num_registrations_) {
    if (image.second == 0) {
      un_registered_image_ids.insert(image.first);
      std::cout << "Image " << image.first
                << " is not registered in any clusters" << std::endl;
    }
  }

  // Find image pairs who have sufficient amount of inlier correspondences,
  // however no shared observations.
  const size_t kMinNumMatchesAsWeak =
      static_cast<size_t>(4.0 * mapper_options_.min_num_matches);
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
    std::cout << "Image pair: " << image_id1 << " -- " << image_id2
              << " is weak, " << num_shared_observations << " / "
              << image_pair.second << std::endl;
  }

  size_t num_valid_pairs = 0;
  size_t num_tri_pairs = 0;

  for (const auto& image_pair : image_pair_stats_) {
    size_t num_shared_observations = 0;
    if (upgraded_image_pair_stats_.count(image_pair.first)) {
      num_shared_observations = upgraded_image_pair_stats_.at(image_pair.first);
    }
    const double tri_ratio = static_cast<double>(num_shared_observations) /
                             static_cast<double>(image_pair.second);
    if (image_pair.second >
        static_cast<size_t>(mapper_options_.min_num_matches)) {
      num_valid_pairs++;
      if (tri_ratio > re_min_ratio) {
        num_tri_pairs++;
      }
    }
  }

  std::cout << "Number of un-registered images: "
            << un_registered_image_ids.size() << std::endl;

  std::cout << "Number of total image pairs: " << image_pair_stats_.size()
            << std::endl;
  std::cout << "Number of total upgraded image pairs: "
            << upgraded_image_pair_stats_.size() << std::endl;
  std::cout << "Number of total valid image pairs: " << num_valid_pairs
            << std::endl;
  std::cout << "Number of total valid upgraded image pairs: " << num_tri_pairs
            << std::endl;
  std::cout << "View-graph completeness ratio: "
            << static_cast<double>(upgraded_image_pair_stats_.size()) /
                   static_cast<double>(image_pair_stats_.size())
            << std::endl;

  // Temporary thing:
  // Save view graph stats in a file.
  std::cout << "Saving view graph stats to files" << std::endl;
  std::ofstream file("image_pair_stats.txt", std::ios_base::out);

  file << reconstruction_->Images().size() << std::endl;
  for (const auto& image_it : reconstruction_->Images()) {
    const Eigen::Vector3d& position = image_it.second.ProjectionCenter();
    file << image_it.first << " " << position[0] << " " << -position[1]
         << std::endl;
  }
  file << image_pair_stats_.size() << std::endl;
  for (const auto& image_pair : image_pair_stats_) {
    image_t image_id1;
    image_t image_id2;
    Database::PairIdToImagePair(image_pair.first, &image_id1, &image_id2);
    file << image_id1 << " " << image_id2 << " " << image_pair.second
         << std::endl;
  }
  file.close();

  file.open("upgraded_image_pair_stats.txt", std::ios_base::out);

  file << reconstruction_->Images().size() << std::endl;
  for (const auto& image_it : reconstruction_->Images()) {
    const Eigen::Vector3d& position = image_it.second.ProjectionCenter();
    file << image_it.first << " " << position[0] << " " << -position[1]
         << std::endl;
  }
  file << upgraded_image_pair_stats_.size() << std::endl;
  for (const auto& image_pair : upgraded_image_pair_stats_) {
    image_t image_id1;
    image_t image_id2;
    Database::PairIdToImagePair(image_pair.first, &image_id1, &image_id2);
    file << image_id1 << " " << image_id2 << " " << image_pair.second
         << std::endl;
  }
  file.close();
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

std::unordered_map<image_t, std::vector<image_t>> HybridMapper::FindLocalAreas(
    const std::unordered_set<image_t>& image_ids, const size_t max_num_images,
    const double max_distance) const {
  const std::vector<image_t>& reg_image_ids = reconstruction_->RegImageIds();

  struct ImageInfo {
    image_t image_id;
    double distance;
  };

  std::unordered_map<image_t, std::vector<ImageInfo>> local_image_infos;

  for (const image_t image_id : image_ids) {
    Eigen::Vector3d center_image_position =
        reconstruction_->Image(image_id).ProjectionCenter();

    std::vector<ImageInfo> local_images;

    for (const image_t reg_image_id : reg_image_ids) {
      if (reg_image_id == image_id) {
        continue;
      }

      Eigen::Vector3d position =
          reconstruction_->Image(reg_image_id).ProjectionCenter();
      const double distance = (center_image_position - position).norm();
      if (distance > max_distance) {
        continue;
      }

      ImageInfo image_info;
      image_info.image_id = reg_image_id;
      image_info.distance = distance;
      local_images.push_back(image_info);
    }

    local_image_infos.emplace(image_id, local_images);
  }

  // Creating clusters of images for each image id.
  std::unordered_map<image_t, std::vector<image_t>> clusters;
  std::unordered_set<image_t> total_images_to_be_reconstructed;

  for (const image_t image_id : image_ids) {
    if (total_images_to_be_reconstructed.count(image_id)) {
      // This image will be revisited, no need to look for its local images.
      continue;
    }

    std::vector<image_t> cluster;

    total_images_to_be_reconstructed.insert(image_id);
    cluster.push_back(image_id);

    std::vector<ImageInfo>& local_images = local_image_infos.at(image_id);

    std::sort(local_images.begin(), local_images.end(),
              [](const ImageInfo& image1, const ImageInfo& image2) {
                return image1.distance < image2.distance;
              });

    for (size_t i = 0; i < local_images.size(); i++) {
      if (i >= max_num_images) {
        break;
      }
      total_images_to_be_reconstructed.insert(local_images[i].image_id);
      cluster.push_back(local_images[i].image_id);
    }

    clusters.emplace(std::make_pair(image_id, cluster));
  }

  return clusters;
}

void HybridMapper::MergeClusters() {
  // Update sub-reconstructions and then try to merge them. Since we have
  // updated camera poses and 3D points. There is no need to perform similarity
  // transformation to align them when merging.
  UpdateSubReconstructions();

  MergeClusters(*scene_clustering_->GetRootCluster());

  // Also merge weak area reconstructions if they are any.
  Reconstruction& merged_recon =
      reconstruction_managers_.begin()->second.Get(0);
  const double kMaxReprojError = 64.0;
  for (size_t i = 0; i < weak_area_reconstructions_.size(); i++) {
    for (size_t j = 0; j < weak_area_reconstructions_[i].Size(); j++) {
      Reconstruction& recon = weak_area_reconstructions_[i].Get(j);
      merged_recon.Merge(recon, kMaxReprojError, false);
    }
  }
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
        const double kMaxReprojError = 64.0;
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