#include "hybrid_mapper.h"

#include "base/pose.h"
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

  // Initialize all camera poses as their pose priors.
  for (const auto& image_el : database_cache_->Images()) {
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

    num_registrations_.emplace(image_el.first, 0);
  }

  // Read view graph stats from database.
  const CorrespondenceGraph& correspondence_graph =
      database_cache_->CorrespondenceGraph();

  for (const auto& image_pair :
       correspondence_graph.NumCorrespondencesBetweenImages()) {
    image_pair_stats_.emplace(image_pair.first, image_pair.second);
  }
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
    thread_pool.AddTask(&HybridMapper::ReconstructCluster, this,
                        cluster->image_ids, &reconstruction_managers_[cluster],
                        init_num_trials, num_threads_per_worker);
  }
  thread_pool.Wait();

  // Extract upgraded view graph stats after reconstructing clusters.
  // std::cout << "  => Extracting upgraded view graph" << std::endl;
  // ExtractViewGraphStats();

  for (size_t i = 0; i < leaf_clusters.size(); ++i) {
    std::cout << "Cluster " << i << ":";
    for (const image_t image_id : leaf_clusters[i]->image_ids) {
      std::cout << " " << image_id;
    }
    std::cout << std::endl;
  }
}

void HybridMapper::MergeClusters() {
  MergeClusters(*scene_clustering_->GetRootCluster());
}

void HybridMapper::ExtractViewGraphStats() {
  // After reconstructing clusters, collect for new image pair stats.
  for (const auto& cluster_el : reconstruction_managers_) {
    if (cluster_el.second.Size() > 0) {
      for (size_t i = 0; i < cluster_el.second.Size(); i++) {
        const Reconstruction& recon = cluster_el.second.Get(i);

        const std::vector<image_t>& reg_image_ids = recon.RegImageIds();

        for (const image_t image_id : reg_image_ids) {
          const Image& image = recon.Image(image_id);
          num_registrations_[image_id]++;

          for (const Point2D& point2D : image.Points2D()) {
            if (point2D.HasPoint3D()) {
              const Point3D& point3D = recon.Point3D(point2D.Point3DId());
              for (const auto& track_elem : point3D.Track().Elements()) {
                // Only count the shared observation once (not twice forward and
                // backward).
                if (image_id != track_elem.image_id &&
                    image_id < track_elem.image_id) {
                  const image_pair_t pair_id = Database::ImagePairToPairId(
                      image_id, track_elem.image_id);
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
  }  // End for all clusters.

  // Check for each image, how many registrations do they have
  std::unordered_set<image_t> un_registered_image_ids_;
  for (const auto& image_el : num_registrations_) {
    if(image_el.second == 0){
      un_registered_image_ids_.insert(image_el.first);
    }
  }
  std::cout << un_registered_image_ids_.size() << " not registered!" << std::endl;
  for (const auto& image_el : un_registered_image_ids_) {
    std::cout << "Image id: " << image_el << " is not registered " << std::endl;
  }

  std::cout << "Number of view pairs: " << image_pair_stats_.size()
            << std::endl;
  std::cout << "Number of upgraded view pairs: " << image_pair_stats_.size()
            << std::endl;

  for (const auto& image_pair : image_pair_stats_) {
    size_t num_total_obs = 0;
    if (upgraded_image_pair_stats_.count(image_pair.first)) {
      num_total_obs = upgraded_image_pair_stats_.at(image_pair.first);
    }
    if (num_total_obs < 100) {
      image_t image_id1, image_id2;
      Database::PairIdToImagePair(image_pair.first, &image_id1, &image_id2);
      std::cout << "Pair " << image_id1 << " -- " << image_id2 << std::endl;
      std::cout << "num total corres: " << image_pair.second
                << " -- num total observations: " << num_total_obs << std::endl;
    }
  }
}

void HybridMapper::ReconstructCluster(
    const std::vector<image_t>& image_ids,
    ReconstructionManager* reconstruction_manager, const int init_num_trials,
    const int num_threads_per_worker) {
  if (image_ids.empty()) {
    return;
  }

  IncrementalMapperOptions custom_options = mapper_options_;
  // Allow multiple models in a cluster to be reconstructed.
  custom_options.multiple_models = true;
  custom_options.max_model_overlap = 3;
  custom_options.init_num_trials = init_num_trials;
  if (custom_options.num_threads < 0) {
    custom_options.num_threads = num_threads_per_worker;
  }

  for (const auto image_id : image_ids) {
    custom_options.image_names.insert(image_id_to_name_.at(image_id));
  }

  IncrementalMapperController mapper(&custom_options, image_path_,
                                     database_path_, reconstruction_manager);
  mapper.Start();
  mapper.Wait();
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