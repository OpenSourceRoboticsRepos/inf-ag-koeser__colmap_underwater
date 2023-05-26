#include "hybrid_mapper.h"

#include "base/pose.h"
#include "util/threading.h"

namespace colmap {

HybridMapper::HybridMapper(const DatabaseCache* database_cache,
                           const std::string& database_path,
                           const std::string& image_path)
    : database_cache_(database_cache),
      database_path_(database_path),
      image_path_(image_path),
      reconstruction_(nullptr),
      scene_clustering_(nullptr) {}

void HybridMapper::BeginReconstruction(Reconstruction* reconstruction) {
  CHECK(reconstruction_ = nullptr);
  reconstruction_ = reconstruction;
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
  }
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

void HybridMapper::ReconstructClusters(
    const IncrementalMapperOptions& mapper_options, const int num_workers,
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
  std::unordered_map<const SceneClustering::Cluster*, ReconstructionManager>
      reconstruction_managers;
  reconstruction_managers.reserve(leaf_clusters.size());

  ThreadPool thread_pool(num_eff_workers);
  for (const auto& cluster : leaf_clusters) {
    thread_pool.AddTask(&HybridMapper::ReconstructCluster, this, mapper_options,
                        cluster->image_ids, &reconstruction_managers[cluster],
                        init_num_trials, num_threads_per_worker);
  }
  thread_pool.Wait();
}

void HybridMapper::ReconstructCluster(
    const IncrementalMapperOptions& mapper_options,
    const std::vector<image_t>& image_ids,
    ReconstructionManager* reconstruction_manager, const int init_num_trials,
    const int num_threads_per_worker) {
  if (image_ids.empty()) {
    return;
  }

  IncrementalMapperOptions custom_options = mapper_options;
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

}  // namespace colmap