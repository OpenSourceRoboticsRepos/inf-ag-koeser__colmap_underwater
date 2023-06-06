#ifndef COLMAP_SRC_SFM_HYBRID_MAPPER_H_
#define COLMAP_SRC_SFM_HYBRID_MAPPER_H_

#include "base/database.h"
#include "base/database_cache.h"
#include "base/reconstruction.h"
#include "base/scene_clustering.h"
#include "controllers/incremental_mapper.h"

namespace colmap {
class HybridMapper {
 public:
  explicit HybridMapper(const IncrementalMapperOptions& mapper_options,
                        const DatabaseCache* database_cache,
                        const std::string& database_path,
                        const std::string& image_path);

  void BeginReconstruction(Reconstruction* reconstruction);

  // Cleanup the mapper after the current reconstruction is done.
  void EndReconstruction();

  const Reconstruction& GetReconstruction() const;

  void PartitionScene(const SceneClustering::Options& clustering_options,
                      const Database& database);

  void ReconstructClusters(const int num_workers, const int init_num_trials);

  void ReconstructWeakArea(const int num_workers, const int init_num_trials);

  void ExtractViewGraphStats(
      const std::vector<const Reconstruction*>& reconstructions);

  void GlobalPoseGraphOptim();

  void ReconstructInlierTracks();

  const std::unordered_map<const SceneClustering::Cluster*,
                           ReconstructionManager>&
  GetReconstructionManagers() const;
  std::unordered_map<const SceneClustering::Cluster*, ReconstructionManager>&
  GetReconstructionManagers();

  const std::unordered_map<image_pair_t, size_t>& UpgradedImagePairStats()
      const;
  const std::unordered_map<image_t, size_t>& NumRegistrations() const;

  void PrintViewGraphStats() const;

 public:
  void ReconstructCluster(const IncrementalMapperOptions& mapper_options,
                          const std::vector<image_t>& image_ids,
                          ReconstructionManager* reconstruction_manager);

  bool TriangulateTrack(const IncrementalTriangulator::Options& tri_options,
                        const Track& track);

  std::vector<std::vector<image_t>> FindLocalAreas(
      const std::unordered_set<image_t>& image_ids, const size_t max_num_images,
      const double max_distance) const;

  void MergeClusters();

  void MergeClusters(const SceneClustering::Cluster& cluster);

  // Class that holds options for incremental mapping.
  const IncrementalMapperOptions mapper_options_;
  // Class that holds all necessary data from database in memory.
  const DatabaseCache* database_cache_;

  const std::string database_path_;
  const std::string image_path_;

  // Class that holds data of the reconstruction.
  Reconstruction* reconstruction_;

  // Collect how many times an image is registered.
  std::unordered_map<image_t, size_t> num_registrations_;

  // Image pair stats from the database.
  std::unordered_map<image_pair_t, size_t> image_pair_stats_;
  // Upgraded image pair stats.
  std::unordered_map<image_pair_t, size_t> upgraded_image_pair_stats_;

  std::unique_ptr<SceneClustering> scene_clustering_;

  std::unordered_map<image_t, std::string> image_id_to_name_;

  std::unordered_map<const SceneClustering::Cluster*, ReconstructionManager>
      reconstruction_managers_;

  std::vector<ReconstructionManager> weak_area_reconstructions_;
};
}  // namespace colmap
#endif