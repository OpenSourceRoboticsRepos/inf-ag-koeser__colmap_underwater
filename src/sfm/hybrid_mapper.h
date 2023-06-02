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

  const std::unordered_map<const SceneClustering::Cluster*,
                           ReconstructionManager>&
  GetReconstructionManagers() const;
  std::unordered_map<const SceneClustering::Cluster*, ReconstructionManager>&
  GetReconstructionManagers();

  void PartitionScene(const SceneClustering::Options& clustering_options,
                      const Database& database);

  void ReconstructClusters(const int num_workers, const int init_num_trials);

  void ReconstructWeakArea(const int init_num_trials);

  void ExtractViewGraphStats(
      const std::vector<const Reconstruction*>& reconstructions,
      std::unordered_map<image_t, size_t>& num_registrations,
      std::unordered_map<image_pair_t, size_t>& image_pair_stats);

  void GlobalPoseGraphOptim();

  void ReconstructInlierTracks();

 private:
  void ReconstructCluster(const IncrementalMapperOptions& mapper_options,
                          const std::vector<image_t>& image_ids,
                          ReconstructionManager* reconstruction_manager);

  bool TriangulateTrack(const IncrementalTriangulator::Options& tri_options,
                        const Track& track);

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

  // Beginning Two-view stats.
  std::unordered_map<image_pair_t, size_t> image_pair_stats_;

  // Upgraded two-view stats.
  std::unordered_map<image_pair_t, size_t> upgraded_image_pair_stats_;

  // The number of reconstructions in which images are registered.
  std::unordered_map<image_t, size_t> num_registrations_;

  std::unique_ptr<SceneClustering> scene_clustering_;

  std::unordered_map<image_t, std::string> image_id_to_name_;

  std::unordered_map<const SceneClustering::Cluster*, ReconstructionManager>
      reconstruction_managers_;
};
}  // namespace colmap
#endif