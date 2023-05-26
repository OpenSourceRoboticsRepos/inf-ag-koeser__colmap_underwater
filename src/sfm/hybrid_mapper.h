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
  explicit HybridMapper(const DatabaseCache* database_cache,
                        const std::string& database_path,
                        const std::string& image_path);

  void BeginReconstruction(Reconstruction* reconstruction);

  void PartitionScene(const SceneClustering::Options& clustering_options,
                      const Database& database);

  void ReconstructClusters(const IncrementalMapperOptions& mapper_options,
                           const int num_workers, const int init_num_trials);

 private:
  void ReconstructCluster(const IncrementalMapperOptions& mapper_options,
                          const std::vector<image_t>& image_ids,
                          ReconstructionManager* reconstruction_manager,
                          const int init_num_trails,
                          const int num_threads_per_worker);

  // Clasas that holds all necessary data from database in memory.
  const DatabaseCache* database_cache_;

  const std::string database_path_;
  const std::string image_path_;

  // Class that holds data of the reconstruction.
  Reconstruction* reconstruction_;

  std::unique_ptr<SceneClustering> scene_clustering_;

  std::unordered_map<image_t, std::string> image_id_to_name_;
};
}  // namespace colmap
#endif