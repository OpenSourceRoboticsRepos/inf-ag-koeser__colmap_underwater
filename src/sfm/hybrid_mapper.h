#ifndef COLMAP_SRC_SFM_HYBRID_MAPPER_H_
#define COLMAP_SRC_SFM_HYBRID_MAPPER_H_

#include "base/database.h"
#include "base/database_cache.h"
#include "base/reconstruction.h"
#include "base/scene_clustering.h"

namespace colmap {
class HybridMapper {
 public:
  explicit HybridMapper(const DatabaseCache* database_cache);

  void BeginReconstruction(Reconstruction* reconstruction);

  void PartitionScene(const SceneClustering::Options& clustering_options,
                      const Database& database);

 private:
  // Clasas that holds all necessary data from database in memory.
  const DatabaseCache* database_cache_;

  // Class that holds data of the reconstruction.
  Reconstruction* reconstruction_;

  std::unique_ptr<SceneClustering> scene_clustering_;
};
}  // namespace colmap
#endif