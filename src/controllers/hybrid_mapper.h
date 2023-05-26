#ifndef COLMAP_SRC_CONTROLLERS_HYBRID_MAPPER_H_
#define COLMAP_SRC_CONTROLLERS_HYBRID_MAPPER_H_

#include "base/scene_clustering.h"
#include "controllers/incremental_mapper.h"
#include "sfm/incremental_mapper.h"
#include "sfm/hybrid_mapper.h"
#include "util/threading.h"

namespace colmap {

class HybridMapperController : public Thread {
 public:
  struct Options {
    // The maximum number of trials to initialize a cluster.
    int init_num_trials = 10;

    // The number of workers used to reconstruct clusters in parallel.
    int num_workers = -1;

    bool Check() const;
  };
  HybridMapperController(const Options& options,
                         const SceneClustering::Options& clustering_options,
                         const IncrementalMapperOptions& mapper_options,
                         const std::string& image_path,
                         const std::string& database_path,
                         ReconstructionManager* reconstruction_manager);

 private:
  void Run() override;
  bool LoadDatabase();

  const Options options_;
  const SceneClustering::Options clustering_options_;
  const IncrementalMapperOptions mapper_options_;
  const std::string image_path_;
  const std::string database_path_;
  ReconstructionManager* reconstruction_manager_;
  DatabaseCache database_cache_;
};

}  // namespace colmap

#endif  // COLMAP_SRC_CONTROLLERS_HIERARCHICAL_MAPPER_GLOBAL_H_