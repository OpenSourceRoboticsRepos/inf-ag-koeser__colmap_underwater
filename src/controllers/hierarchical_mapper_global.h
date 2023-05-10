#ifndef COLMAP_SRC_CONTROLLERS_HIERARCHICAL_MAPPER_GLOBAL_H_
#define COLMAP_SRC_CONTROLLERS_HIERARCHICAL_MAPPER_GLOBAL_H_

#include "base/scene_clustering.h"
#include "controllers/hierarchical_mapper.h"
#include "controllers/incremental_mapper.h"
#include "sfm/incremental_mapper.h"
#include "util/threading.h"

namespace colmap {

class HierarchicalMapperGlobalController : public Thread {
 public:
  struct Options {
    // The path to the image folder which are used as input.
    std::string image_path;

    // The path to the database file which is used as input.
    std::string database_path;

    // The maximum number of trials to initialize a cluster.
    int init_num_trials = 10;

    // The number of workers used to reconstruct clusters in parallel.
    int num_workers = -1;

    bool Check() const;
  };
  HierarchicalMapperGlobalController(
      const Options& options,
      const SceneClustering::Options& clustering_options,
      const IncrementalMapperOptions& mapper_options,
      ReconstructionManager* reconstruction_manager);

 private:
  void Run() override;
  bool LoadDatabase();
  void InitializeReconstruction();
  void EstimateGlobalPoseGraph(const std::vector<Reconstruction*>& reconstructions);

  const Options options_;
  const SceneClustering::Options clustering_options_;
  const IncrementalMapperOptions mapper_options_;
  ReconstructionManager* reconstruction_manager_;
  DatabaseCache database_cache_;
};

}  // namespace colmap

#endif  // COLMAP_SRC_CONTROLLERS_HIERARCHICAL_MAPPER_GLOBAL_H_