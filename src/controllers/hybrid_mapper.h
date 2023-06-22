#ifndef COLMAP_SRC_CONTROLLERS_HYBRID_MAPPER_H_
#define COLMAP_SRC_CONTROLLERS_HYBRID_MAPPER_H_

#include "base/scene_clustering.h"
#include "controllers/incremental_mapper.h"
#include "sfm/hybrid_mapper.h"
#include "sfm/incremental_mapper.h"
#include "util/threading.h"

namespace colmap {

class HybridMapperController : public Thread {
 public:
  struct Options {
    // The path to the image folder which are used as input.
    std::string image_path;

    // The path to the database file which is used as input.
    std::string database_path;

    // The number of workers used to reconstruct clusters in parallel.
    int num_workers = -1;

    // The maxinum number of weak area revists.
    size_t max_num_weak_area_revisit = 2;

    // The maximum number of images for weak area revisit.
    size_t re_max_num_images = 30;

    // How large the radius is when selecting a weak area to revisit.
    double re_max_distance = 2.5;

    // The multiplier factor for the relative pose term in pose graph
    // optimization.
    double pgo_rel_pose_multi = 1.0;

    // The multiplier factor for the absolute pose prior term in pose graph
    // optimization.
    double pgo_abs_pose_multi = 0.1;

    // The multiplier factor for the motion smoothness term in pose graph
    // optimization.
    double pgo_smooth_multi = 100.0;

    HybridMapper::Options Mapper() const;

    bool Check() const;
  };
  HybridMapperController(const Options& options,
                         const SceneClustering::Options& clustering_options,
                         const IncrementalMapperOptions& mapper_options,
                         ReconstructionManager* reconstruction_manager);

 private:
  void Run() override;
  bool LoadDatabase();

  const Options options_;
  const SceneClustering::Options clustering_options_;
  const IncrementalMapperOptions mapper_options_;
  ReconstructionManager* reconstruction_manager_;
  Database database_;
  DatabaseCache database_cache_;
};

}  // namespace colmap

#endif  // COLMAP_SRC_CONTROLLERS_HIERARCHICAL_MAPPER_GLOBAL_H_