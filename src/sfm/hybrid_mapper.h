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
  struct Options {
    // The number of workers used to reconstruct clusters in parallel.
    int num_workers = -1;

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

    bool Check() const;
  };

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

  void ReconstructClusters(const Options& options);

  void ReconstructWeakArea(const Options& options);

  void ExtractViewGraphStats(
      const std::vector<const Reconstruction*>& reconstructions);

  void GlobalPoseGraphOptim(const Options& options);

  void UpdateSubReconstructions();

  void ReconstructInlierTracks(const Options& options);

  const std::unordered_map<const SceneClustering::Cluster*,
                           ReconstructionManager>&
  GetReconstructionManagers() const;
  std::unordered_map<const SceneClustering::Cluster*, ReconstructionManager>&
  GetReconstructionManagers();

  const std::unordered_map<image_pair_t, size_t>& UpgradedImagePairStats()
      const;
  const std::unordered_map<image_t, size_t>& NumRegistrations() const;

  void PrintViewGraphStats() const;

 protected:
  void ReconstructCluster(const IncrementalMapperOptions& mapper_options,
                          const std::vector<image_t>& image_ids,
                          ReconstructionManager* reconstruction_manager);

  bool TriangulateTrack(const IncrementalTriangulator::Options& tri_options,
                        const Track& track);

  std::unordered_map<image_t, std::vector<image_t>> FindLocalAreas(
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
  Database database_;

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