#include "hybrid_mapper.h"

#include "base/pose.h"

namespace colmap {

HybridMapper::HybridMapper(const DatabaseCache* database_cache)
    : database_cache_(database_cache),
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
}

}  // namespace colmap