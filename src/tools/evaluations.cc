#include <iostream>

#include "base/database.h"
#include "base/database_cache.h"
#include "base/pose.h"
#include "base/reconstruction.h"
#include "util/math.h"
#include "util/misc.h"

using namespace colmap;

int main(int argc, char* argv[]) {
  if (false) {
    // This is to create a reference trajectory file for aligning the sparse
    // reconstruction created by COLMAP without navigation
    const std::string recon_path =
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/Luise_258/result/sift_default/colmap_default/sparse/0/";
    const std::string ref_pos_path =
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/Luise_258/result/sift_default/colmap_default/ref_positions.txt";
    const std::string database_path =
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/Luise_258/result/sift_default/database.db";

    Database database(database_path);
    DatabaseCache database_cache;
    database_cache.Load(database, 15, true, {});

    Reconstruction recon;
    recon.Read(recon_path);

    const std::vector<image_t>& reg_image_ids = recon.RegImageIds();

    std::ofstream file(ref_pos_path, std::ios_base::out);

    for (const image_t image_id : reg_image_ids) {
      const Image& image = database_cache.Image(image_id);

      const Eigen::Vector4d& qvec_w2p = image.QvecPrior();
      const Eigen::Vector3d& tvec_w2p = image.TvecPrior();

      const Eigen::Vector3d pos_prior =
          ProjectionCenterFromPose(qvec_w2p, tvec_w2p);

      file << image.Name() << " " << pos_prior(0) << " " << pos_prior(1) << " "
           << pos_prior(2) << std::endl;
    }

    file.close();
  }
  if (true) {
    bool align = true;

    // Evaluate position errors between the given reconstruction with the
    // database.
    const std::string database_path =
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/SO242-1_102_AUV13/result/sift_default/database.db";
    const std::string recon_path =
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/SO242-1_102_AUV13/result/sift_default/hybrid_sfm_abs_0.01/sparse/0/";

    const Eigen::Vector4d qvec_c2p(0.711356, -0.00213023, 0.000952777, 0.702828);
    const Eigen::Vector3d tvec_c2p(-0.992284, 0.00769469, 0.000267698);

    // Anton 248
    // const Eigen::Vector4d qvec_c2p(0.714768, -0.000529979, -0.014816,
    // 0.699204); const Eigen::Vector3d tvec_c2p(0.0218732,
    // -0.0400355, 1.07331);

    Eigen::Vector4d qvec_p2c;
    Eigen::Vector3d tvec_p2c;
    InvertPose(qvec_c2p, tvec_c2p, &qvec_p2c, &tvec_p2c);

    Database database(database_path);
    DatabaseCache database_cache;
    database_cache.Load(database, 15, true, {});

    Reconstruction recon;
    recon.Read(recon_path);

    const std::vector<image_t>& reg_image_ids = recon.RegImageIds();

    std::vector<double> errors;

    for (const image_t image_id : reg_image_ids) {
      const Image& image_db = database_cache.Image(image_id);
      const Image& image = recon.Image(image_id);
      const Eigen::Vector4d& qvec_w2p = image_db.QvecPrior();
      const Eigen::Vector3d& tvec_w2p = image_db.TvecPrior();

      Eigen::Vector4d qvec_prior_w2c;
      Eigen::Vector3d tvec_prior_w2c;

      ConcatenatePoses(qvec_w2p, tvec_w2p, qvec_p2c, tvec_p2c, &qvec_prior_w2c,
                       &tvec_prior_w2c);

      const Eigen::Vector4d& qvec_w2c = image.Qvec();
      const Eigen::Vector3d& tvec_w2c = image.Tvec();

      Eigen::Vector3d pos_prior;
      if (align) {
        pos_prior = ProjectionCenterFromPose(qvec_prior_w2c, tvec_prior_w2c);
      } else {
        pos_prior = ProjectionCenterFromPose(qvec_w2p, tvec_w2p);
      }

      const Eigen::Vector3d pos = ProjectionCenterFromPose(qvec_w2c, tvec_w2c);

      const double dist = (pos - pos_prior).norm();
      errors.push_back(dist * dist);
    }

    double rmse = sqrt(Mean(errors));
    std::cout << "RMSE of ATE error between reconstruction and navigation: "
              << rmse << std::endl;
  }

  if (false) {
    // This is to create a reconstruction using poses directly from the
    // navigation.
    const std::string database_path =
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/SO242-1_102_AUV13/result/sift_default/database.db";

    const std::string output_path =
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/SO242-1_102_AUV13/result/sift_default/direct_triangulation/";

    const Eigen::Vector4d qvec_c2p(0.711356, -0.00213023, 0.000952777, 0.702828);
    const Eigen::Vector3d tvec_c2p(-0.992284, 0.00769469, 0.000267698);

    Eigen::Vector4d qvec_p2c;
    Eigen::Vector3d tvec_p2c;
    InvertPose(qvec_c2p, tvec_c2p, &qvec_p2c, &tvec_p2c);

    Database database(database_path);
    DatabaseCache database_cache;
    database_cache.Load(database, 15, true, {});
    Reconstruction recon;
    recon.Load(database_cache);
    recon.SetUp(&database_cache.CorrespondenceGraph());

    // Initialize all camera poses as their pose priors.
    for (const auto& image_el : recon.Images()) {
      Image& image = recon.Image(image_el.first);
      Eigen::Vector4d qvec_w2c;
      Eigen::Vector3d tvec_w2c;
      ConcatenatePoses(image.QvecPrior(), image.TvecPrior(), qvec_p2c, tvec_p2c,
                       &qvec_w2c, &tvec_w2c);
      image.SetQvec(qvec_w2c);
      image.SetTvec(tvec_w2c);

      recon.RegisterImage(image_el.first);
    }

    recon.Write(output_path);
    recon.TearDown();
  }
  return true;
}