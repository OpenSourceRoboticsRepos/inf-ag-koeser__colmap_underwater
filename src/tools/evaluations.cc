#include <iostream>

#include "base/database.h"
#include "base/database_cache.h"
#include "base/reconstruction.h"
#include "base/pose.h"
#include "util/misc.h"
#include "util/math.h"

using namespace colmap;

int main(int argc, char* argv[]) {
  if (false) {
    const std::string recon_path =
        "/data2/mshe/omv_src/colmap-project/dataset/"
        "auv_mapping_paper_evaluation/Anton_131/result/sift_default/"
        "default_colmap/sparse/0";
    const std::string ref_pos_path =
        "/data2/mshe/omv_src/colmap-project/dataset/"
        "auv_mapping_paper_evaluation/Anton_131/result/sift_default/"
        "default_colmap/ref_positions.txt";
    const std::string database_path =
        "/data2/mshe/omv_src/colmap-project/dataset/"
        "auv_mapping_paper_evaluation/Anton_131/result/sift_default/"
        "database.db";

    Database database(database_path);
    DatabaseCache database_cache;
    database_cache.Load(database, 15, true, {});

    Reconstruction recon;
    recon.Read(recon_path);

    const std::vector<image_t>& reg_image_ids = recon.RegImageIds();

    std::ofstream file(ref_pos_path, std::ios_base::out);

    for (const image_t image_id : reg_image_ids) {
      const Image& image = database_cache.Image(image_id);

      const Eigen::Vector4d& qvec_prior = image.QvecPrior();
      const Eigen::Vector3d& tvec_prior = image.TvecPrior();

      const Eigen::Vector3d pos_prior =
          ProjectionCenterFromPose(qvec_prior, tvec_prior);

      file << image.Name() << " " << pos_prior(0) << " " << pos_prior(1) << " "
           << pos_prior(2) << std::endl;
    }

    file.close();
  }
  if (true) {
    // Evaluate position errors between the given reconstruction with the
    // database.
    const std::string database_path =
        "/data2/mshe/omv_src/colmap-project/dataset/"
        "auv_mapping_paper_evaluation/Anton_131/result/sift_default/"
        "database.db";
    const std::string recon_path =
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/Anton_131/result/sift_default/hybrid_sfm/sparse/0/";

    const Eigen::Vector4d qvec_c2p(0.722767, 0.00166579, -0.0164141,   0.690895);
    const Eigen::Vector3d tvec_c2p(0.1147, -0.0719943, 1.19599);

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

      ConcatenatePoses(qvec_w2p, tvec_w2p, qvec_p2c, tvec_p2c, &qvec_prior_w2c, &tvec_prior_w2c);
      
      const Eigen::Vector4d& qvec_w2c = image.Qvec();
      const Eigen::Vector3d& tvec_w2c = image.Tvec();

      const Eigen::Vector3d pos_prior = ProjectionCenterFromPose(qvec_prior_w2c, tvec_prior_w2c);
      const Eigen::Vector3d pos = ProjectionCenterFromPose(qvec_w2c, tvec_w2c);

      const double dist = (pos - pos_prior).norm();
      errors.push_back(dist * dist);
    }

    double rmse = sqrt(Mean(errors));
    std::cout << "RMSE of ATE error between reconstruction and navigation: " << rmse << std::endl;
  }
  return true;
}