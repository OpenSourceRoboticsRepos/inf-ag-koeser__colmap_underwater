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
    const std::string database_path =
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/Luise_258/result/sift_default/database.db";
    const std::string recon_path =
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/Luise_258/result/sift_default/colmap_expert/sparse/0/";
    const std::string ref_pos_path =
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/Luise_258/result/sift_default/colmap_expert/ref_positions.txt";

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
  if (false) {
    bool align = true;

    // Evaluate position errors between the given reconstruction with the
    // database.
    const std::string database_path =
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/Luise_258/result/sift_default/database.db";
    const std::string recon_path =
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/Luise_258/result/sift_default/incremental_sfm_wtih_nav/sparse/0/";
    // Sonne
    // const Eigen::Vector4d qvec_c2p(0.711356, -0.00213023, 0.000952777, 0.702828);
    // const Eigen::Vector3d tvec_c2p(-0.992284, 0.00769469, 0.000267698);

    // Anton 248
    // const Eigen::Vector4d qvec_c2p(0.701907, 0.00164981, -0.0127812, 0.712152); 
    // const Eigen::Vector3d tvec_c2p(0.244342, -0.0150547, 0.862312);

    // Anton131
    // const Eigen::Vector4d qvec_c2p(0.716153, 0.000502198, -0.0153616, 0.697774);
    // const Eigen::Vector3d tvec_c2p(0.109142, -0.0665987, 1.18781);

    // Anton116
    // const Eigen::Vector4d qvec_c2p(0.711987, -0.00218027, -0.00757204,  0.702149);
    // const Eigen::Vector3d tvec_c2p(0.347714, 0.0330715, -0.529309);
    
    // Luise 258
    const Eigen::Vector4d qvec_c2p(0.711987, -0.00218027, -0.00757204,  0.702149);
    const Eigen::Vector3d tvec_c2p(0.347714, 0.0330715, -0.529309);
    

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
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/Luise_258/result/database.db";

    const std::string output_path =
        "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/Luise_258/result/sift_default/direct_triangulation/init/";

    const Eigen::Vector4d qvec_c2p(0.711987, -0.00218027, -0.00757204, 0.702149);
    const Eigen::Vector3d tvec_c2p(0.347714, 0.0330715, -0.529309);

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

  if(true){
    // This is to calculate the area of the map from the reconstruction results.
    const std::string recon_path = "/data2/mshe/omv_src/colmap-project/dataset/auv_mapping_paper_evaluation/SO242-1_102_AUV13/result/sift_default/hybrid_sfm_abs_0.01_final/sparse/0/";

    // Luise 258
    // image_t top_left_id = 476;
    // image_t top_right_id = 351;
    // image_t bottom_left_id = 158;

    // Anton 116
    // image_t top_left_id = 5641;
    // image_t top_right_id = 26;
    // image_t bottom_left_id = 5503;

    // Anton 131
    // image_t top_left_id = 45;
    // image_t top_right_id = 219;
    // image_t bottom_left_id = 2532;

    // Anton 246
    image_t top_left_id = 10177;
    image_t top_right_id = 10496;
    image_t bottom_left_id = 2;

    Reconstruction recon;
    recon.Read(recon_path);
    const Eigen::Vector3d& top_left_pos = recon.Image(top_left_id).ProjectionCenter();
    const Eigen::Vector3d& top_right_pos = recon.Image(top_right_id).ProjectionCenter();
    const Eigen::Vector3d& bottom_left_pos = recon.Image(bottom_left_id).ProjectionCenter();

    const double width = (top_right_pos - top_left_pos).norm();
    const double height = (top_left_pos - bottom_left_pos).norm();

    std::cout << "W: " << width << " [m], H: " << height << " [m], Area: " << width * height << " [square meters]" << std::endl;
  }
  return true;
}