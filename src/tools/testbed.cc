#include <iostream>

#include <Eigen/Dense>

#include "base/covariance_transform.h"
#include "base/database_cache.h"
#include "base/pose.h"
#include "base/reconstruction.h"
#include "util/math.h"
#include "util/pose_prior_utils.h"

using namespace colmap;

int main(int argc, char* argv[]) {
  if (false) {
    Eigen::Vector4d qvec(1.0, 0.0, 0.0, 0.0);
    Eigen::Vector3d tvec(0.0, 0.0, 0.0);

    Eigen::Matrix7d cov = Eigen::Matrix7d::Identity();

    Eigen::Vector4d qvec_rel(1.0, 0.0, 0.0, 0.0);
    Eigen::Vector3d tvec_rel(0.0, 0.0, 0.0);

    Eigen::Matrix7d cov_rel = Eigen::Matrix7d::Identity();
    cov_rel *= 1e-20;

    Eigen::Vector4d qvec_res, qvec_ref;
    Eigen::Vector3d tvec_res, tvec_ref;

    Eigen::Matrix7d cov_res;
    ConcatenatePoses(qvec, tvec, qvec_ref, tvec_rel, &qvec_ref, &tvec_ref);

    CovPoseTransform cov_pose_tform;
    cov_pose_tform.Transform(qvec, tvec, cov, qvec_rel, tvec_rel, cov_rel,
                             qvec_res, tvec_res, cov_res);

    std::cout << "Ref qvec: " << qvec_ref.transpose() << std::endl;
    std::cout << "Ref tvec: " << tvec_ref.transpose() << std::endl;

    std::cout << "Res qvec: " << qvec_res.transpose() << std::endl;
    std::cout << "Res tvec: " << tvec_res.transpose() << std::endl;

    std::cout << "Cov res: \n" << cov_res << std::endl;
  }

  if (false) {
    PosePrior pose_prior_utils;
    Eigen::Vector4d qvec_w2p;
    Eigen::Vector3d tvec_w2p;
    Eigen::Matrix7d cov_w2p;
    pose_prior_utils.Read(
        "/media/mshe/DATA1/mshe/MyFile/GEOMAR/projects/omv_src/colmap-project/"
        "dataset/new_auv_sets/Luise_258/reconstruction/csv_raw_subset/"
        "AL583_0078_GMR_CAM-78_20221027_131915.601.csv",
        &qvec_w2p, &tvec_w2p, &cov_w2p);

    std::cout << "qvec w2p: " << qvec_w2p.transpose() << std::endl;
    std::cout << "tvec w2p: " << tvec_w2p.transpose() << std::endl;

    std::cout << "cov:" << std::endl;
    std::cout << cov_w2p << std::endl;
    std::cout << "information:" << std::endl;
    std::cout << cov_w2p.inverse() << std::endl;
  }

  if (false) {
    const std::string chunk_path =
        "/data2/mshe/omv_src/colmap-project/dataset/new_auv_sets/Luise_258/"
        "reconstruction/reconstruction_final/experiment_final_original_color/"
        "for_david_light_calib/chunk_33/sparse/";
    const std::string database_path =
        "/data2/mshe/omv_src/colmap-project/dataset/new_auv_sets/Luise_258/"
        "reconstruction/reconstruction_final/database.db";
    const std::string output_path =
        "/data2/mshe/omv_src/colmap-project/dataset/new_auv_sets/Luise_258/"
        "reconstruction/reconstruction_final/experiment_final_original_color/"
        "for_david_light_calib/chunk_33/sparse_with_more_images/";
    const Eigen::Vector4d qvec_c2p(0.711987, -0.00218027, -0.00757204,
                                   0.702149);
    const Eigen::Vector3d tvec_c2p(0.347714, 0.0330715, -0.529309);

    Eigen::Vector4d qvec_p2c;
    Eigen::Vector3d tvec_p2c;

    InvertPose(qvec_c2p, tvec_c2p, &qvec_p2c, &tvec_p2c);

    Reconstruction recon;
    recon.ReadText(chunk_path);

    Database database(database_path);

    std::vector<Image> images = database.ReadAllImages();

    std::cout << "Current reconstruction chunk: " << std::endl;
    std::cout << "Number of registered images: " << recon.NumRegImages()
              << std::endl;

    // Extra images I want to manually add:
    std::vector<image_t> extra_image_ids = {27, 28, 29, 30, 31,
                                            32, 33, 34, 35, 36};

    for (const auto image_id : extra_image_ids) {
      Image image = database.ReadImage(image_id);
      std::cout << "Qvec prior: " << image.QvecPrior().transpose() << std::endl;
      std::cout << "Tvec prior: " << image.TvecPrior().transpose() << std::endl;

      const Eigen::Vector4d qvec_w2p = image.QvecPrior();
      const Eigen::Vector3d tvec_w2p = image.TvecPrior();

      Eigen::Vector4d qvec_w2c;
      Eigen::Vector3d tvec_w2c;

      ConcatenatePoses(qvec_w2p, tvec_w2p, qvec_p2c, tvec_p2c, &qvec_w2c,
                       &tvec_w2c);
      image.SetQvec(qvec_w2c);
      image.SetTvec(tvec_w2c);

      recon.AddImage(image);
      recon.RegisterImage(image.ImageId());
    }

    recon.WriteText(output_path);
  }

  if (false) {
    const std::string recon_path =
        "/data/MyFile/GEOMAR/projects/omv_src/colmap-project/dataset/"
        "new_auv_sets/Luise_258/reconstruction_subset/result/new_method/sparse/"
        "2";

    Reconstruction recon;
    recon.Read(recon_path);
  }

  if(true){
    // const std::string database_path = "/data/MyFile/GEOMAR/projects/omv_src/colmap-project/dataset/new_auv_sets/Luise_258/reconstruction_subset/result/database.db";
    // Database database(database_path);
    
    // std::vector<std::pair<image_t, image_t>> image_pairs;
    // std::vector<int> num_inliers;
    // database.ReadTwoViewGeometryNumInliers(&image_pairs, &num_inliers);

    // std::cout << "Image pair size: " << image_pairs.size() << std::endl;

    // DatabaseCache database_cache;
    // database_cache.Load(database, 15, false, {});

    // const CorrespondenceGraph& correspondence_graph = database_cache.CorrespondenceGraph();

    // std::cout << correspondence_graph.NumImagePairs() << std::endl;"

    std::unordered_map<image_t, size_t> test;

    test.at(10) += 1;

  }
  return true;
}