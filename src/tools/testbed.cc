#include <iostream>

#include <Eigen/Dense>

#include "base/covariance_transform.h"
#include "base/database_cache.h"
#include "base/pose.h"
#include "base/reconstruction.h"
#include "optim/pose_graph_optimizer.h"
#include "sfm/incremental_mapper.h"
#include "util/math.h"
#include "util/misc.h"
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

  if (false) {
    const std::string recon_path =
        "/data2/mshe/omv_src/colmap-project/dataset/AL548_003_Anton_mission116/"
        "subset/result/hybrid_sfm/sparse/0/";
    const std::string database_path =
        "/data2/mshe/omv_src/colmap-project/dataset/AL548_003_Anton_mission116/"
        "subset/result/database.db";

    Reconstruction recon;
    recon.Read(recon_path);

    Database database(database_path);
    DatabaseCache database_cache;
    database_cache.Load(database, 15, true, {});
    IncrementalMapper mapper(&database_cache);

    mapper.BeginReconstruction(&recon);

    const auto& image_pair_stats = recon.ImagePairs();

    std::unordered_map<image_pair_t, size_t> upgraded_image_pair_stats;

    for (const auto& image_pair : image_pair_stats) {
      upgraded_image_pair_stats.emplace(image_pair.first, 0);
    }

    const std::vector<image_t>& reg_image_ids = recon.RegImageIds();

    // for (const image_t image_id : reg_image_ids) {
    //   const Image& image = recon.Image(image_id);

    //   for (const Point2D& point2D : image.Points2D()) {
    //     if (point2D.HasPoint3D()) {
    //       const Point3D& point3D = recon.Point3D(point2D.Point3DId());
    //       for (const auto& track_elem : point3D.Track().Elements()) {
    //         // Only count the shared observation once (not twice forward and
    //         // backward).
    //         if (image_id != track_elem.image_id &&
    //             image_id < track_elem.image_id) {
    //           const image_pair_t pair_id =
    //               Database::ImagePairToPairId(image_id, track_elem.image_id);
    //           upgraded_image_pair_stats[pair_id] += 1;
    //         }
    //       }
    //     }
    //   }
    // }

    const CorrespondenceGraph& correspondence_graph =
        database_cache.CorrespondenceGraph();
    for (const auto image_id : reg_image_ids) {
      const Image& image = recon.Image(image_id);

      for (point2D_t point2D_idx = 0; point2D_idx < image.NumPoints2D();
           ++point2D_idx) {
        if (image.Point2D(point2D_idx).HasPoint3D()) {
          const Point2D& point2D = image.Point2D(point2D_idx);
          const std::vector<CorrespondenceGraph::Correspondence>& corrs =
              correspondence_graph.FindCorrespondences(image_id, point2D_idx);

          for (const auto& corr : corrs) {
            class Image& corr_image = recon.Image(corr.image_id);
            const Point2D& corr_point2D = corr_image.Point2D(corr.point2D_idx);
            // corr_image.IncrementCorrespondenceHasPoint3D(corr.point2D_idx);
            //
            // corr_image.IncrementCorrespondenceHasPoint3D(corr.point2D_idx);
            //  Update number of shared 3D points between image pairs and make
            //  sure to only count the correspondences once (not twice forward
            //  and backward).
            if (point2D.Point3DId() == corr_point2D.Point3DId() &&
                (false || image_id < corr.image_id)) {
              const image_pair_t pair_id =
                  Database::ImagePairToPairId(image_id, corr.image_id);
              upgraded_image_pair_stats[pair_id] += 1;
            }
          }
        }
      }
    }

    for (const auto& image_pair : image_pair_stats) {
      if (upgraded_image_pair_stats.count(image_pair.first) == 0) {
        std::cout << "I don't have this pair!" << std::endl;
      } else {
        std::cout << "Original: total " << image_pair.second.num_total_corrs
                  << " , tri " << image_pair.second.num_tri_corrs << " -- my: "
                  << upgraded_image_pair_stats.at(image_pair.first)
                  << std::endl;
      }
    }

    // for(const auto& image_pair: upgraded_image_pair_stats){
    //   std::cout << "Total: " << image_pair.second << std::endl;
    // }
  }

  if (false) {
    const std::string database_path =
        "/data2/mshe/omv_src/colmap-project/dataset/seagrass_data/Anton_131/"
        "reconstruction/result/database.db";
    const std::string output_path =
        "/data2/mshe/omv_src/colmap-project/dataset/seagrass_data/Anton_131/"
        "reconstruction/result/debug";
    Reconstruction recon;
    const Eigen::Vector4d qvec_c2p(0.722767, 0.00166579, -0.0164141, 0.690895);
    const Eigen::Vector3d tvec_c2p(0.1147, -0.0719943, 1.19599);

    recon.QvecCameraToPrior() = qvec_c2p;
    recon.TvecCameraToPrior() = tvec_c2p;

    Database database(database_path);
    DatabaseCache database_cache;
    database_cache.Load(database, 15, false, {});
    recon.Load(database_cache);
    recon.SetUp(&database_cache.CorrespondenceGraph());

    // Initialize all camera poses as their pose priors.
    for (const auto& image_el : recon.Images()) {
      Image& image = recon.Image(image_el.first);
      Eigen::Vector4d qvec_p2c, qvec_w2c;
      Eigen::Vector3d tvec_p2c, tvec_w2c;
      InvertPose(recon.QvecCameraToPrior(), recon.TvecCameraToPrior(),
                 &qvec_p2c, &tvec_p2c);
      ConcatenatePoses(image.QvecPrior(), image.TvecPrior(), qvec_p2c, tvec_p2c,
                       &qvec_w2c, &tvec_w2c);
      image.SetQvec(qvec_w2c);
      image.SetTvec(tvec_w2c);

      recon.RegisterImage(image_el.first);
    }

    PoseGraphOptimizer pgo_optim(&recon);
    Eigen::Matrix6d information = Eigen::Matrix6d::Identity();

    const std::vector<image_t>& reg_image_ids = recon.RegImageIds();
    Eigen::Vector4d qvec_p2c;
    Eigen::Vector3d tvec_p2c;
    InvertPose(recon.QvecCameraToPrior(), recon.TvecCameraToPrior(), &qvec_p2c,
               &tvec_p2c);

    size_t num_abs = 0;
    size_t num_smooth = 0;

    for (const image_t image_id : reg_image_ids) {
      Image& image = recon.Image(image_id);

      Eigen::Vector4d qvec_measured;
      Eigen::Vector3d tvec_measured;
      ConcatenatePoses(image.QvecPrior(), image.TvecPrior(), qvec_p2c, tvec_p2c,
                       &qvec_measured, &tvec_measured);
      pgo_optim.AddAbsolutePose(image_id, qvec_measured, tvec_measured,
                                information, nullptr);
      num_abs++;
    }

    // Sort input images by their names.
    std::vector<image_t> ordered_image_ids = reg_image_ids;
    std::sort(ordered_image_ids.begin(), ordered_image_ids.end(),
              [&](const image_t image_id1, const image_t image_id2) {
                const Image& image1 = recon.Image(image_id1);
                const Image& image2 = recon.Image(image_id2);
                return image1.Name() < image2.Name();
              });

    // for (size_t i = 0; i < ordered_image_ids.size(); i++) {
    //   std::cout << "Image id: " << ordered_image_ids[i] << " -- "
    //             << recon.Image(ordered_image_ids[i]).Name() << std::endl;
    // }

    std::cout << "Number of registered images: " << reg_image_ids.size()
              << std::endl;

    std::unordered_set<image_t> weak_image_ids = {2943, 2938, 1797, 1799, 1801};
    for (const image_t image_id : weak_image_ids) {
      // Look for its previous image and its next image.
      size_t pos = 0;
      for (size_t i = 0; i < ordered_image_ids.size(); i++) {
        if (ordered_image_ids[i] == image_id) {
          pos = i;
          break;
        }
      }
      if (pos == 0) {
        // The first image in the list.
        image_t image_id_next = ordered_image_ids[pos + 1];

        const Image& image = recon.Image(image_id);
        const Image& image_next = recon.Image(image_id_next);

        Eigen::Vector4d qvec_w2c, qvec_w2c_next;
        Eigen::Vector3d tvec_w2c, tvec_w2c_next;
        const Eigen::Vector4d& qvec_w2p = image.QvecPrior();
        const Eigen::Vector3d& tvec_w2p = image.TvecPrior();

        ConcatenatePoses(qvec_w2p, tvec_w2p, qvec_p2c, tvec_p2c, &qvec_w2c,
                         &tvec_w2c);

        const Eigen::Vector4d& qvec_w2p_next = image_next.QvecPrior();
        const Eigen::Vector3d& tvec_w2p_next = image_next.TvecPrior();

        ConcatenatePoses(qvec_w2p_next, tvec_w2p_next, qvec_p2c, tvec_p2c,
                         &qvec_w2c_next, &tvec_w2c_next);

        Eigen::Vector4d qvec_measured;
        Eigen::Vector3d tvec_measured;
        ComputeRelativePose(qvec_w2c, tvec_w2c, qvec_w2c_next, tvec_w2c_next,
                            &qvec_measured, &tvec_measured);
        pgo_optim.AddRelativePose(image_id, image_id_next, qvec_measured,
                                  tvec_measured, information, nullptr);
      } else if (pos == ordered_image_ids.size() - 1) {
        // The last image in the list.
        image_t image_id_prev = ordered_image_ids[pos - 1];

        const Image& image_prev = recon.Image(image_id_prev);
        const Image& image = recon.Image(image_id);

        Eigen::Vector4d qvec_w2c_prev, qvec_w2c;
        Eigen::Vector3d tvec_w2c_prev, tvec_w2c;

        const Eigen::Vector4d& qvec_w2p_prev = image_prev.QvecPrior();
        const Eigen::Vector3d& tvec_w2p_prev = image_prev.TvecPrior();
        ConcatenatePoses(qvec_w2p_prev, tvec_w2p_prev, qvec_p2c, tvec_p2c,
                         &qvec_w2c_prev, &tvec_w2c_prev);

        const Eigen::Vector4d& qvec_w2p = image.QvecPrior();
        const Eigen::Vector3d& tvec_w2p = image.TvecPrior();
        ConcatenatePoses(qvec_w2p, tvec_w2p, qvec_p2c, tvec_p2c, &qvec_w2c,
                         &tvec_w2c);

        Eigen::Vector4d qvec_measured;
        Eigen::Vector3d tvec_measured;
        ComputeRelativePose(qvec_w2c_prev, tvec_w2c_prev, qvec_w2c, tvec_w2c,
                            &qvec_measured, &tvec_measured);
        pgo_optim.AddRelativePose(image_id_prev, image_id, qvec_measured,
                                  tvec_measured, information, nullptr);
      } else {
        image_t image_id_prev = ordered_image_ids[pos - 1];
        image_t image_id_next = ordered_image_ids[pos + 1];

        const Image& image_prev = recon.Image(image_id_prev);
        const Image& image = recon.Image(image_id);
        const Image& image_next = recon.Image(image_id_next);

        Eigen::Vector4d qvec_w2c_prev, qvec_w2c, qvec_w2c_next;
        Eigen::Vector3d tvec_w2c_prev, tvec_w2c, tvec_w2c_next;

        const Eigen::Vector4d& qvec_w2p_prev = image_prev.QvecPrior();
        const Eigen::Vector3d& tvec_w2p_prev = image_prev.TvecPrior();
        const Eigen::Vector4d& qvec_w2p = image.QvecPrior();
        const Eigen::Vector3d& tvec_w2p = image.TvecPrior();
        const Eigen::Vector4d& qvec_w2p_next = image_next.QvecPrior();
        const Eigen::Vector3d& tvec_w2p_next = image_next.TvecPrior();

        ConcatenatePoses(qvec_w2p_prev, tvec_w2p_prev, qvec_p2c, tvec_p2c,
                         &qvec_w2c_prev, &tvec_w2c_prev);
        ConcatenatePoses(qvec_w2p, tvec_w2p, qvec_p2c, tvec_p2c, &qvec_w2c,
                         &tvec_w2c);
        ConcatenatePoses(qvec_w2p_next, tvec_w2p_next, qvec_p2c, tvec_p2c,
                         &qvec_w2c_next, &tvec_w2c_next);

        Eigen::Vector4d qvec_measured_prev;
        Eigen::Vector3d tvec_measured_prev;
        Eigen::Vector4d qvec_measured_next;
        Eigen::Vector3d tvec_measured_next;

        ComputeRelativePose(qvec_w2c_prev, tvec_w2c_prev, qvec_w2c, tvec_w2c,
                            &qvec_measured_prev, &tvec_measured_prev);
        ComputeRelativePose(qvec_w2c, tvec_w2c, qvec_w2c_next, tvec_w2c_next,
                            &qvec_measured_next, &tvec_measured_next);

        pgo_optim.AddRelativePose(image_id_prev, image_id, qvec_measured_prev,
                                  tvec_measured_prev, information, nullptr);
        pgo_optim.AddRelativePose(image_id, image_id_next, qvec_measured_next,
                                  tvec_measured_next, information, nullptr);

        // And additionally add smooth motion term.
        pgo_optim.AddSmoothMotion(image_id_prev, image_id, image_id_next,
                                  information, nullptr);
        num_smooth++;
      }
    }
    pgo_optim.Solve();

    recon.Write(output_path);
  }

  if(false){
    Eigen::Vector4d qvec(1.0, 0.0, 0.0, 0.0);
    Eigen::Vector3d tvec(0.0, 0.0, 0.0);

    Eigen::Vector3d point(0.0, 0.0, 2.5);

    Camera camera;
    camera.SetWidth(1000);
    camera.SetHeight(1000);
    camera.SetModelIdFromName("SIMPLE_PINHOLE");
    camera.SetParams({1000.0, 500.0, 500.0});

    Eigen::Vector3d point_local = QuaternionRotatePoint(qvec, point);
    point_local += tvec;

    Eigen::Vector2d proj = camera.WorldToImage(Eigen::Vector2d(point_local[0] / point_local[2], point_local[1] / point_local[2]));

    std::cout << "proj: " << proj.transpose() << std::endl;

    Eigen::Vector4d qvec_new(0.76, 0.0, 0.003, 0.0);
    qvec_new.normalize();
    Eigen::Vector3d tvec_new(-2.5, 3.0, 2.4);

    Eigen::Vector4d qvec_new_inv;
    Eigen::Vector3d tvec_new_inv;
    InvertPose(qvec_new, tvec_new, &qvec_new_inv, &tvec_new_inv);

    Eigen::Vector4d qvec_update;
    Eigen::Vector3d tvec_update;

    ConcatenatePoses(qvec_new_inv, tvec_new_inv, qvec, tvec, &qvec_update, &tvec_update);

    Eigen::Vector3d point_new = QuaternionRotatePoint(qvec_update, point);
    point_new += tvec_update;

    point_local = QuaternionRotatePoint(qvec_new, point);
    point_local += tvec_new;

    proj = camera.WorldToImage(Eigen::Vector2d(point_local[0] / point_local[2], point_local[1] / point_local[2]));

    std::cout << "proj new: " << proj.transpose() << std::endl;
  }

  if(false){
    std::string recon_path = "/data2/mshe/omv_src/colmap-project/dataset/AL548_003_Anton_mission116/subset/result/hybrid_sfm_no_revisit/sparse/0/";

    Reconstruction recon;
    recon.Read(recon_path);

    recon.OverwriteReprojectionErrors();

    recon.Write("/data2/mshe/omv_src/colmap-project/dataset/AL548_003_Anton_mission116/subset/result/hybrid_sfm_no_revisit/sparse/out/");

  }

  if(true){
    image_t image_id1 = 10;
    image_t image_id2 = 999;
    image_pair_t pair_id = Database::ImagePairToPairId(image_id1, image_id2);
    image_pair_t pair_id_reverse = Database::ImagePairToPairId(image_id2, image_id1);

    std::cout << "pair id: " << pair_id << std::endl;
    std::cout << "pair id reverse: " << pair_id_reverse << std::endl;

    image_t image_id1_back;
    image_t image_id2_back;
    Database::PairIdToImagePair(pair_id, &image_id2_back, &image_id1_back);

    std::cout << "image pair id back: " << image_id1_back << " -- " << image_id2_back << std::endl;
  }
  return true;
}