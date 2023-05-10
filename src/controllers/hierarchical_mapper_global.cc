#include "hierarchical_mapper_global.h"

#include "base/scene_clustering.h"
#include "optim/pose_graph_optimizer.h"
#include "util/misc.h"

namespace colmap {
bool HierarchicalMapperGlobalController::Options::Check() const {
  CHECK_OPTION_GT(init_num_trials, -1);
  CHECK_OPTION_GE(num_workers, -1);
  return true;
}

HierarchicalMapperGlobalController::HierarchicalMapperGlobalController(
    const Options& options, const SceneClustering::Options& clustering_options,
    const IncrementalMapperOptions& mapper_options,
    ReconstructionManager* reconstruction_manager)
    : options_(options),
      clustering_options_(clustering_options),
      mapper_options_(mapper_options),
      reconstruction_manager_(reconstruction_manager) {
  CHECK(options_.Check());
  CHECK(clustering_options_.Check());
  CHECK(mapper_options_.Check());
  CHECK_EQ(clustering_options_.branching, 2);
}

void HierarchicalMapperGlobalController::Run() {
  if (!LoadDatabase()) {
    return;
  }

  PrintHeading1("Partitioning the scene");

  //////////////////////////////////////////////////////////////////////////////
  // Cluster scene
  //////////////////////////////////////////////////////////////////////////////

  std::unordered_map<image_t, std::string> image_id_to_name;

  Database database(options_.database_path);

  std::cout << "Reading images..." << std::endl;
  const auto images = database.ReadAllImages();
  for (const auto& image : images) {
    image_id_to_name.emplace(image.ImageId(), image.Name());
  }

  SceneClustering scene_clustering =
      SceneClustering::Create(clustering_options_, database);

  auto leaf_clusters = scene_clustering.GetLeafClusters();

  size_t total_num_images = 0;
  for (size_t i = 0; i < leaf_clusters.size(); ++i) {
    total_num_images += leaf_clusters[i]->image_ids.size();
    std::cout << StringPrintf("  Cluster %d with %d images", i + 1,
                              leaf_clusters[i]->image_ids.size())
              << std::endl;
  }

  std::cout << StringPrintf("Clusters have %d images", total_num_images)
            << std::endl;

  //////////////////////////////////////////////////////////////////////////////
  // Reconstruct clusters
  //////////////////////////////////////////////////////////////////////////////

  PrintHeading1("Reconstructing clusters");

  // Determine the number of workers and threads per worker.
  const int kMaxNumThreads = -1;
  const int num_eff_threads = GetEffectiveNumThreads(kMaxNumThreads);
  const int kDefaultNumWorkers = 8;
  const int num_eff_workers =
      options_.num_workers < 1
          ? std::min(static_cast<int>(leaf_clusters.size()),
                     std::min(kDefaultNumWorkers, num_eff_threads))
          : options_.num_workers;
  const int num_threads_per_worker =
      std::max(1, num_eff_threads / num_eff_workers);

  // Function to reconstruct one cluster using incremental mapping.
  auto ReconstructCluster = [&, this](
                                const SceneClustering::Cluster& cluster,
                                ReconstructionManager* reconstruction_manager) {
    if (cluster.image_ids.empty()) {
      return;
    }

    IncrementalMapperOptions custom_options = mapper_options_;
    custom_options.max_model_overlap = 3;
    custom_options.init_num_trials = options_.init_num_trials;
    if (custom_options.num_threads < 0) {
      custom_options.num_threads = num_threads_per_worker;
    }

    for (const auto image_id : cluster.image_ids) {
      custom_options.image_names.insert(image_id_to_name.at(image_id));
    }

    IncrementalMapperController mapper(&custom_options, options_.image_path,
                                       options_.database_path,
                                       reconstruction_manager);
    mapper.Start();
    mapper.Wait();
  };

  // Start reconstructing the bigger clusters first for resource usage.
  std::sort(leaf_clusters.begin(), leaf_clusters.end(),
            [](const SceneClustering::Cluster* cluster1,
               const SceneClustering::Cluster* cluster2) {
              return cluster1->image_ids.size() > cluster2->image_ids.size();
            });

  size_t cluster_id = 0;
  for (const auto& cluster : leaf_clusters) {
    std::cout << "cluster " << cluster_id << " ";
    for (const auto image_id : cluster->image_ids) {
      std::cout << image_id << " ";
    }
    std::cout << std::endl;
    cluster_id++;
  }

  // Start the reconstruction workers.

  std::unordered_map<const SceneClustering::Cluster*, ReconstructionManager>
      reconstruction_managers;
  reconstruction_managers.reserve(leaf_clusters.size());

  ThreadPool thread_pool(num_eff_workers);
  for (const auto& cluster : leaf_clusters) {
    thread_pool.AddTask(ReconstructCluster, *cluster,
                        &reconstruction_managers[cluster]);
  }
  thread_pool.Wait();

  // Extract all reconstruction from leaf clusters and just write out for debug
  std::vector<Reconstruction*> reconstructions;
  for (const auto& cluster : leaf_clusters) {
    auto& reconstruction_manager = reconstruction_managers.at(cluster);
    for (size_t i = 0; i < reconstruction_manager.Size(); i++) {
      reconstructions.push_back(&reconstruction_manager.Get(i));
    }
  }

  std::cout << "How many reconstructions? " << reconstructions.size() << std::endl;

  for(const auto& recon: reconstructions){
    std::cout << "Num image pairs: " << recon->ImagePairs().size() << std::endl;
  }

  // for (const auto& reconstruction : reconstructions) {
  //   reconstruction_manager_->Add();
  //   reconstruction_manager_->Get(reconstruction_manager_->Size() - 1) =
  //       *reconstruction;
  // }

  PrintHeading1("Estimate global pose graph");
  // Create a reconstruction and register all images as their pose priors.
  const size_t reconstruction_idx = reconstruction_manager_->Add();
  Reconstruction& reconstruction =
      reconstruction_manager_->Get(reconstruction_idx);

  IncrementalMapper mapper(&database_cache_);
  mapper.BeginReconstruction(&reconstruction);

  // Set T_camera_to_prior if pose prior is used in reconstruction.
  if (mapper_options_.use_pose_prior &&
      !mapper_options_.T_camera_to_prior.empty()) {
    const std::vector<double> params =
        CSVToVector<double>(mapper_options_.T_camera_to_prior);
    reconstruction.QvecCameraToPrior() =
        Eigen::Vector4d(params[0], params[1], params[2], params[3])
            .normalized();
    reconstruction.TvecCameraToPrior() =
        Eigen::Vector3d(params[4], params[5], params[6]);
  }

  // We register all images available in the database. Even they are badly
  // reconstructed, they at least have constraint from the navigation data
  InitializeReconstruction();

  // Build the global pose graph from reconstructed leaf clusters.
  EstimateGlobalPoseGraph(reconstructions);

  std::cout << std::endl;
  GetTimer().PrintMinutes();
}

bool HierarchicalMapperGlobalController::LoadDatabase() {
  PrintHeading1("Loading database");

  std::unordered_set<std::string> image_names;
  Database database(options_.database_path);
  Timer timer;
  timer.Start();
  database_cache_.Load(database, mapper_options_.min_num_matches,
                       mapper_options_.ignore_watermarks, image_names);
  std::cout << std::endl;
  timer.PrintMinutes();

  std::cout << std::endl;

  if (database_cache_.NumImages() == 0) {
    std::cout << "WARNING: No images with matches found in the database."
              << std::endl
              << std::endl;
    return false;
  }

  return true;
}

void HierarchicalMapperGlobalController::InitializeReconstruction() {
  Reconstruction& reconstruction = reconstruction_manager_->Get(0);
  for (const auto& image_el : reconstruction.Images()) {
    if (reconstruction.IsImageRegistered(image_el.first)) {
      continue;
    }
    Image& image = reconstruction.Image(image_el.first);
    Eigen::Vector4d qvec_p2c, qvec_w2c;
    Eigen::Vector3d tvec_p2c, tvec_w2c;
    InvertPose(reconstruction.QvecCameraToPrior(),
               reconstruction.TvecCameraToPrior(), &qvec_p2c, &tvec_p2c);
    ConcatenatePoses(image.QvecPrior(), image.TvecPrior(), qvec_p2c, tvec_p2c,
                     &qvec_w2c, &tvec_w2c);
    image.SetQvec(qvec_w2c);
    image.SetTvec(tvec_w2c);

    reconstruction.RegisterImage(image_el.first);
  }
}

void HierarchicalMapperGlobalController::EstimateGlobalPoseGraph(
    const std::vector<Reconstruction*>& reconstructions) {
  Reconstruction& reconstruction = reconstruction_manager_->Get(0);

  PoseGraphOptimizer pgo_optim(&reconstruction);

  const int kMinNumCorrs = 15;

  const Eigen::Matrix6d information = Eigen::Matrix6d::Identity();

  size_t num_rel = 0, num_abs = 0;

  for (const auto& recon : reconstructions) {
    const auto& image_pairs = recon->ImagePairs();
    std::cout << "Number of pairs: "<< image_pairs.size() << std::endl;
    for (const auto& image_pair : image_pairs) {
      image_t image_id1;
      image_t image_id2;
      Database::PairIdToImagePair(image_pair.first, &image_id1, &image_id2);

      std::cout << "image pair stats: " << image_pair.second.num_total_corrs << std::endl;

      if (recon->IsImageRegistered(image_id1) &&
          recon->IsImageRegistered(image_id2) &&
          image_pair.second.num_tri_corrs > kMinNumCorrs) {
        std::cout << "  => Added a relative pose constraint to pose graph, num "
                     "tri coors: "
                  << image_pair.second.num_tri_corrs << std::endl;
        const Image& image1 = recon->Image(image_id1);
        const Image& image2 = recon->Image(image_id2);
        const Eigen::Vector4d& qvec1 = image1.Qvec();
        const Eigen::Vector3d& tvec1 = image1.Tvec();
        const Eigen::Vector4d& qvec2 = image2.Qvec();
        const Eigen::Vector3d& tvec2 = image2.Tvec();

        Eigen::Vector4d qvec12;
        Eigen::Vector3d tvec12;
        ComputeRelativePose(qvec1, tvec1, qvec2, tvec2, &qvec12, &tvec12);

        pgo_optim.AddRelativePose(image_id1, image_id2, qvec12, tvec12,
                                  information, nullptr);
        num_abs++;
      }
    }
  }

  const std::vector<image_t>& reg_image_ids = reconstruction.RegImageIds();

  std::cout << "Num reg images: " << reg_image_ids.size() << std::endl;
  Eigen::Vector4d qvec_p2c;
  Eigen::Vector3d tvec_p2c;
  InvertPose(reconstruction.QvecCameraToPrior(),
             reconstruction.TvecCameraToPrior(), &qvec_p2c, &tvec_p2c);

  for (const image_t image_id : reg_image_ids) {
    Image& image = reconstruction.Image(image_id);

    Eigen::Vector4d qvec_measured;
    Eigen::Vector3d tvec_measured;
    ConcatenatePoses(image.QvecPrior(), image.TvecPrior(), qvec_p2c, tvec_p2c,
                     &qvec_measured, &tvec_measured);
    pgo_optim.AddAbsolutePose(image_id, qvec_measured, tvec_measured,
                              information, nullptr);
    num_abs++;
  }

  std::cout << "  => Added " << num_rel << " relative pose constraints and "
            << num_abs << " absolute pose constraints" << std::endl;
}
}  // namespace colmap