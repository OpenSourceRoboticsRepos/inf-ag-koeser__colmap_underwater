#include "pose_graph_optimizer.h"

#include "base/cost_functions.h"
#include "util/misc.h"
#include "util/threading.h"

namespace colmap {

PoseGraphOptimizer::PoseGraphOptimizer(Reconstruction* reconstruction)
    : reconstruction_(reconstruction) {
  CHECK_NOTNULL(reconstruction);
  CHECK(!problem_) << "Cannot use the same PoseGraphOptimizer multiple times";

  problem_ = std::make_unique<ceres::Problem>();
}

void PoseGraphOptimizer::AddAbsolutePose(const image_t image_id,
                                         const Eigen::Vector4d& qvec_measured,
                                         const Eigen::Vector3d& tvec_measured,
                                         const Eigen::Matrix6d& information,
                                         ceres::LossFunction* loss_function) {
  CHECK(reconstruction_->IsImageRegistered(image_id));

  const Eigen::Matrix6d sqrt_information = information.llt().matrixL();
  Image& image = reconstruction_->Image(image_id);
  image.NormalizeQvec();

  double* qvec_data = image.Qvec().data();
  double* tvec_data = image.Tvec().data();

  ceres::CostFunction* cost_function = AbsolutePoseCostFunction::Create(
      qvec_measured, tvec_measured, sqrt_information);
  problem_->AddResidualBlock(cost_function, loss_function, qvec_data,
                             tvec_data);

  SetQuaternionManifold(problem_.get(), qvec_data);
}

void PoseGraphOptimizer::AddRelativePose(const image_t image_id1,
                                         const image_t image_id2,
                                         const Eigen::Vector4d& qvec12_measured,
                                         const Eigen::Vector3d& tvec12_measured,
                                         const Eigen::Matrix6d& information,
                                         ceres::LossFunction* loss_function) {
  CHECK(reconstruction_->IsImageRegistered(image_id1) &&
        reconstruction_->IsImageRegistered(image_id2));

  const Eigen::Matrix6d sqrt_information = information.llt().matrixL();

  Image& image1 = reconstruction_->Image(image_id1);
  Image& image2 = reconstruction_->Image(image_id2);

  image1.NormalizeQvec();
  image2.NormalizeQvec();

  double* qvec1_data = image1.Qvec().data();
  double* tvec1_data = image1.Tvec().data();
  double* qvec2_data = image2.Qvec().data();
  double* tvec2_data = image2.Tvec().data();

  ceres::CostFunction* cost_function = RelativePose6DoFCostFunction::Create(
      qvec12_measured, tvec12_measured, sqrt_information);

  problem_->AddResidualBlock(cost_function, loss_function, qvec1_data,
                             tvec1_data, qvec2_data, tvec2_data);

  SetQuaternionManifold(problem_.get(), qvec1_data);
  SetQuaternionManifold(problem_.get(), qvec2_data);
}

void PoseGraphOptimizer::AddSmoothMotion(const image_t image_id_prev,
                                         const image_t image_id,
                                         const image_t image_id_next,
                                         const Eigen::Matrix6d& information,
                                         ceres::LossFunction* loss_function) {
  CHECK(reconstruction_->IsImageRegistered(image_id_prev) &&
        reconstruction_->IsImageRegistered(image_id) &&
        reconstruction_->IsImageRegistered(image_id_next));

  const Eigen::Matrix6d sqrt_information = information.llt().matrixL();

  Image& image_prev = reconstruction_->Image(image_id_prev);
  Image& image = reconstruction_->Image(image_id);
  Image& image_next = reconstruction_->Image(image_id_next);

  image_prev.NormalizeQvec();
  image.NormalizeQvec();
  image_next.NormalizeQvec();

  double* qvec_prev_data = image_prev.Qvec().data();
  double* tvec_prev_data = image_prev.Tvec().data();
  double* qvec_data = image.Qvec().data();
  double* tvec_data = image.Tvec().data();
  double* qvec_next_data = image_next.Qvec().data();
  double* tvec_next_data = image_next.Tvec().data();

  ceres::CostFunction* cost_function =
      SmoothMotionCostFunction::Create(sqrt_information);

  problem_->AddResidualBlock(cost_function, loss_function, qvec_prev_data,
                             tvec_prev_data, qvec_data, tvec_data,
                             qvec_next_data, tvec_next_data);

  SetQuaternionManifold(problem_.get(), qvec_prev_data);
  SetQuaternionManifold(problem_.get(), qvec_data);
  SetQuaternionManifold(problem_.get(), qvec_next_data);
}

bool PoseGraphOptimizer::Solve() {
  if (problem_->NumResiduals() == 0) {
    return false;
  }

  const double kEpsilon = 1e-10;
  const size_t kMaxNumIterations = 300;

  ceres::Solver::Options solver_options;
  solver_options.minimizer_progress_to_stdout = true;
  solver_options.max_num_iterations = kMaxNumIterations;
  solver_options.function_tolerance = 1e-2 * kEpsilon;
  solver_options.gradient_tolerance = 1e-2 * kEpsilon;
  solver_options.parameter_tolerance = 1e-2 * kEpsilon;
  solver_options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;

  const int kMinNumResidualsForMultiThreading = 500;

  if (problem_->NumResiduals() < kMinNumResidualsForMultiThreading) {
    solver_options.num_threads = 1;
#if CERES_VERSION_MAJOR < 2
    solver_options.num_linear_solver_threads = 1;
#endif  // CERES_VERSION_MAJOR
  } else {
    solver_options.num_threads = GetEffectiveNumThreads(-1);
#if CERES_VERSION_MAJOR < 2
    solver_options.num_linear_solver_threads = GetEffectiveNumThreads(-1);
#endif  // CERES_VERSION_MAJOR
  }

  std::string solver_error;
  CHECK(solver_options.IsValid(&solver_error)) << solver_error;

  ceres::Solve(solver_options, problem_.get(), &summary_);

  if (solver_options.minimizer_progress_to_stdout) {
    std::cout << std::endl;
  }

  PrintHeading2("Pose graph optimizer report");
  std::cout << summary_.BriefReport() << std::endl;

  return summary_.IsSolutionUsable();
}

}  // namespace colmap