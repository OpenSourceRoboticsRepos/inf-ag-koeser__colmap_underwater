// Copyright (c) 2018, ETH Zurich and UNC Chapel Hill.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//
//     * Neither the name of ETH Zurich and UNC Chapel Hill nor the names of
//       its contributors may be used to endorse or promote products derived
//       from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//
// Author: Johannes L. Schoenberger (jsch-at-demuc-dot-de)

#include "optim/pose_graph_optimization.h"

#include "util/misc.h"

namespace colmap {

////////////////////////////////////////////////////////////////////////////////
// PoseGraphOptimizationOptions
////////////////////////////////////////////////////////////////////////////////

ceres::LossFunction* PoseGraphOptimizationOptions::CreateLossFunction() const {
  ceres::LossFunction* loss_function = nullptr;
  switch (loss_function_type) {
    case LossFunctionType::TRIVIAL:
      loss_function = new ceres::TrivialLoss();
      break;
    case LossFunctionType::SOFT_L1:
      loss_function = new ceres::SoftLOneLoss(loss_function_scale);
      break;
    case LossFunctionType::CAUCHY:
      loss_function = new ceres::CauchyLoss(loss_function_scale);
      break;
  }
  CHECK_NOTNULL(loss_function);
  return loss_function;
}

bool PoseGraphOptimizationOptions::Check() const {
  CHECK_OPTION_GE(loss_function_scale, 0);
  return true;
}

////////////////////////////////////////////////////////////////////////////////
// PoseGraphOptimizationConfig
////////////////////////////////////////////////////////////////////////////////

PoseGraphOptimizationConfig::PoseGraphOptimizationConfig() {}

size_t PoseGraphOptimizationConfig::NumImages() const {
  return image_ids_.size();
}

size_t PoseGraphOptimizationConfig::NumConstantPoses() const {
  return constant_poses_.size();
}

void PoseGraphOptimizationConfig::AddImage(const image_t image_id) {
  image_ids_.insert(image_id);
}

bool PoseGraphOptimizationConfig::HasImage(const image_t image_id) const {
  return image_ids_.find(image_id) != image_ids_.end();
}

void PoseGraphOptimizationConfig::RemoveImage(const image_t image_id) {
  image_ids_.erase(image_id);
}

void PoseGraphOptimizationConfig::SetConstantPose(const image_t image_id) {
  CHECK(HasImage(image_id));
  constant_poses_.insert(image_id);
}

void PoseGraphOptimizationConfig::SetVariablePose(const image_t image_id) {
  constant_poses_.erase(image_id);
}

bool PoseGraphOptimizationConfig::HasConstantPose(const image_t image_id) {
  return constant_poses_.find(image_id) != constant_poses_.end();
}

const std::unordered_set<image_t>& PoseGraphOptimizationConfig::Images() const {
  return image_ids_;
}

////////////////////////////////////////////////////////////////////////////////
// PoseGraphOptimizer
////////////////////////////////////////////////////////////////////////////////

PoseGraphOptimizer::PoseGraphOptimizer(
    const PoseGraphOptimizationOptions& options,
    const PoseGraphOptimizationConfig& config)
    : options_(options), config_(config) {
  CHECK(options_.Check());
}

bool PoseGraphOptimizer::Solve(Reconstruction* reconstruction) {
  CHECK_NOTNULL(reconstruction);
  CHECK(!problem_) << "Cannot use the same PoseGraphOptimizer multiple times";

  problem_.reset(new ceres::Problem());

  if (options_.print_summary) {
    PrintHeading2("Pose graph optimization report");
    PrintSolverSummary(summary_);
  }

  TearDown(reconstruction);

  return true;
}

const ceres::Solver::Summary& PoseGraphOptimizer::Summary() const {
  return summary_;
}

void PoseGraphOptimizer::SetUp(Reconstruction* reconstruction,
                               ceres::LossFunction* loss_function) {}

void PoseGraphOptimizer::TearDown(Reconstruction*) {
  // Nothing to do
}

}  // namespace colmap