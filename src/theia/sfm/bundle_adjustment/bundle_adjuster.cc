// Copyright (C) 2017 The Regents of the University of California (Regents).
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above
//       copyright notice, this list of conditions and the following
//       disclaimer in the documentation and/or other materials provided
//       with the distribution.
//
//     * Neither the name of The Regents or University of California nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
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
// Please contact the author of this library if you have any questions.
// Author: Chris Sweeney (sweeney.chris.m@gmail.com)

#include "theia/sfm/bundle_adjustment/bundle_adjuster.h"

#include <algorithm>
#include <ceres/ceres.h>
#include <glog/logging.h>
#include <memory>
#include <unordered_set>
#include <vector>

#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"
#include "theia/sfm/bundle_adjustment/create_loss_function.h"
#include "theia/sfm/camera/camera.h"
#include "theia/sfm/camera/create_reprojection_error_cost_function.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/reconstruction_estimator_utils.h"
#include "theia/sfm/types.h"
#include "theia/util/map_util.h"
#include "theia/util/timer.h"

namespace theia {
namespace {
// Set the solver options to defaults.
void SetSolverOptions(const BundleAdjustmentOptions& options,
                      ceres::Solver::Options* solver_options) {
  solver_options->linear_solver_type = options.linear_solver_type;
  solver_options->preconditioner_type = options.preconditioner_type;
  solver_options->visibility_clustering_type =
      options.visibility_clustering_type;
  solver_options->logging_type =
      options.verbose ? ceres::PER_MINIMIZER_ITERATION : ceres::SILENT;
  // The number of threads is set by the caller. With more than one, Ceres adds
  // up the costs in a varying order, so the results vary slightly between runs.
  // The caller should use one thread for reproducible results.
  solver_options->num_threads = options.num_threads;
  solver_options->max_num_iterations = options.max_num_iterations;
  solver_options->max_solver_time_in_seconds =
      options.max_solver_time_in_seconds;
  solver_options->use_inner_iterations = options.use_inner_iterations;
  solver_options->function_tolerance = options.function_tolerance;
  solver_options->gradient_tolerance = options.gradient_tolerance;
  solver_options->parameter_tolerance = options.parameter_tolerance;
  solver_options->max_trust_region_radius = options.max_trust_region_radius;

  // Solver options takes ownership of the ordering so that we can order the BA
  // problem by points and cameras.
  solver_options->linear_solver_ordering.reset(
      new ceres::ParameterBlockOrdering);
}
}  // namespace

BundleAdjuster::BundleAdjuster(const BundleAdjustmentOptions& options,
                               Reconstruction* reconstruction)
    : options_(options), reconstruction_(reconstruction) {
  CHECK_NOTNULL(reconstruction);

  // Start setup timer.
  timer_.Reset();

  // Get the loss function that will be used for BA.
  loss_function_ =
      CreateLossFunction(options.loss_function_type, options.robust_loss_width);
  ceres::Problem::Options problem_options;
  problem_options.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  problem_.reset(new ceres::Problem(problem_options));

  // Set solver options.
  SetSolverOptions(options, &solver_options_);
  parameter_ordering_ = solver_options_.linear_solver_ordering.get();
}

void BundleAdjuster::AddView(const ViewId view_id) {
  View* view = CHECK_NOTNULL(reconstruction_->MutableView(view_id));

  // Only optimize estimated views.
  if (!view->IsEstimated() || ContainsKey(optimized_views_, view_id)) {
    return;
  }

  // Mark the view as optimized.
  optimized_views_.emplace(view_id);

  // Set the grouping for schur elimination.
  SetCameraSchurGroups(view_id);

  // Mark the camera intrinsics as optimized.
  const CameraIntrinsicsGroupId intrinsics_group_id =
      reconstruction_->CameraIntrinsicsGroupIdFromViewId(view_id);
  optimized_camera_intrinsics_groups_.emplace(intrinsics_group_id);

  // Fetch the camera that will be optimized.
  Camera* camera = view->MutableCamera();

  // Add residuals for all tracks in the view.
  for (const TrackId track_id : view->TrackIds()) {
    const Feature* feature = CHECK_NOTNULL(view->GetFeature(track_id));
    Track* track = CHECK_NOTNULL(reconstruction_->MutableTrack(track_id));
    // Only consider tracks with an estimated 3d point.
    if (!track->IsEstimated()) {
      continue;
    }

    // Add the reprojection error to the optimization.
    AddReprojectionErrorResidual(*feature, camera, track);

    // Add the point to group 0.
    SetTrackConstant(track_id);
  }
}

void BundleAdjuster::AddTrack(const TrackId track_id) {
  Track* track = CHECK_NOTNULL(reconstruction_->MutableTrack(track_id));
  // Only optimize estimated tracks.
  if (!track->IsEstimated() || ContainsKey(optimized_tracks_, track_id)) {
    return;
  }

  // Mark the track as optimized.
  optimized_tracks_.emplace(track_id);

  // Add all observations of the track to the problem.
  const auto& observed_view_ids = track->ViewIds();
  for (const ViewId view_id : observed_view_ids) {
    View* view = CHECK_NOTNULL(reconstruction_->MutableView(view_id));
    // Only optimize estimated views that have not already been added.
    if (ContainsKey(optimized_views_, view_id) || !view->IsEstimated()) {
      continue;
    }

    const Feature* feature = CHECK_NOTNULL(view->GetFeature(track_id));
    Camera* camera = view->MutableCamera();

    // Add the reprojection error to the optimization.
    AddReprojectionErrorResidual(*feature, camera, track);

    // Any camera that reaches this point was not added by AddView() and so we
    // want to mark it as constant.
    SetCameraExtrinsicsConstant(view_id);

    // Mark the camera intrinsics as "potentially constant." We only set the
    // parameter block to constant if the shared intrinsics are not shared
    // with cameras that are being optimized.
    const CameraIntrinsicsGroupId intrinsics_group_id =
        reconstruction_->CameraIntrinsicsGroupIdFromViewId(view_id);
    potentially_constant_camera_intrinsics_groups_.emplace(intrinsics_group_id);
  }

  SetTrackVariable(track_id);
  SetTrackSchurGroup(track_id);
}

BundleAdjustmentSummary BundleAdjuster::Optimize() {
  // Build the problem now that all views and tracks are added, on one buffer
  // holding all parameters. It is sized once, so the pointers Ceres keeps stay
  // valid.
  BuildProblem();

  // Set extrinsics parameterization of the camera poses. This will set
  // orientation and/or positions as constant if desired.
  SetCameraExtrinsicsParameterization();

  // Set intrinsics group parameterization. This will control which of the
  // intrinsics parameters or optimized or held constant. Note that each camera
  // intrinsics group may be a different camera and/or a different camera
  // intrinsics model.
  SetCameraIntrinsicsParameterization();

  // NOTE: csweeney found a thread on the Ceres Solver email group that
  // indicated using the reverse BA order (i.e., using cameras then points) is a
  // good idea for inner iterations.
  if (solver_options_.use_inner_iterations) {
    solver_options_.inner_iteration_ordering.reset(
        new ceres::ParameterBlockOrdering(*parameter_ordering_));
    solver_options_.inner_iteration_ordering->Reverse();
  }

  // Solve the problem.
  const double internal_setup_time = timer_.ElapsedTimeInSeconds();
  ceres::Solver::Summary solver_summary;
  ceres::Solve(solver_options_, problem_.get(), &solver_summary);
  LOG_IF(INFO, options_.verbose) << solver_summary.FullReport();

  // Copy the optimized parameters back to the reconstruction.
  for (const auto& block : param_blocks_) {
    const double* buffer_param = &param_buffer_[param_offset_[block.first]];
    std::copy(buffer_param, buffer_param + block.second, block.first);
  }

  // Set the BundleAdjustmentSummary.
  BundleAdjustmentSummary summary;
  summary.setup_time_in_seconds =
      internal_setup_time + solver_summary.preprocessor_time_in_seconds;
  summary.solve_time_in_seconds = solver_summary.total_time_in_seconds;
  summary.initial_cost = solver_summary.initial_cost;
  summary.final_cost = solver_summary.final_cost;

  // This only indicates whether the optimization was successfully run and makes
  // no guarantees on the quality or convergence.
  summary.success = solver_summary.IsSolutionUsable();

  return summary;
}

void BundleAdjuster::SetCameraExtrinsicsParameterization() {
  if (options_.constant_camera_orientation &&
      options_.constant_camera_position) {
    // If all extrinsics are constant then mark the entire parameter block
    // as constant.
    for (const ViewId view_id : optimized_views_) {
      SetCameraExtrinsicsConstant(view_id);
    }
  } else if (options_.constant_camera_orientation) {
    for (const ViewId view_id : optimized_views_) {
      SetCameraOrientationConstant(view_id);
    }
  } else if (options_.constant_camera_position) {
    for (const ViewId view_id : optimized_views_) {
      SetCameraPositionConstant(view_id);
    }
  }
}

void BundleAdjuster::SetCameraIntrinsicsParameterization() {
  // Loop through all optimized camera intrinsics groups to set the intrinsics
  // parameterization.
  for (const CameraIntrinsicsGroupId camera_intrinsics_group :
       optimized_camera_intrinsics_groups_) {
    // Get the shared camera intrinsics parameters.
    std::shared_ptr<CameraIntrinsicsModel> camera_intrinsics =
        GetIntrinsicsForCameraIntrinsicsGroup(camera_intrinsics_group);

    // Get the subset parameterization of the intrinsics to keep constant.
    const std::vector<int> constant_intrinsics =
        camera_intrinsics->GetSubsetFromOptimizeIntrinsicsType(
            options_.intrinsics_to_optimize);

    // Set the constant parameters if any are requested.
    if (constant_intrinsics.size() == camera_intrinsics->NumParameters()) {
      problem_->SetParameterBlockConstant(
          Param(camera_intrinsics->mutable_parameters()));
    } else if (constant_intrinsics.size() > 0) {
      ceres::SubsetManifold* subset_parameterization =
          new ceres::SubsetManifold(camera_intrinsics->NumParameters(),
                                            constant_intrinsics);
      problem_->SetManifold(Param(camera_intrinsics->mutable_parameters()),
                                    subset_parameterization);
    }
  }

  // Set camera intrinsics to be constant if no cameras in the intrinsics group
  // are being optimized.
  for (const CameraIntrinsicsGroupId camera_intrinsics_group :
       potentially_constant_camera_intrinsics_groups_) {
    // If the intrinsics group is being optimized, do not mark it as constant.
    if (ContainsKey(optimized_camera_intrinsics_groups_,
                    camera_intrinsics_group)) {
      continue;
    }

    // Get the shared camera intrinsics parameters.
    std::shared_ptr<CameraIntrinsicsModel> camera_intrinsics =
        GetIntrinsicsForCameraIntrinsicsGroup(camera_intrinsics_group);

    // Set the intrinsics to be constant.
    problem_->SetParameterBlockConstant(
        Param(camera_intrinsics->mutable_parameters()));
  }
}

std::shared_ptr<CameraIntrinsicsModel>
BundleAdjuster::GetIntrinsicsForCameraIntrinsicsGroup(
    const CameraIntrinsicsGroupId camera_intrinsics_group) {
  // Get a representative view for the intrinsics group.
  const auto& views_in_intrinsics_groups =
      reconstruction_->GetViewsInCameraIntrinsicGroup(camera_intrinsics_group);
  CHECK(!views_in_intrinsics_groups.empty());
  const ViewId representative_view_id = *views_in_intrinsics_groups.begin();

  // Get the shared camera intrinsics parameters.
  return reconstruction_->MutableView(representative_view_id)
      ->MutableCamera()
      ->MutableCameraIntrinsics();
}

void BundleAdjuster::SetCameraExtrinsicsConstant(const ViewId view_id) {
  View* view = reconstruction_->MutableView(view_id);
  double* extrinsics = view->MutableCamera()->mutable_extrinsics();
  Defer([this, extrinsics]() {
    problem_->SetParameterBlockConstant(Param(extrinsics));
  });
}

void BundleAdjuster::SetCameraPositionConstant(const ViewId view_id) {
  static const std::vector<int> position_parameters = {
      Camera::POSITION + 0, Camera::POSITION + 1, Camera::POSITION + 2};
  View* view = reconstruction_->MutableView(view_id);
  double* extrinsics = view->MutableCamera()->mutable_extrinsics();
  Defer([this, extrinsics]() {
    problem_->SetManifold(Param(extrinsics),
                          new ceres::SubsetManifold(Camera::kExtrinsicsSize,
                                                    position_parameters));
  });
}

void BundleAdjuster::SetCameraOrientationConstant(const ViewId view_id) {
  static const std::vector<int> orientation_parameters = {
      Camera::ORIENTATION + 0,
      Camera::ORIENTATION + 1,
      Camera::ORIENTATION + 2};
  View* view = reconstruction_->MutableView(view_id);
  double* extrinsics = view->MutableCamera()->mutable_extrinsics();
  Defer([this, extrinsics]() {
    problem_->SetManifold(Param(extrinsics),
                          new ceres::SubsetManifold(Camera::kExtrinsicsSize,
                                                    orientation_parameters));
  });
}

void BundleAdjuster::SetTrackConstant(const TrackId track_id) {
  double* point =
      reconstruction_->MutableTrack(track_id)->MutablePoint()->data();
  Defer([this, point]() { problem_->SetParameterBlockConstant(Param(point)); });
}

void BundleAdjuster::SetTrackVariable(const TrackId track_id) {
  double* point =
      reconstruction_->MutableTrack(track_id)->MutablePoint()->data();
  Defer([this, point]() { problem_->SetParameterBlockVariable(Param(point)); });
}

void BundleAdjuster::SetCameraSchurGroups(const ViewId view_id) {
  static const int kIntrinsicsParameterGroup = 1;
  static const int kExtrinsicsParameterGroup = 2;
  View* view = reconstruction_->MutableView(view_id);
  Camera* camera = view->MutableCamera();

  // Add camera parameters to groups 1 and 2. The extrinsics *must* belong to
  // group 2. This is because inner iterations uses a reverse ordering of
  // elimination and the Schur-based solvers require the first group to be an
  // independent set. Since the intrinsics may be shared, they are not
  // guaranteed to form an independent set and so we must use the extrinsics
  // in group 2.
  double* extrinsics = camera->mutable_extrinsics();
  double* intrinsics = camera->mutable_intrinsics();
  Defer([this, extrinsics, intrinsics]() {
    parameter_ordering_->AddElementToGroup(Param(extrinsics),
                                           kExtrinsicsParameterGroup);
    parameter_ordering_->AddElementToGroup(Param(intrinsics),
                                           kIntrinsicsParameterGroup);
  });
}

void BundleAdjuster::SetTrackSchurGroup(const TrackId track_id) {
  static const int kTrackParameterGroup = 0;
  Track* track = reconstruction_->MutableTrack(track_id);
  // Set the parameter ordering for Schur elimination. We do this after the loop
  // above so that the track is already added to the problem.
  double* point = track->MutablePoint()->data();
  Defer([this, point]() {
    parameter_ordering_->AddElementToGroup(Param(point), kTrackParameterGroup);
  });
}

void BundleAdjuster::AddReprojectionErrorResidual(const Feature& feature,
                                                  Camera* camera,
                                                  Track* track) {
  // Add the residual for the track to the problem. The shared intrinsics
  // parameter block will be set to constant after the loop if no optimized
  // cameras share the same camera intrinsics.
  ResidualRecord r;
  r.x = feature.x();
  r.y = feature.y();
  r.intrinsics_type = camera->GetCameraIntrinsicsModelType();
  r.extrinsics = camera->mutable_extrinsics();
  r.intrinsics = camera->mutable_intrinsics();
  r.num_intrinsics = camera->MutableCameraIntrinsics()->NumParameters();
  r.point = track->MutablePoint()->data();
  residuals_.push_back(r);
}

void BundleAdjuster::Defer(const std::function<void()>& op) {
  if (problem_built_)
    op();
  else
    deferred_ops_.push_back(op);
}

double* BundleAdjuster::Param(double* reconstruction_param) {
  const auto it = param_offset_.find(reconstruction_param);
  CHECK(it != param_offset_.end()) << "Parameter block not in the problem.";
  return &param_buffer_[it->second];
}

void BundleAdjuster::BuildProblem() {
  // Assign each parameter block a place in the buffer, in the order of first
  // use by the residuals.
  size_t buffer_size = 0;
  auto add_block = [&](double* param, int size) {
    if (param_offset_.find(param) != param_offset_.end())
      return;
    param_offset_[param] = buffer_size;
    param_blocks_.emplace_back(param, size);
    buffer_size += size;
  };
  static const int kPointSize = 4;
  for (const ResidualRecord& r : residuals_) {
    add_block(r.extrinsics, Camera::kExtrinsicsSize);
    add_block(r.intrinsics, r.num_intrinsics);
    add_block(r.point, kPointSize);
  }

  // Allocate the buffer once, so its addresses do not change, and copy in the
  // parameters.
  param_buffer_.resize(buffer_size);
  for (const auto& block : param_blocks_)
    std::copy(block.first, block.first + block.second,
              &param_buffer_[param_offset_[block.first]]);

  // Add the residuals, in the order they were recorded.
  for (const ResidualRecord& r : residuals_)
    problem_->AddResidualBlock(
        CreateReprojectionErrorCostFunction(r.intrinsics_type,
                                            Feature(r.x, r.y)),
        loss_function_.get(),
        Param(r.extrinsics),
        Param(r.intrinsics),
        Param(r.point));

  // Apply the changes to the problem, in the order they were made.
  problem_built_ = true;
  for (const auto& op : deferred_ops_)
    op();
  deferred_ops_.clear();
}

}  // namespace theia
