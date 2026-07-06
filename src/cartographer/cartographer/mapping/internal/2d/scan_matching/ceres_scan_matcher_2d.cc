/*
 * Copyright 2016 The Cartographer Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "cartographer/mapping/internal/2d/scan_matching/ceres_scan_matcher_2d.h"

#include <utility>
#include <vector>

#include "Eigen/Core"
#include "cartographer/common/internal/ceres_solver_options.h"
#include "cartographer/common/lua_parameter_dictionary.h"
#include "cartographer/mapping/2d/grid_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/occupied_space_cost_function_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/rotation_delta_cost_functor_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/translation_delta_cost_functor_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/tsdf_match_cost_function_2d.h"
#include "cartographer/transform/transform.h"
#include "ceres/ceres.h"
#include "glog/logging.h"

namespace cartographer {
namespace mapping {
namespace scan_matching {

proto::CeresScanMatcherOptions2D CreateCeresScanMatcherOptions2D(
    common::LuaParameterDictionary* const parameter_dictionary) {
  proto::CeresScanMatcherOptions2D options;
  const double occupied_space_weight =
      parameter_dictionary->GetDouble("occupied_space_weight");
  const double translation_weight =
      parameter_dictionary->GetDouble("translation_weight");
  const double rotation_weight =
      parameter_dictionary->GetDouble("rotation_weight");
  options.set_occupied_space_weight(occupied_space_weight);
  options.set_translation_weight(translation_weight);
  options.set_rotation_weight(rotation_weight);
  options.set_occupied_space_weight_when_enabled(
      parameter_dictionary->HasKey("occupied_space_weight_when_enabled")
          ? parameter_dictionary->GetDouble("occupied_space_weight_when_enabled")
          : occupied_space_weight);
  options.set_translation_weight_when_enabled(
      parameter_dictionary->HasKey("translation_weight_when_enabled")
          ? parameter_dictionary->GetDouble("translation_weight_when_enabled")
          : translation_weight);
  options.set_rotation_weight_when_enabled(
      parameter_dictionary->HasKey("rotation_weight_when_enabled")
          ? parameter_dictionary->GetDouble("rotation_weight_when_enabled")
          : rotation_weight);
  *options.mutable_ceres_solver_options() =
      common::CreateCeresSolverOptionsProto(
          parameter_dictionary->GetDictionary("ceres_solver_options").get());
  return options;
}

CeresScanMatcher2D::CeresScanMatcher2D(
    const proto::CeresScanMatcherOptions2D& options)
    : options_(options),
      ceres_solver_options_(
          common::CreateCeresSolverOptions(options.ceres_solver_options())) {
  ceres_solver_options_.linear_solver_type = ceres::DENSE_QR;
}

CeresScanMatcher2D::~CeresScanMatcher2D() {}

void CeresScanMatcher2D::SetUseEnabledWeights(bool enabled) {
  use_enabled_weights_.store(enabled);
    if (enabled) {
        LOG(INFO) << "CSM weight switch enabled. occupied_space_weight="
                            << options_.occupied_space_weight_when_enabled()
                            << ", translation_weight="
                            << options_.translation_weight_when_enabled()
                            << ", rotation_weight="
                            << options_.rotation_weight_when_enabled();
    }
}

void CeresScanMatcher2D::Match(const Eigen::Vector2d& target_translation,
                               const transform::Rigid2d& initial_pose_estimate,
                               const sensor::PointCloud& point_cloud,
                               const Grid2D& grid,
                               transform::Rigid2d* const pose_estimate,
                               ceres::Solver::Summary* const summary) const {
  const bool use_enabled_weights = use_enabled_weights_.load();
  const double occupied_space_weight =
      use_enabled_weights ? options_.occupied_space_weight_when_enabled()
                          : options_.occupied_space_weight();
  const double translation_weight =
      use_enabled_weights ? options_.translation_weight_when_enabled()
                          : options_.translation_weight();
  const double rotation_weight =
      use_enabled_weights ? options_.rotation_weight_when_enabled()
                          : options_.rotation_weight();
  double ceres_pose_estimate[3] = {initial_pose_estimate.translation().x(),
                                   initial_pose_estimate.translation().y(),
                                   initial_pose_estimate.rotation().angle()};
  ceres::Problem problem;
  CHECK_GT(occupied_space_weight, 0.);
  switch (grid.GetGridType()) {
    case GridType::PROBABILITY_GRID:
      problem.AddResidualBlock(
          CreateOccupiedSpaceCostFunction2D(
              occupied_space_weight /
                  std::sqrt(static_cast<double>(point_cloud.size())),
              point_cloud, grid),
          nullptr /* loss function */, ceres_pose_estimate);
      break;
    case GridType::TSDF:
      problem.AddResidualBlock(
          CreateTSDFMatchCostFunction2D(
              occupied_space_weight /
                  std::sqrt(static_cast<double>(point_cloud.size())),
              point_cloud, static_cast<const TSDF2D&>(grid)),
          nullptr /* loss function */, ceres_pose_estimate);
      break;
  }
  CHECK_GT(translation_weight, 0.);
  problem.AddResidualBlock(
      TranslationDeltaCostFunctor2D::CreateAutoDiffCostFunction(
          translation_weight, target_translation),
      nullptr /* loss function */, ceres_pose_estimate);
  CHECK_GT(rotation_weight, 0.);
  problem.AddResidualBlock(
      RotationDeltaCostFunctor2D::CreateAutoDiffCostFunction(
          rotation_weight, ceres_pose_estimate[2]),
      nullptr /* loss function */, ceres_pose_estimate);

  ceres::Solve(ceres_solver_options_, &problem, summary);

  *pose_estimate = transform::Rigid2d(
      {ceres_pose_estimate[0], ceres_pose_estimate[1]}, ceres_pose_estimate[2]);
}

}  // namespace scan_matching
}  // namespace mapping
}  // namespace cartographer
