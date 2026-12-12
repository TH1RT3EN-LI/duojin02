/*
 * File:        critic_data.hpp
 * Description: Define the trajectory data shared by MPPI scoring functions.
 *
 * Author:      litianshun
 * Email:       litianshun.cn@gmail.com
 * Copyright:   Copyright (c) 2026 litianshun
 *
 * All rights reserved.
 *
 * The attribution above covers local changes only.
 */

// Copyright (c) 2022 Samsung Research America, @artofnothingness Alexey Budyakov
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef DJ_MPPI_CONTROLLER__CRITIC_DATA_HPP_
#define DJ_MPPI_CONTROLLER__CRITIC_DATA_HPP_

#include <memory>
#include "dj/mppi/cuda_optimizer.hpp"
#include <vector>
#include <xtensor/xtensor.hpp>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/goal_checker.hpp"
#include "dj/mppi/models/state.hpp"
#include "dj/mppi/models/trajectories.hpp"
#include "dj/mppi/models/path.hpp"
#include "dj/mppi/motion_models.hpp"


namespace dj::mppi
{

/**
 * @struct dj::mppi::CriticData
 * @brief Data to pass to critics for scoring, including state, trajectories, path, costs, and
 * important parameters to share
 */
struct CriticData
{
  const models::State & state;
  const models::Trajectories & trajectories;
  const models::Path & path;

  xt::xtensor<float, 1> & costs;
  float & model_dt;

  bool fail_flag;
  nav2_core::GoalChecker * goal_checker;
  std::shared_ptr<MotionModel> motion_model;
  std::optional<std::vector<bool>> path_pts_valid;
  std::optional<size_t> furthest_reached_path_point;
  CudaOptimizerCore *cuda_core{nullptr};
};

}  // namespace dj::mppi

#endif  // DJ_MPPI_CONTROLLER__CRITIC_DATA_HPP_
