/*
 * File:        constraints.hpp
 * Description: Define velocity bounds and sampling deviations for MPPI.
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

#ifndef DUOJIN02_MPPI_CONTROLLER__MODELS__CONSTRAINTS_HPP_
#define DUOJIN02_MPPI_CONTROLLER__MODELS__CONSTRAINTS_HPP_

namespace duojin_mppi::models
{

/**
 * @struct duojin_mppi::models::ControlConstraints
 * @brief Constraints on control
 */
struct ControlConstraints
{
  float vx_max;
  float vx_min;
  float vy;
  float wz;
};

/**
 * @struct duojin_mppi::models::SamplingStd
 * @brief Noise parameters for sampling trajectories
 */
struct SamplingStd
{
  float vx;
  float vy;
  float wz;
};

}  // namespace duojin_mppi::models

#endif  // DUOJIN02_MPPI_CONTROLLER__MODELS__CONSTRAINTS_HPP_
