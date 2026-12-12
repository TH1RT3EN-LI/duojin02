/*
 * File:        fine_modes.hpp
 * Description: Estimate local modes of the particle distribution in position and heading.
 *
 * Author:      litianshun
 * Email:       litianshun.cn@gmail.com
 * Copyright:   Copyright (c) 2026 litianshun
 *
 * All rights reserved.
 */

// SPDX-License-Identifier: LGPL-2.1-or-later
#ifndef NAV2_AMCL__PF__FINE_MODES_HPP_
#define NAV2_AMCL__PF__FINE_MODES_HPP_
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <tuple>
#include <vector>
#include "nav2_amcl/pf/posterior_snapshot.hpp"

namespace nav2_amcl {
struct FineModeSet {
  std::vector<PosteriorCluster> modes;
  double position_bandwidth{0.01}, yaw_bandwidth{0.017453292519943295};
  double separation_m{0.0};
  int selected{-1};
};

inline double modeWrap(double angle) {
  return std::remainder(angle, 2.0 * M_PI);
}

// Experimental binned Gaussian KDE watershed. Its scales describe diagnostic
// resolution, never sensor noise or physical accuracy. KLD is untouched.
inline FineModeSet resolveFineModes(const pf_sample_set_t &set, double position_bandwidth,
                                    double yaw_bandwidth) {
  if (!std::isfinite(position_bandwidth) || !std::isfinite(yaw_bandwidth) ||
      position_bandwidth <= 0 || yaw_bandwidth <= 0 || yaw_bandwidth > M_PI) {
    throw std::invalid_argument("fine mode bandwidths must be positive finite; yaw <= pi");
  }

  struct Cell {
    double mass{0}, x{0}, y{0}, cosine{0}, sine{0};
    pf_vector_t pose{};
  };

  std::map<std::tuple<double, double, double>, Cell> bins;
  for (int i = 0; i < set.sample_count; ++i) {
    const auto &particle = set.samples[i];
    if (!std::isfinite(particle.weight) || particle.weight < 0) {
      throw std::invalid_argument("invalid diagnostic particle weight");
    }
    if (particle.weight == 0) {
      continue;
    }
    if (!std::isfinite(particle.pose.v[0]) || !std::isfinite(particle.pose.v[1]) ||
        !std::isfinite(particle.pose.v[2])) {
      throw std::invalid_argument("invalid diagnostic particle pose");
    }
    auto &cell = bins[{std::floor(particle.pose.v[0] / (position_bandwidth * .5)),
                       std::floor(particle.pose.v[1] / (position_bandwidth * .5)),
                       std::floor(modeWrap(particle.pose.v[2]) / (yaw_bandwidth * .5))}];
    cell.mass += particle.weight;
    cell.x += particle.weight * particle.pose.v[0];
    cell.y += particle.weight * particle.pose.v[1];
    cell.cosine += particle.weight * std::cos(particle.pose.v[2]);
    cell.sine += particle.weight * std::sin(particle.pose.v[2]);
  }
  std::vector<Cell> cells;
  for (auto &item : bins) {
    auto cell = item.second;
    cell.pose = {{cell.x / cell.mass, cell.y / cell.mass, std::atan2(cell.sine, cell.cosine)}};
    cells.push_back(cell);
  }

  auto squared_distance = [&](const pf_vector_t &a, const pf_vector_t &b) {
    const double x = (a.v[0] - b.v[0]) / position_bandwidth,
                 y = (a.v[1] - b.v[1]) / position_bandwidth,
                 t = modeWrap(a.v[2] - b.v[2]) / yaw_bandwidth;
    return x * x + y * y + t * t;
  };

  const size_t cell_count = cells.size();
  std::vector<double> density(cell_count, 0);
  std::vector<int> parent(cell_count);
  for (size_t i = 0; i < cell_count; ++i)
    for (size_t j = 0; j < cell_count; ++j)
      density[i] += cells[j].mass * std::exp(-.5 * squared_distance(cells[i].pose, cells[j].pose));

  // Follow the steepest higher KDE neighbor within three bandwidths. Equal
  // density plateaus have a deterministic lexicographic tie rule, no RNG draw.
  for (size_t i = 0; i < cell_count; ++i) {
    parent[i] = static_cast<int>(i);
    double best_density = density[i];
    for (size_t j = 0; j < cell_count; ++j)
      if (squared_distance(cells[i].pose, cells[j].pose) <= 9.0 &&
          (density[j] > best_density ||
           (density[j] == best_density && j < static_cast<size_t>(parent[i])))) {
        parent[i] = j;
        best_density = density[j];
      }
  }

  auto root = [&](int i) {
    while (parent[i] != i) {
      i = parent[i];
    }
    return i;
  };
  std::map<int, int> mode_ids;
  for (size_t i = 0; i < cell_count; ++i) {
    const int root_index = root(i);
    if (!mode_ids.count(root_index))
      mode_ids[root_index] = mode_ids.size();
  }
  FineModeSet result;
  result.position_bandwidth = position_bandwidth;
  result.yaw_bandwidth = yaw_bandwidth;
  result.modes.resize(mode_ids.size(), {0.0, pf_vector_zero(), pf_matrix_zero(), true});
  std::vector<double> cosines(mode_ids.size(), 0), sines(mode_ids.size(), 0),
      min_yaw(mode_ids.size(), INFINITY), max_yaw(mode_ids.size(), -INFINITY);
  std::map<std::tuple<double, double, double>, int> labels;
  size_t cell_index = 0;
  for (const auto &item : bins)
    labels[item.first] = mode_ids[root(cell_index++)];
  auto label = [&](const pf_vector_t &pose) {
    return labels.at({std::floor(pose.v[0] / (position_bandwidth * .5)),
                      std::floor(pose.v[1] / (position_bandwidth * .5)),
                      std::floor(modeWrap(pose.v[2]) / (yaw_bandwidth * .5))});
  };

  double total_weight = 0;
  for (int i = 0; i < set.sample_count; ++i) {
    const auto &particle = set.samples[i];
    if (!(particle.weight > 0))
      continue;
    const int k = label(particle.pose);
    auto &mode = result.modes[k];
    mode.weight += particle.weight;
    total_weight += particle.weight;
    mode.mean.v[0] += particle.weight * particle.pose.v[0];
    mode.mean.v[1] += particle.weight * particle.pose.v[1];
    cosines[k] += particle.weight * std::cos(particle.pose.v[2]);
    sines[k] += particle.weight * std::sin(particle.pose.v[2]);
  }
  for (size_t k = 0; k < result.modes.size(); ++k) {
    auto &mode = result.modes[k];
    mode.mean.v[0] /= mode.weight;
    mode.mean.v[1] /= mode.weight;
    mode.mean.v[2] = std::atan2(sines[k], cosines[k]);
  }

  std::vector<double> yaw_offsets(mode_ids.size(), 0);
  for (int i = 0; i < set.sample_count; ++i) {
    const auto &particle = set.samples[i];
    if (!(particle.weight > 0))
      continue;
    const int k = label(particle.pose);
    const double d = modeWrap(particle.pose.v[2] - result.modes[k].mean.v[2]);
    yaw_offsets[k] += particle.weight * d / result.modes[k].weight;
    min_yaw[k] = std::min(min_yaw[k], d);
    max_yaw[k] = std::max(max_yaw[k], d);
  }
  for (size_t k = 0; k < result.modes.size(); ++k) {
    result.modes[k].mean.v[2] = modeWrap(result.modes[k].mean.v[2] + yaw_offsets[k]);
    result.modes[k].angular_chart_valid = max_yaw[k] - min_yaw[k] < M_PI;
  }

  for (int i = 0; i < set.sample_count; ++i) {
    const auto &particle = set.samples[i];
    if (!(particle.weight > 0))
      continue;
    auto &mode = result.modes[label(particle.pose)];
    double d[3] = {particle.pose.v[0] - mode.mean.v[0], particle.pose.v[1] - mode.mean.v[1],
                   modeWrap(particle.pose.v[2] - mode.mean.v[2])};
    for (int j = 0; j < 3; ++j)
      for (int k = 0; k < 3; ++k)
        mode.covariance.m[j][k] += particle.weight / mode.weight * d[j] * d[k];
  }
  for (size_t k = 0; k < result.modes.size(); ++k) {
    result.modes[k].weight /= total_weight;
    if (result.selected < 0 || result.modes[k].weight > result.modes[result.selected].weight)
      result.selected = k;
  }
  if (result.selected >= 0)
    for (size_t k = 0; k < result.modes.size(); ++k)
      if (static_cast<int>(k) != result.selected)
        result.separation_m = std::max(
            result.separation_m,
            std::hypot(result.modes[k].mean.v[0] - result.modes[result.selected].mean.v[0],
                       result.modes[k].mean.v[1] - result.modes[result.selected].mean.v[1]));
  return result;
}
} // namespace nav2_amcl
#endif
