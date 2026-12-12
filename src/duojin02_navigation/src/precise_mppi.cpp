/*
 * File:        precise_mppi.cpp
 * Description: Combine MPPI control with precise path tracking and final goal alignment.
 *
 * Author:      litianshun
 * Email:       litianshun.cn@gmail.com
 * Copyright:   Copyright (c) 2026 litianshun
 *
 * All rights reserved.
 */

#include "duojin02_navigation/tracking.hpp"
#include "duojin02_navigation/task_goal_contract.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include "duojin02_navigation/velocity_limits.hpp"
#include "duojin02_navigation/local_grid_snapshot.hpp"
#include "duojin02_navigation/path_target.hpp"
#include "duojin02_navigation/gpu_geometry.hpp"
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <chrono>
#include <cstring>
#include <duojin02_mppi_controller/controller.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.h>
#include <mutex>

namespace duojin02_navigation {
class PreciseMPPI : public duojin02_mppi_controller::MPPIController {
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name,
                 const std::shared_ptr<tf2_ros::Buffer> tf,
                 const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
    duojin02_mppi_controller::MPPIController::configure(parent, name, tf, costmap);
    statistics_ = {};
    compute_fault_latched_ = false;
    auto node = parent.lock();
    // Passive contracts: no admission thresholds or command sources are added.
    contract_publisher_ = node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "task_state_at_control", rclcpp::QoS(10));
    goal_contract_subscription_ = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "task_goal_contract", rclcpp::QoS(1).transient_local(),
        [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(limits_mutex_);
          for (const auto &status : msg->status) if (status.name == "navigation/task_goal") {
            goal_contract_.clear();
            for (const auto &field : status.values) goal_contract_[field.key] = field.value;
          }
        });
    estimate_contract_subscription_ = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "amcl_estimate_contract", rclcpp::QoS(10),
        [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(limits_mutex_);
          for (const auto &status : msg->status) if (status.name == "amcl/estimate_contract") {
            estimate_contract_.clear();
            for (const auto &field : status.values) estimate_contract_[field.key] = field.value;
            estimate_contract_receipt_steady_ns_ = steadyNowNs();
          }
        });
    limits_.configure({node->get_parameter(name + ".vx_max").as_double(),
                       node->get_parameter(name + ".vx_min").as_double(),
                       node->get_parameter(name + ".vy_max").as_double(),
                       node->get_parameter(name + ".wz_max").as_double()});
    const double max_speed = limits_.configured().vx_max;
    if (!node->has_parameter(name + ".narrow_speed_max"))
      node->declare_parameter(name + ".narrow_speed_max", max_speed);
    const double narrow_speed = node->get_parameter(name + ".narrow_speed_max").as_double();
    if (!std::isfinite(narrow_speed) || narrow_speed < 0)
      throw std::invalid_argument("PreciseMPPI narrow_speed_max must be finite and nonnegative");
    narrow_speed_ = std::min(narrow_speed, max_speed);
    geometry_.reset();
    const GeometryOptions defaults;
    auto startup_parameter = [&](const std::string &key, const rclcpp::ParameterValue &value) {
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.read_only = true;
      descriptor.description = "Geometry backend startup setting; reconfigure to change.";
      const auto parameter = name + "." + key;
      if (!node->has_parameter(parameter))
        node->declare_parameter(parameter, value, descriptor);
      else if (!node->describe_parameter(parameter).read_only) {
        const auto configured = node->get_parameter(parameter).get_parameter_value();
        node->undeclare_parameter(parameter);
        node->declare_parameter(parameter, configured, descriptor, true);
      }
    };
    startup_parameter("use_gpu", rclcpp::ParameterValue(defaults.use_gpu));
    startup_parameter("gpu_minimum_work",
                      rclcpp::ParameterValue(static_cast<int64_t>(defaults.minimum_work)));
    const bool use_gpu = node->get_parameter(name + ".use_gpu").as_bool();
    const auto work = node->get_parameter(name + ".gpu_minimum_work").as_int();
    if (work < 0)
      throw std::invalid_argument("GPU geometry requires nonnegative gpu_minimum_work");
    if (use_gpu) {
      geometry_ =
          std::make_unique<GeometryCompute>(GeometryOptions{true, static_cast<uint64_t>(work)});
      if (geometry_->available())
        RCLCPP_INFO(logger_,
                    "GPU geometry enabled: %s; batched centering and braking checks; "
                    "CUDA-capable MPPI core enabled",
                    geometry_->deviceName().c_str());
      else
        RCLCPP_WARN(
            logger_,
            "GPU geometry unavailable (%s); using original CPU geometry and configured MPPI core",
            geometry_->deviceName().c_str());
    } else
      RCLCPP_INFO(logger_, "use_gpu=false: original CPU geometry and configured MPPI core");
  }

  void activate() override {
    duojin02_mppi_controller::MPPIController::activate();
    if (contract_publisher_) contract_publisher_->on_activate();
  }
  void deactivate() override {
    if (contract_publisher_) contract_publisher_->on_deactivate();
    duojin02_mppi_controller::MPPIController::deactivate();
  }

  void cleanup() override {
    RCLCPP_INFO(logger_, "TASK_CONTRACT_SUMMARY record_failures=%lu", contract_record_failures_);
    RCLCPP_INFO(logger_,
                "CUDA_LOCAL_CONTROLLER_SUMMARY cycles=%lu compute_failures=%lu exceptions=%lu "
                "fault_latched_stops=%lu "
                "direct_commands=%lu tracking_commands=%lu native_mppi_calls=%lu "
                "cycle_mean_ms=%.6f cycle_max_ms=%.6f cycle_p50_upper_ms=%.3f "
                "cycle_p95_upper_ms=%.3f cycle_p99_upper_ms=%.3f",
                statistics_.cycles, statistics_.compute_failures, statistics_.exceptions,
                statistics_.fault_latched_stops,
                statistics_.direct_commands, statistics_.tracking_commands,
                statistics_.native_mppi_calls,
                statistics_.cycles ? statistics_.total_cycle_ms / statistics_.cycles : 0,
                statistics_.max_cycle_ms, statistics_.cycleQuantileUpperBound(.50),
                statistics_.cycleQuantileUpperBound(.95),
                statistics_.cycleQuantileUpperBound(.99));
    RCLCPP_INFO(logger_,
                "CUDA_LOCAL_GEOMETRY_BRANCHES direct_cpu_batches=%lu direct_cuda_batches=%lu "
                "centering_cpu_batches=%lu centering_cuda_batches=%lu ranking_cpu_rechecks=%lu "
                "braking_cpu_sweeps=%lu braking_cpu_batches=%lu braking_cuda_batches=%lu "
                "braking_batched_poses=%lu "
                "braking_measured_stops=%lu braking_first_scale_accepts=%lu "
                "braking_final_cpu_candidates=%lu braking_final_cpu_rejections=%lu",
                statistics_.direct_cpu_batches, statistics_.direct_cuda_batches,
                statistics_.centering_cpu_batches, statistics_.centering_cuda_batches,
                statistics_.ranking_cpu_rechecks, statistics_.braking_cpu_sweeps,
                statistics_.braking_cpu_batches, statistics_.braking_cuda_batches,
                statistics_.braking_batched_poses,
                statistics_.braking_measured_stops, statistics_.braking_first_scale_accepts,
                statistics_.braking_final_cpu_candidates,
                statistics_.braking_final_cpu_rejections);
    if (geometry_) {
      const auto &statistics = geometry_->statistics();
      RCLCPP_INFO(logger_, "GPU_GEOMETRY_SUMMARY cuda_batches=%lu boundary_rechecks=%lu",
                  statistics.cuda_batches, statistics.boundary_rechecks);
    }
    geometry_.reset();
    goal_contract_subscription_.reset();
    estimate_contract_subscription_.reset();
    contract_publisher_.reset();
    goal_contract_.clear();
    estimate_contract_.clear();
    duojin02_mppi_controller::MPPIController::cleanup();
  }

  void setPlan(const nav_msgs::msg::Path &path) override {
    std::lock_guard<std::mutex> lock(limits_mutex_);
    duojin02_mppi_controller::MPPIController::setPlan(path);
    target_path_.setPath(path);
    have_goal_ = !path.poses.empty();
    if (have_goal_)
      goal_ = path.poses.back();
  }

  void setSpeedLimit(const double &limit, const bool &percentage) override {
    std::lock_guard<std::mutex> lock(limits_mutex_);
    requested_limit_ = limit;
    requested_percentage_ = percentage;
    if (!limits_.update(limit, percentage))
      RCLCPP_WARN(
          logger_,
          "Invalid speed limit: all motion is stopped until a valid limit or reset is received");
    applyNativeLimit();
  }

  geometry_msgs::msg::TwistStamped
  computeVelocityCommands(const geometry_msgs::msg::PoseStamped &pose,
                          const geometry_msgs::msg::Twist &speed,
                          nav2_core::GoalChecker *checker) override {
    // Start before taking the controller mutex and before snapshot construction:
    // scene upload, GPU synchronization/readback and CPU rechecks are included.
    const auto cycle_start = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(limits_mutex_);
    CycleTimer timer{statistics_, cycle_start};
    control_consumed_steady_ns_ = steadyNowNs();
    goal_transform_trace_ = {};
    have_consumed_goal_ = false;
    control_boundary_steady_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
        cycle_start.time_since_epoch()).count();
    try {
      auto command = computeCommand(pose, speed, checker);
      recordTaskState(pose, speed, command);
      return command;
    } catch (const duojin_mppi::OptimizerComputeError &error) {
      ++statistics_.compute_failures;
      compute_fault_latched_ = true;
      RCLCPP_ERROR_THROTTLE(logger_, *clock_, 2000, "MPPI device computation stopped motion: %s", error.what());
      const auto command = stopped(pose);
      recordTaskState(pose, speed, command);
      return command;
    } catch (const ComputeFailure &error) {
      ++statistics_.compute_failures;
      compute_fault_latched_ = true;
      RCLCPP_ERROR_THROTTLE(logger_, *clock_, 2000, "GPU geometry stopped motion: %s",
                            error.what());
      const auto command = stopped(pose);
      recordTaskState(pose, speed, command);
      return command;
    } catch (...) {
      ++statistics_.exceptions;
      throw;
    }
  }

  ControllerGeometryStatistics controllerStatistics() {
    std::lock_guard<std::mutex> lock(limits_mutex_);
    return statistics_;
  }

private:
  struct CycleTimer {
    ControllerGeometryStatistics &statistics;
    std::chrono::steady_clock::time_point start{std::chrono::steady_clock::now()};
    ~CycleTimer() {
      statistics.recordCycle(
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
              .count());
    }
  };
  geometry_msgs::msg::TwistStamped computeCommand(const geometry_msgs::msg::PoseStamped &pose,
                                                  const geometry_msgs::msg::Twist &speed,
                                                  nav2_core::GoalChecker *checker) {
    if (compute_fault_latched_) {
      ++statistics_.fault_latched_stops;
      return stopped(pose);
    }
    if (!refreshLimits())
      return stopped(pose);
    if (limits_.stopped())
      return stopped(pose);
    if (!snapshot(pose, speed))
      return stopped(pose);
    geometry_msgs::msg::PoseStamped target;
    try {
      if (!have_goal_)
        return sampledCommand(pose, speed, checker);
      auto goal = goal_;
      goal.header.stamp = pose.header.stamp;
      tf2::doTransform(
          goal, target,
          freshTransform(pose.header.frame_id, goal.header.frame_id, pose.header.stamp,
                         &goal_transform_trace_));
    } catch (const tf2::TransformException &) {
      return sampledCommand(pose, speed, checker);
    }
    consumed_goal_target_ = target;
    have_consumed_goal_ = true;
    const double distance = std::hypot(target.pose.position.x - pose.pose.position.x,
                                       target.pose.position.y - pose.pose.position.y);
    if (distance <= .45 && directApproachClear(pose, target)) {
      ++statistics_.direct_commands;
      return checked(converge(pose, target, true), pose, speed);
    }

    if (trackingTarget(pose, target, speed)) {
      ++statistics_.tracking_commands;
      return checked(converge(pose, target, false), pose, speed);
    }
    try {
      return sampledCommand(pose, speed, checker);
    } catch (const std::runtime_error &error) {
      if (std::string(error.what()) != "Optimizer fail to compute path")
        throw;
      if (trackingTarget(pose, target, speed)) {
        ++statistics_.tracking_commands;
        return checked(converge(pose, target, false), pose, speed);
      }
      throw;
    }
  }

  geometry_msgs::msg::TwistStamped converge(const geometry_msgs::msg::PoseStamped &pose,
                                            const geometry_msgs::msg::PoseStamped &target,
                                            bool docking) {
    const double dx = target.pose.position.x - pose.pose.position.x,
                 dy = target.pose.position.y - pose.pose.position.y;
    const double yaw = tf2::getYaw(pose.pose.orientation),
                 dyaw = std::remainder(tf2::getYaw(target.pose.orientation) - yaw, 2 * M_PI);

    const bool narrow = nearObstacle(pose) || nearObstacle(target);
    auto rotation = target;
    rotation.pose.position = pose.pose.position;
    const bool align_first =
        !docking && narrow && std::abs(dyaw) > .03 && directApproachClear(pose, rotation);
    const double vx = align_first ? 0 : 2.0 * (std::cos(yaw) * dx + std::sin(yaw) * dy);
    const double vy = align_first ? 0 : 2.0 * (-std::sin(yaw) * dx + std::cos(yaw) * dy);
    const auto &bounds = limits_.effective();
    const double reverse_speed = -bounds.vx_min;
    double cap = std::min(bounds.vx_max, narrow ? narrow_speed_ : limits_.configured().vx_max);
    if (docking)
      cap = std::min(cap, std::sqrt(.6 * std::max(0.0, std::hypot(dx, dy) - .001)));
    cap *= std::clamp(1.0 - std::abs(dyaw), .2, 1.0);

    const double cx = narrow ? std::clamp(vx, -std::min(reverse_speed, cap), cap) : vx;
    const double cy =
        narrow ? std::clamp(vy, -std::min(bounds.vy_max, cap), std::min(bounds.vy_max, cap)) : vy;
    const double lateral_scale = std::abs(cy) < 1e-12 ? 1.0
                                                      : std::min(bounds.vy_max, bounds.vx_max) /
                                                            std::max(.001, std::abs(cy));
    const double scale =
        std::min({1.0, cap / std::max(.001, std::hypot(cx, cy)), lateral_scale,
                  (cx < 0 ? reverse_speed : bounds.vx_max) / std::max(.001, std::abs(cx))});
    geometry_msgs::msg::TwistStamped result;
    result.header = pose.header;
    result.twist.linear.x = cx * scale;
    result.twist.linear.y = cy * scale;
    const double temporal_scale =
        narrow && !align_first && !docking
            ? std::min(1.0, std::hypot(result.twist.linear.x, result.twist.linear.y) /
                                std::max(.001, 2 * std::hypot(dx, dy)))
            : 1.0;
    const double yaw_cap = std::min(bounds.wz_max, narrow ? .15 : .45);
    result.twist.angular.z = std::clamp(1.8 * dyaw * temporal_scale, -yaw_cap, yaw_cap);
    return result;
  }

  bool nearObstacle(const geometry_msgs::msg::PoseStamped &pose) {
    return grid_.nearObstacle(pose.pose.position.x, pose.pose.position.y);
  }

  bool trackingTarget(const geometry_msgs::msg::PoseStamped &pose,
                      geometry_msgs::msg::PoseStamped &target,
                      const geometry_msgs::msg::Twist &speed) {
    if (!pathTarget(pose, target, speed))
      return false;

    if (nearObstacle(pose) || nearObstacle(target)) {
      auto fixed_heading = target;
      fixed_heading.pose.orientation = pose.pose.orientation;
      const double delta = std::remainder(
          tf2::getYaw(target.pose.orientation) - tf2::getYaw(pose.pose.orientation), 2 * M_PI);
      if (std::abs(delta) > .08 && centeredTarget(pose, fixed_heading)) {
        target = fixed_heading;
        return true;
      }
      return centeredTarget(pose, target);
    }

    auto fixed_heading = target;
    fixed_heading.pose.orientation = pose.pose.orientation;
    if (directApproachClear(pose, fixed_heading)) {
      target = fixed_heading;
      return true;
    }
    return directApproachClear(pose, target);
  }

  bool pathTarget(const geometry_msgs::msg::PoseStamped &pose,
                  geometry_msgs::msg::PoseStamped &target, const geometry_msgs::msg::Twist &speed) {
    if (target_path_.empty())
      return false;
    try {
      const auto tf =
          freshTransform(pose.header.frame_id, target_path_.frameId(), pose.header.stamp);
      return target_path_.select(pose, tf, speed, target);
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  bool directApproachClear(const geometry_msgs::msg::PoseStamped &a,
                           const geometry_msgs::msg::PoseStamped &b) {
    const double yaw = tf2::getYaw(a.pose.orientation),
                 delta = std::remainder(tf2::getYaw(b.pose.orientation) - yaw, 2 * M_PI);
    const double dx = b.pose.position.x - a.pose.position.x,
                 dy = b.pose.position.y - a.pose.position.y;
    double radius = 0;
    for (const auto &p : polygon_)
      radius = std::max(radius, std::hypot(p.x, p.y));
    const int steps = std::max(
        1, static_cast<int>(std::ceil((std::hypot(dx, dy) + radius * std::abs(delta)) / .004)));
    if (geometry_ && geometry_->willUseCuda(steps + 1)) {
      std::vector<Pose> poses;
      poses.reserve(steps + 1);
      for (int i = 0; i <= steps; ++i) {
        const double f = static_cast<double>(i) / steps;
        poses.push_back({a.pose.position.x + f * dx, a.pose.position.y + f * dy, yaw + f * delta});
      }
      const auto result = geometry_->evaluate(poses, .010);
      if (result.used_cuda)
        ++statistics_.direct_cuda_batches;
      else
        ++statistics_.direct_cpu_batches;
      return std::none_of(result.collisions.begin(), result.collisions.end(),
                          [](uint8_t hit) { return hit != 0; });
    }
    ++statistics_.direct_cpu_batches;
    for (int i = 0; i <= steps; ++i) {
      const double f = static_cast<double>(i) / steps;
      if (collision({a.pose.position.x + f * dx, a.pose.position.y + f * dy, yaw + f * delta},
                    polygon_, obstacles_, .010))
        return false;
    }
    return true;
  }

  geometry_msgs::msg::TransformStamped freshTransform(const std::string &destination,
                                                      const std::string &source,
                                                      const builtin_interfaces::msg::Time &stamp,
                                                      GoalTransformTrace *trace = nullptr) {
    if (trace) {
      trace->source_frame = source;
      trace->destination_frame = destination;
      trace->query_stamp_ns = rclcpp::Time(stamp).nanoseconds();
      trace->status = "lookup_failed";
    }
    try {
      const auto tf = tf_buffer_->lookupTransform(destination, source, stamp, tf2::durationFromSec(.005));
      if (trace) {
        trace->status = "exact_query";
        trace->used_stamp_ns = rclcpp::Time(tf.header.stamp).nanoseconds();
      }
      return tf;
    } catch (const tf2::TransformException &) {
      const auto tf = tf_buffer_->lookupTransform(destination, source, tf2::TimePointZero);

      if (std::abs((rclcpp::Time(stamp) - rclcpp::Time(tf.header.stamp)).seconds()) > .20)
        throw;
      if (trace) {
        trace->status = "latest_fallback";
        trace->used_stamp_ns = rclcpp::Time(tf.header.stamp).nanoseconds();
      }
      return tf;
    }
  }

  static int64_t steadyNowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void recordTaskState(const geometry_msgs::msg::PoseStamped &pose,
                       const geometry_msgs::msg::Twist &speed,
                       const geometry_msgs::msg::TwistStamped &command) noexcept {
    try {
      if (!contract_publisher_) return;
      ContractFields fields;
      fields["schema"] = "state_at_control.v1";
      fields["contract_record_failures"] = std::to_string(contract_record_failures_);
      fields["control_boundary_steady_ns"] = std::to_string(control_boundary_steady_ns_);
      fields["control_consumed_steady_ns"] = std::to_string(control_consumed_steady_ns_);
      fields["command_available_steady_ns"] = std::to_string(steadyNowNs());
      fields["steady_clock_scope"] = "host_monotonic";
      fields["pose_stamp_ns"] = std::to_string(rclcpp::Time(pose.header.stamp).nanoseconds());
      fields["pose_frame"] = pose.header.frame_id;
      fields["pose_x"] = contractNumber(pose.pose.position.x);
      fields["pose_y"] = contractNumber(pose.pose.position.y);
      fields["pose_yaw"] = contractNumber(tf2::getYaw(pose.pose.orientation));
      fields["measured_twist_source_stamp_ns"] = "unknown_nav2_interface_has_no_stamp";
      fields["task_error_semantics"] = "base_footprint_relative_to_consumed_virtual_goal";
      if (have_consumed_goal_) {
        const double yaw = tf2::getYaw(pose.pose.orientation);
        const double dx = consumed_goal_target_.pose.position.x - pose.pose.position.x;
        const double dy = consumed_goal_target_.pose.position.y - pose.pose.position.y;
        fields["task_error_x"] = contractNumber(std::cos(yaw)*dx + std::sin(yaw)*dy);
        fields["task_error_y"] = contractNumber(-std::sin(yaw)*dx + std::cos(yaw)*dy);
        fields["task_error_yaw"] = contractNumber(std::remainder(
            tf2::getYaw(consumed_goal_target_.pose.orientation)-yaw, 2*M_PI));
      }
      fields["measured_vx"] = contractNumber(speed.linear.x);
      fields["measured_vy"] = contractNumber(speed.linear.y);
      fields["measured_wz"] = contractNumber(speed.angular.z);
      fields["requested_vx"] = contractNumber(command.twist.linear.x);
      fields["requested_vy"] = contractNumber(command.twist.linear.y);
      fields["requested_wz"] = contractNumber(command.twist.angular.z);
      fields["command_queue"] = "unknown";
      fields["actuator_model"] = "uncalibrated_preserved_existing_control";
      fields["task_uncertainty"] = "unknown";
      fields["physical_arrival_guarantee"] = "unknown";
      fields["state_propagation"] = "controller_supplied_pose_no_additional_v_tau";
      fields["goal_transform"] = goal_transform_trace_.status;
      fields["goal_transform_source"] = goal_transform_trace_.source_frame;
      fields["goal_transform_destination"] = goal_transform_trace_.destination_frame;
      fields["goal_transform_query_ns"] = std::to_string(goal_transform_trace_.query_stamp_ns);
      fields["goal_transform_used_ns"] = std::to_string(goal_transform_trace_.used_stamp_ns);
      bool matched = false;
      if (have_goal_) {
        const auto &p = goal_.pose.position;
        const auto &q = goal_.pose.orientation;
        fields["plan_endpoint_frame"] = goal_.header.frame_id;
        fields["plan_endpoint_x"] = contractNumber(p.x);
        fields["plan_endpoint_y"] = contractNumber(p.y);
        fields["plan_endpoint_yaw"] = contractNumber(tf2::getYaw(q));
        matched = sameRequestedEndpoint(goal_contract_, goal_.header.frame_id,
                                        p.x, p.y, q.x, q.y, q.z, q.w);
      }
      fields["goal_identity_association"] = "unverified_no_action_goal_id";
      fields["goal_migration"] = "original_frozen_metadata_no_automatic_migration";
      const auto goal_map = goal_contract_.find("map_identity");
      const auto estimate_map = estimate_contract_.find("map_identity");
      fields["map_identity_consistency"] =
          goal_map == goal_contract_.end() || estimate_map == estimate_contract_.end() ||
          goal_map->second == "unknown" || estimate_map->second == "unknown" ? "unknown" :
          (goal_map->second == estimate_map->second ? "equal" : "mismatch_diagnostic_only");
      fields["original_request_association"] = matched ? "exact_endpoint_pose_match_action_identity_unknown" : "unmatched_or_unavailable";
      for (const auto &field : goal_contract_) fields["observed_goal." + field.first] = field.second;
      // The ROS TF and diagnostics are independent topics. Do not claim this
      // latest diagnostic is the atomically consumed correction version.
      fields["estimate_association"] = "latest_received_diagnostic_not_atomic_with_tf";
      fields["estimate_receipt_steady_ns"] = std::to_string(estimate_contract_receipt_steady_ns_);
      for (const auto &field : estimate_contract_) fields["observed_estimate." + field.first] = field.second;
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.name = "navigation/state_at_control";
      status.message = "metadata_only_uncalibrated";
      for (const auto &field : fields) {
        diagnostic_msgs::msg::KeyValue value;
        value.key = field.first;
        value.value = field.second;
        status.values.push_back(std::move(value));
      }
      diagnostic_msgs::msg::DiagnosticArray message;
      message.header.stamp = clock_->now();
      message.status.push_back(std::move(status));
      contract_publisher_->publish(message);
    } catch (...) {
      // Observation failure must not change the already computed command.
      ++contract_record_failures_;
    }
  }

  geometry_msgs::msg::TwistStamped stopped(const geometry_msgs::msg::PoseStamped &pose) {
    geometry_msgs::msg::TwistStamped result;
    result.header = pose.header;
    return result;
  }

  bool snapshot(const geometry_msgs::msg::PoseStamped &pose,
                const geometry_msgs::msg::Twist &speed) {
    if (!std::isfinite(speed.linear.x + speed.linear.y + speed.angular.z + pose.pose.position.x +
                       pose.pose.position.y + tf2::getYaw(pose.pose.orientation))) {
      RCLCPP_WARN_THROTTLE(costmap_ros_->get_logger(), *costmap_ros_->get_clock(), 2000,
                           "Local motion stopped: non-finite pose or measured velocity");
      return false;
    }
    auto map = costmap_ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    polygon_.clear();
    for (const auto &p : costmap_ros_->getRobotFootprint())
      polygon_.push_back({p.x, p.y});
    const auto &configured = limits_.configured();
    const double extent = localSnapshotExtent(
        polygon_, configured.vx_max, -configured.vx_min, configured.vy_max,
        {speed.linear.x, speed.linear.y, speed.angular.z}, map->getResolution());
    const double x = pose.pose.position.x, y = pose.pose.position.y;
    if (pose.header.frame_id != costmap_ros_->getGlobalFrameID() || !std::isfinite(extent) ||
        x - extent < map->getOriginX() || y - extent < map->getOriginY() ||
        x + extent > map->getOriginX() + map->getSizeInMetersX() ||
        y + extent > map->getOriginY() + map->getSizeInMetersY()) {
      RCLCPP_WARN_THROTTLE(
          costmap_ros_->get_logger(), *costmap_ros_->get_clock(), 2000,
          "Local snapshot rejected: frame %s expected %s, pose %.3f %.3f, extent %.3f, origin %.3f %.3f, size %.3f %.3f",
          pose.header.frame_id.c_str(), costmap_ros_->getGlobalFrameID().c_str(), x, y, extent,
          map->getOriginX(), map->getOriginY(), map->getSizeInMetersX(), map->getSizeInMetersY());
      return false;
    }
    int lx = 0, ly = 0, ux = 0, uy = 0;
    map->worldToMapEnforceBounds(x - extent, y - extent, lx, ly);
    map->worldToMapEnforceBounds(x + extent, y + extent, ux, uy);
    grid_.width = ux - lx + 1;
    grid_.height = uy - ly + 1;
    grid_.resolution = map->getResolution();
    grid_.origin_x = map->getOriginX();
    grid_.origin_y = map->getOriginY();
    grid_.crop_x = lx;
    grid_.crop_y = ly;
    grid_.data.resize(static_cast<size_t>(grid_.width) * grid_.height);
    for (unsigned int row = 0; row < grid_.height; ++row)
      std::memcpy(grid_.data.data() + row * grid_.width,
                  map->getCharMap() + (ly + row) * map->getSizeInCellsX() + lx, grid_.width);
    lock.unlock();
    obstacles_.clear();
    for (unsigned int cy = 0; cy < grid_.height; ++cy)
      for (unsigned int cx = 0; cx < grid_.width; ++cx) {
        if (grid_.data[cy * grid_.width + cx] < nav2_costmap_2d::LETHAL_OBSTACLE)
          continue;
        const double wx = grid_.origin_x + (cx + grid_.crop_x + .5) * grid_.resolution;
        const double wy = grid_.origin_y + (cy + grid_.crop_y + .5) * grid_.resolution;
        obstacles_.push_back({wx, wy, grid_.resolution * std::sqrt(2.0) / 2});
      }
    if (geometry_ && geometry_->available() && !polygon_.empty())
      geometry_->setScene(polygon_, obstacles_);
    return !polygon_.empty();
  }

  bool centeredTarget(const geometry_msgs::msg::PoseStamped &pose,
                      geometry_msgs::msg::PoseStamped &target) {
    const double dx = target.pose.position.x - pose.pose.position.x,
                 dy = target.pose.position.y - pose.pose.position.y;
    const double length = std::hypot(dx, dy);
    if (length < .01)
      return directApproachClear(pose, target);
    const Pose start{pose.pose.position.x, pose.pose.position.y,
                     tf2::getYaw(pose.pose.orientation)};
    const Pose end{target.pose.position.x, target.pose.position.y,
                   tf2::getYaw(target.pose.orientation)};
    for (double lookahead : {1.0, .65, .4}) {
      const auto samples = centeringCandidates(start, end, lookahead);
      std::vector<Pose> poses;
      for (const auto &sample : samples)
        poses.push_back(sample.pose);
      std::vector<double> clearances;
      bool recheck_ranking = false;
      if (geometry_ && geometry_->willUseCuda(poses.size())) {
        const auto result = geometry_->clearance(poses);
        clearances = result.clearances;
        if (clearances.size() != samples.size())
          throw ComputeFailure("Incomplete centered-target clearance batch");
        if (result.used_cuda) {
          ++statistics_.centering_cuda_batches;
          // Scores, including the offset penalty, determine the stable order.
          // Recompute the whole small group if numerical intervals overlap.
          recheck_ranking = result.clearance_error_bounds.size() != samples.size();
          for (size_t i = 0; i < samples.size() && !recheck_ranking; ++i) {
            const double a = clearances[i] - .05 * std::abs(samples[i].offset);
            const double a_error = result.clearance_error_bounds[i];
            recheck_ranking = !std::isfinite(a) || !std::isfinite(a_error) || a_error < 0;
            for (size_t j = 0; j < i && !recheck_ranking; ++j) {
              const double b = clearances[j] - .05 * std::abs(samples[j].offset);
              recheck_ranking = std::abs(a - b) <=
                                std::max(1e-9, a_error + result.clearance_error_bounds[j]);
            }
          }
        } else
          ++statistics_.centering_cpu_batches;
      } else {
        ++statistics_.centering_cpu_batches;
        for (const auto &sample : samples)
          clearances.push_back(footprintClearance(sample.pose, polygon_, obstacles_));
      }
      if (recheck_ranking) {
        statistics_.ranking_cpu_rechecks += samples.size();
        for (size_t i = 0; i < samples.size(); ++i)
          clearances[i] = footprintClearance(samples[i].pose, polygon_, obstacles_);
      }
      std::vector<std::pair<double, geometry_msgs::msg::PoseStamped>> candidates;
      for (size_t i = 0; i < samples.size(); ++i) {
        auto candidate = target;
        candidate.pose.position.x = samples[i].pose.x;
        candidate.pose.position.y = samples[i].pose.y;
        candidates.emplace_back(clearances[i] - .05 * std::abs(samples[i].offset), candidate);
      }
      std::stable_sort(candidates.begin(), candidates.end(),
                       [](const auto &a, const auto &b) { return a.first > b.first; });
      for (const auto &candidate : candidates)
        if (directApproachClear(pose, candidate.second)) {
          target = candidate.second;
          return true;
        }
    }
    return false;
  }

  geometry_msgs::msg::TwistStamped checked(geometry_msgs::msg::TwistStamped result,
                                           const geometry_msgs::msg::PoseStamped &pose,
                                           const geometry_msgs::msg::Twist &speed) {
    if (!std::isfinite(result.twist.linear.x + result.twist.linear.y + result.twist.angular.z))
      return stopped(pose);
    const auto bounded =
        limits_.clamp({result.twist.linear.x, result.twist.linear.y, result.twist.angular.z});
    result.twist.linear.x = bounded.x;
    result.twist.linear.y = bounded.y;
    result.twist.angular.z = bounded.yaw;
    const Pose start{pose.pose.position.x, pose.pose.position.y,
                     tf2::getYaw(pose.pose.orientation)};
    const Velocity measured{speed.linear.x, speed.linear.y, speed.angular.z};
    if (brakingCollision(start, measured)) {
      ++statistics_.braking_measured_stops;
      RCLCPP_WARN_THROTTLE(
          costmap_ros_->get_logger(), *costmap_ros_->get_clock(), 2000,
          "Local measured braking rejected: %zu cells, clearance %.3f, velocity %.3f %.3f %.3f",
          obstacles_.size(), footprintClearance(start, polygon_, obstacles_), measured.x,
          measured.y, measured.yaw);
      return stopped(pose);
    }
    const Velocity command{result.twist.linear.x, result.twist.linear.y, result.twist.angular.z};
    auto requested = [&](double scale) {
      return Velocity{command.x * scale, command.y * scale, command.yaw * scale};
    };
    auto cpu_clear = [&](double scale) {
      for (const auto &velocity : brakingCandidateVelocities(requested(scale), measured))
        if (brakingCollision(start, velocity))
          return false;
      return true;
    };
    auto accepted = [&](double scale) {
      result.twist.linear.x *= scale;
      result.twist.linear.y *= scale;
      result.twist.angular.z *= scale;
      return result;
    };
    // Keep the common clear case and the measured-velocity stop on CPU. This
    // avoids upload/launch/readback when the original early exit is cheapest.
    if (cpu_clear(brakingScales.front())) {
      ++statistics_.braking_first_scale_accepts;
      return result;
    }
    size_t estimated_poses = 0;
    if (geometry_ && geometry_->available())
      for (size_t i = 1; i < brakingScales.size(); ++i)
        for (const auto &velocity :
             brakingCandidateVelocities(requested(brakingScales[i]), measured))
          estimated_poses += brakingSweepSampleCountEstimate(velocity, polygon_, .2, .4, .8);
    if (geometry_ && geometry_->willUseCuda(estimated_poses)) {
      std::vector<Pose> poses;
      std::vector<double> margins;
      std::vector<GeometryWorldBounds> bounds;
      std::array<std::pair<size_t, size_t>, 7> candidate_ranges;
      for (size_t i = 1; i < brakingScales.size(); ++i) {
        const size_t begin = poses.size();
        for (const auto &velocity :
             brakingCandidateVelocities(requested(brakingScales[i]), measured)) {
          const auto samples = brakingSweepSamples(start, velocity, polygon_, .010, .2, .4, .8);
          poses.insert(poses.end(), samples.poses.begin(), samples.poses.end());
          margins.insert(margins.end(), samples.poses.size(), samples.margin);
          bounds.insert(bounds.end(), samples.poses.size(),
                         {samples.min_x, samples.min_y, samples.max_x, samples.max_y});
        }
        candidate_ranges[i - 1] = {begin, poses.size()};
      }
      if (geometry_->willUseCuda(poses.size())) {
        const auto batch = geometry_->evaluate(poses, margins, bounds);
        if (batch.collisions.size() != poses.size())
          throw ComputeFailure("Incomplete braking candidate collision batch");
        if (batch.used_cuda) {
          ++statistics_.braking_cuda_batches;
          statistics_.braking_batched_poses += poses.size();
        } else
          ++statistics_.braking_cpu_batches;
        for (size_t i = 1; i < brakingScales.size(); ++i) {
          const auto range = candidate_ranges[i - 1];
          const bool hit = std::any_of(batch.collisions.begin() + range.first,
                                      batch.collisions.begin() + range.second,
                                      [](uint8_t value) { return value != 0; });
          if (!hit) {
            ++statistics_.braking_final_cpu_candidates;
            // CUDA is a candidate evaluator. The command admitted to the robot
            // still passes the original CPU swept-footprint test in order.
            if (cpu_clear(brakingScales[i]))
              return accepted(brakingScales[i]);
            ++statistics_.braking_final_cpu_rejections;
          }
        }
        return stopped(pose);
      }
    }
    for (size_t i = 1; i < brakingScales.size(); ++i)
      if (cpu_clear(brakingScales[i]))
        return accepted(brakingScales[i]);
    return stopped(pose);
  }

  bool brakingCollision(const Pose &start, const Velocity &velocity) {
    ++statistics_.braking_cpu_sweeps;
    return brakingSweep(start, velocity, polygon_, obstacles_, .010, .2, .4, .8);
  }

  geometry_msgs::msg::TwistStamped sampledCommand(const geometry_msgs::msg::PoseStamped &pose,
                                                  const geometry_msgs::msg::Twist &speed,
                                                  nav2_core::GoalChecker *checker) {
    applyNativeLimit(true);
    last_time_called_ = clock_->now();
    ++statistics_.native_mppi_calls;
    return checked(
        duojin02_mppi_controller::MPPIController::computeVelocityCommands(pose, speed, checker), pose,
        speed);
  }

  void applyNativeLimit(bool periodic_reset = false) {
    std::lock_guard<std::mutex> lock(*parameters_handler_->getLock());
    if (periodic_reset &&
        clock_->now() - last_time_called_ > rclcpp::Duration::from_seconds(reset_period_))
      duojin02_mppi_controller::MPPIController::reset();
    duojin02_mppi_controller::MPPIController::setSpeedLimit(limits_.nativePercentage(), true);
  }

  bool refreshLimits() {
    auto node = parent_.lock();
    if (!node)
      return false;
    try {
      OmniVelocityLimits current;
      const auto parameters =
          node->get_parameters({name_ + ".vx_max", name_ + ".vx_min", name_ + ".vy_max",
                                name_ + ".wz_max", name_ + ".narrow_speed_max"});
      current.configure({parameters[0].as_double(), parameters[1].as_double(),
                         parameters[2].as_double(), parameters[3].as_double()});
      const double narrow = parameters[4].as_double();
      if (!std::isfinite(narrow) || narrow < 0)
        throw std::invalid_argument("PreciseMPPI narrow_speed_max must be finite and nonnegative");
      current.update(requested_limit_, requested_percentage_);
      limits_ = current;
      narrow_speed_ = std::min(narrow, current.configured().vx_max);
      return true;
    } catch (const std::exception &error) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
                           "Invalid speed configuration: motion stopped: %s", error.what());
      return false;
    }
  }

  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr contract_publisher_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr goal_contract_subscription_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr estimate_contract_subscription_;
  ContractFields goal_contract_, estimate_contract_;
  GoalTransformTrace goal_transform_trace_;
  geometry_msgs::msg::PoseStamped consumed_goal_target_;
  bool have_consumed_goal_{false};
  int64_t control_boundary_steady_ns_{0}, control_consumed_steady_ns_{0};
  int64_t estimate_contract_receipt_steady_ns_{0};
  uint64_t contract_record_failures_{0};
  Polygon polygon_;
  std::vector<Point> obstacles_;
  LocalGridSnapshot grid_;
  geometry_msgs::msg::PoseStamped goal_;
  PathTarget target_path_;
  bool have_goal_{false};
  OmniVelocityLimits limits_;
  std::mutex limits_mutex_;
  std::unique_ptr<GeometryCompute> geometry_;
  ControllerGeometryStatistics statistics_;
  bool compute_fault_latched_{false};
  double narrow_speed_{.5}, requested_limit_{0};
  bool requested_percentage_{false};
};
}
PLUGINLIB_EXPORT_CLASS(duojin02_navigation::PreciseMPPI, nav2_core::Controller)
