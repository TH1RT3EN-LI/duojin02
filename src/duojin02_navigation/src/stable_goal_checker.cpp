/*
 * File:        stable_goal_checker.cpp
 * Description: Require stable pose and velocity tolerances before reporting arrival.
 *
 * Author:      litianshun
 * Email:       litianshun.cn@gmail.com
 * Copyright:   Copyright (c) 2026 litianshun
 *
 * All rights reserved.
 */

#include "duojin02_navigation/stable_goal_checker.hpp"
#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(duojin02_navigation::StableStoppedGoalChecker, nav2_core::GoalChecker)
