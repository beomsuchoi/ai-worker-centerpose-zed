// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <moveit/planning_scene/planning_scene.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <vector>

namespace init_path
{
using State = moveit::core::RobotState;
using Scene = planning_scene::PlanningScene;
using Trajectory = trajectory_msgs::msg::JointTrajectory;

struct Group
{
  std::string controller;
  std::vector<std::string> names;
  double tolerance;
};

const std::vector<Group>& groups();
bool near(const State& a, const State& b, double factor = 1.);
struct Stage
{
  size_t group;
  Trajectory command;
};
std::vector<Stage> plan(const Scene& scene, const State& start, const State& goal);
bool validFrom(const Scene& scene, const State& start, const Stage& stage);
}  // namespace init_path
