// SPDX-License-Identifier: Apache-2.0
#include "return_path.hpp"
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <rclcpp/duration.hpp>
#include <rclcpp/utilities.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace init_path
{
namespace ob = ompl::base;
namespace og = ompl::geometric;
using Values = std::vector<double>;
using Route = std::vector<Values>;

const std::vector<Group>& groups()
{
  static const auto all = [] {
    std::vector<Group> gs{{"joystick_controller_right", {"lift_joint"}, .002}};
    for (const std::string side : {"l", "r"})
    {
      Group arm{std::string("joint_trajectory_command_broadcaster_") +
                (side == "l" ? "left" : "right"), {}, .02};
      for (int i = 1; i <= 7; ++i)
        arm.names.push_back("arm_" + side + "_joint" + std::to_string(i));
      arm.names.push_back("gripper_" + side + "_joint1");
      gs.push_back(arm);
    }
    gs.push_back({"joystick_controller_left", {"head_joint1", "head_joint2"}, .02});
    return gs;
  }();
  return all;
}

static Values read(const State& st, const Group& g)
{
  Values x;
  for (const auto& n : g.names)
    x.push_back(st.getVariablePosition(n));
  return x;
}

static void set(State& state, const Group& g, const Values& x)
{
  for (size_t j = 0; j < g.names.size(); ++j)
    state.setVariablePosition(g.names[j], x.at(j));
}

static double delta(const Values& a, const Values& b)
{
  double d = 0;
  for (size_t i = 0; i < a.size(); ++i)
    d = std::max(d, std::abs(a[i] - b[i]));
  return d;
}

bool near(const State& a, const State& b, double factor)
{
  for (const auto& g : groups())
    if (delta(read(a, g), read(b, g)) >= factor * g.tolerance)
      return false;
  return true;
}

static bool valid(const Scene& scene, State& s)
{
  return s.satisfiesBounds(.001) && !scene.isStateColliding(s);
}

// Sample a rest-to-rest quintic. The peak slope is 1.875 times the mean.
// The controller linearly interpolates the same position samples we check.
static Stage makeStage(size_t index, const Route& route)
{
  const auto& g = groups().at(index);
  Stage stage{index, Trajectory()};
  auto& cmd = stage.command;
  cmd.joint_names = g.names;
  double time = .15;
  const bool lift = g.names.front() == "lift_joint";
  const double speed = lift ? .025 : .25;
  const double accel = lift ? .04 : .5;
  for (size_t k = 1; k < route.size(); ++k)
  {
    const auto& a = route[k-1];
    const auto& b = route[k];
    double d = delta(a, b);
    const double duration = std::max({1., 1.875 * d / speed, std::sqrt(5.78 * d / accel)});
    int steps = std::max(20, static_cast<int>(std::ceil(1.875 * d / (lift ? .001 : .01))));
    for (int i = k == 1 ? 0 : 1; i <= steps; ++i)
    {
      const double u = double(i) / steps, t = u*u*u*(10 + u*(-15 + 6*u));
      auto& pt = cmd.points.emplace_back();
      for (size_t j = 0; j < a.size(); ++j)
        pt.positions.push_back(a[j] + t * (b[j] - a[j]));
      pt.time_from_start = rclcpp::Duration::from_seconds(time + u * duration);
    }
    time += duration;
  }
  return stage;
}

bool validFrom(const Scene& scene, const State& start, const Stage& stage)
{
  State sample(start);
  const auto& g = groups().at(stage.group);
  if (stage.command.points.empty() || !valid(scene, sample))
    return false;
  for (const auto& pt : stage.command.points)
  {
    set(sample, g, pt.positions);
    if (!valid(scene, sample))
      return false;
  }
  return true;
}

// Route a single blocked arm around the other links and the configured
// workpiece. The other arm, head, lift and fingers remain fixed during search.
static Route detour(const Scene& scene, State current, const Group& g, const Values& goal)
{
  using Space = ob::RealVectorStateSpace;
  constexpr size_t n = 7;
  auto space = std::make_shared<Space>(n);
  ob::RealVectorBounds bounds(n);
  const auto start = read(current, g);
  for (size_t i = 0; i < n; ++i)
  {
    const auto& b = current.getRobotModel()->getVariableBounds(g.names[i]);
    bounds.setLow(i, b.min_position_);
    bounds.setHigh(i, b.max_position_);
  }
  space->setBounds(bounds);
  space->setLongestValidSegmentFraction(.01 / space->getMaximumExtent());
  og::SimpleSetup ss(space);
  ob::ScopedState<Space> from(space), to(space);
  for (size_t j = 0; j < n; ++j)
  {
    from[j] = std::clamp(start[j], bounds.low[j], bounds.high[j]);
    to[j] = goal[j];
  }
  ss.setStateValidityChecker([&](const ob::State* x) {
    const auto* q = x->as<Space::StateType>();
    for (size_t j = 0; j < n; ++j)
      current.setVariablePosition(g.names[j], q->values[j]);
    return valid(scene, current);
  });
  ss.setStartAndGoalStates(from, to);
  auto planner = std::make_shared<og::RRTConnect>(ss.getSpaceInformation());
  planner->setRange(.35);
  ss.setPlanner(planner);
  if (ss.solve(1.5) != ob::PlannerStatus::EXACT_SOLUTION)
    return {};
  ss.simplifySolution(.15);
  Route route{start};
  const auto& path = ss.getSolutionPath();
  for (size_t k = 1; k < path.getStateCount(); ++k)
  {
    auto q = start;
    std::copy_n(path.getState(k)->as<Space::StateType>()->values, n, q.begin());
    route.push_back(q);
  }
  if (delta(route.back(), goal) > 1e-8)
    route.push_back(goal);
  else
    route.back() = goal;
  return route;
}

// Plan every stage before dispatch. Prefer lifting vertically first. If one
// group is blocked, try another order before looking for a joint-space detour.
std::vector<Stage> plan(const Scene& scene, const State& start, const State& goal)
{
  State initial(start), target(goal);
  if (!initial.satisfiesBounds(.001))
    throw std::runtime_error("Measured start outside URDF joint limits");
  if (scene.isStateColliding(initial))
    throw std::runtime_error("Measured start in collision with robot or configured scene");
  if (!valid(scene, target))
    throw std::runtime_error("Init target outside limits or in collision");
  const auto& gs = groups();
  unsigned pending = 0;
  for (size_t i = 0; i < gs.size(); ++i)
    if (delta(read(start, gs[i]), read(goal, gs[i])) >= gs[i].tolerance)
      pending |= 1u << i;

  std::vector<Stage> result;
  for (bool allow_detour : {false, true})
  {
    // A mask determines the full pose because completed groups are at goal.
    std::vector<bool> failed(1u << gs.size());
    auto search = [&](auto&& self, const State& current, unsigned mask) -> bool {
      if (!mask)
        return true;
      if (failed[mask] || !rclcpp::ok())
        return false;
      for (size_t i = 0; i < gs.size(); ++i)
      {
        if (!(mask & (1u << i)))
          continue;
        const auto& g = gs[i];
        State next(current);
        auto end = read(goal, g);
        set(next, g, end);
        if (!valid(scene, next))
          continue;
        Stage step = makeStage(i, {read(current, g), end});
        if (!validFrom(scene, current, step))
        {
          if (!allow_detour || g.names.size() != 8)
            continue;
          auto route = detour(scene, current, g, end);
          if (route.size() < 2)
            continue;
          step = makeStage(i, route);
          if (!validFrom(scene, current, step))
            continue;
        }
        result.push_back(std::move(step));
        if (self(self, next, mask & ~(1u << i)))
          return true;
        result.pop_back();
      }
      failed[mask] = true;
      return false;
    };
    if (search(search, start, pending))
      return result;
  }
  throw std::runtime_error("No collision-free return found from measured pose. No command sent");
}
}  // namespace init_path
