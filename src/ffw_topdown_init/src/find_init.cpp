// SPDX-License-Identifier: Apache-2.0
// One-shot ROS 2 node. All transforms, IK and collision geometry are local.
#include "return_path.hpp"
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <chrono>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometric_shapes/shapes.h>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <srdfdom/model.h>
#include <urdf/model.h>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using namespace moveit::core;
using planning_scene::PlanningScene;
using ament_index_cpp::get_package_share_directory;
using V2 = Eigen::Vector2d;
using V3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Joints = Eigen::Matrix<double, 7, 1>;
using Twist = Eigen::Matrix<double, 6, 1>;
using Matrix6 = Eigen::Matrix<double, 6, 6>;

// Reflection in the sagittal plane. Axial rotations about X and Z change sign.
Joints mirrorArm(const Joints& q)
{
  Joints r = q;
  for (int i : {1, 2, 4, 6})
    r[i] = -r[i];
  return r;
}

constexpr double pi = 3.141592653589793;
constexpr double angular_scale = 0.22;  // metres per radian in the IK residual
constexpr double joint_buffer = 0.01;   // rad, applies to the seven active arm joints only
constexpr double finger_offset = 0.020; // open tips above end_effector_*_link
constexpr double closing_drop = 0.008;  // closed tips below that frame
constexpr double usable_opening = 0.106 - 0.010;

void require(bool ok, const std::string& message)
{
  if (!ok)
    throw std::runtime_error(message);
}

template<int N>
Eigen::Matrix<double, N, 1> vectorParam(rclcpp::Node& node, const std::string& name)
{
  const auto v = node.declare_parameter<std::vector<double>>(name);
  require(v.size() == N && std::all_of(v.begin(), v.end(), [](double x) {return std::isfinite(x);}),
          name + " must contain " + std::to_string(N) + " finite numbers");
  return Eigen::Map<const Eigen::Matrix<double, N, 1>>(v.data());
}

double scalar(rclcpp::Node& node, const std::string& name)
{
  const double x = node.declare_parameter<double>(name);
  require(std::isfinite(x), "Non-finite " + name);
  return x;
}

Mat3 yaw(double angle)
{
  return Eigen::AngleAxisd(angle, V3::UnitZ()).toRotationMatrix();
}

struct Task
{
  explicit Task(rclcpp::Node& n)
    : rim(scalar(n, "rim_z")), depth(scalar(n, "recess_depth")), floor(rim - depth),
      center(vectorParam<2>(n, "recess_center_xy")), opening(vectorParam<2>(n, "opening_xy")),
      outer(vectorParam<2>(n, "outer_xy")), angle(scalar(n, "recess_yaw_deg") * pi / 180),
      xy(vectorParam<2>(n, "object_center_xy")), size(vectorParam<3>(n, "object_size_xyz")),
      heading(scalar(n, "object_yaw_deg") * pi / 180),
      arm(n.declare_parameter<std::string>("arm")), measured(n.declare_parameter<bool>("measured")),
      seeds(n.declare_parameter<int>("seeds_per_yaw")),
      park{vectorParam<7>(n, "park_left"), Joints::Zero()}
  {
    park[1] = mirrorArm(park[0]);
    const double bite = scalar(n, "grasp_depth");
    const double clearance = scalar(n, "floor_clearance");
    const double hover = scalar(n, "hover_clearance");
    require(arm == "auto" || arm == "left" || arm == "right", "arm: auto, left or right");
    require(seeds > 0 && seeds <= 512, "seeds_per_yaw must be in [1,512]");
    require(rim > depth && depth > 0 && rim < 3 && size.minCoeff() > 0 && size.maxCoeff() < 2 &&
            opening.minCoeff() > 0 && (outer - opening).minCoeff() > 0,
            "Invalid box or recess geometry (metres)");
    require(bite > 0 && bite <= size.z() && clearance > 0 && hover > 0 && hover < 1,
            "Check grasp_depth, floor_clearance and hover_clearance");
    const V2 offset = yaw(-angle).topLeftCorner<2, 2>() * (xy - center);
    const V2 extent = yaw(heading - angle).topLeftCorner<2, 2>().cwiseAbs() * size.head<2>();
    require((opening - extent - 2 * offset.cwiseAbs()).minCoeff() > 0,
            "The oriented object does not fit inside the opening at this XY");
    const double top = floor + size.z();
    grasp_z = std::max(top - bite - finger_offset, floor + clearance + closing_drop);
    init_z = std::max(rim, top) + hover;
    require(grasp_z + finger_offset < top, "No finger overlap above the floor clearance");
    // The open RH-P12 fingers close across local Y. Both 180-degree equivalents are useful.
    for (int i = 0; i < 4; ++i)
      if ((i % 2 == 0 ? size.y() : size.x()) <= usable_opening)
        yaws.push_back(std::remainder(heading + i * pi / 2, 2 * pi));
    require(!yaws.empty(), "Object too wide for the gripper with 10 mm opening reserve");
  }

  double rim, depth, floor;
  V2 center, opening, outer;
  double angle;
  V2 xy;
  V3 size;
  double heading;
  std::string arm;
  bool measured;
  int seeds;
  std::array<Joints, 2> park;
  double grasp_z, init_z;
  std::vector<double> yaws;
};

RobotModelPtr loadModel()
{
  auto robot = std::make_shared<urdf::Model>();
  const auto path = get_package_share_directory("ffw_description") +
                    "/urdf/ffw_sg2_rev1_follower/ffw_sg2_follower.urdf";
  require(robot->initFile(path), "Cannot parse " + path);
  require(robot->getName() == "ffw_sg2_follower", "Expected the SG2 follower URDF");

  std::ifstream file(get_package_share_directory("ffw_moveit_config") + "/config/ffw.srdf");
  require(file.good(), "Cannot open ffw.srdf");
  std::string xml((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  // This workspace shares the arm groups and collision exclusions under the BG2 name.
  // Only adapt that known root element in memory. Never edit the installed model.
  const std::string shared = "<robot name=\"ffw_bg2_follower\">";
  const auto pos = xml.find(shared);
  if (pos != std::string::npos)
    xml.replace(pos, shared.size(), "<robot name=\"ffw_sg2_follower\">");
  auto semantic = std::make_shared<srdf::Model>();
  require(semantic->initString(*robot, xml), "Cannot parse ffw.srdf");
  auto model = std::make_shared<RobotModel>(robot, semantic);
  require(model->getModelFrame() == "base_link", "Expected a floor-referenced base_link");
  for (const auto* link : model->getLinkModels())
  {
    const auto desc = robot->getLink(link->getName());
    require(desc && desc->collision_array.size() == link->getShapes().size(),
            "Incomplete collision geometry for " + link->getName());
  }
  return model;
}

void addWorkpiece(PlanningScene& scene, const Task& t)
{
  auto box = [&](const std::string& id, V2 xy, double z, V3 dims, double angle) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = yaw(angle);
    pose.translation() = V3(xy.x(), xy.y(), z);
    scene.getWorldNonConst()->addToObject(
        id, std::make_shared<shapes::Box>(dims.x(), dims.y(), dims.z()), pose);
  };
  // Solid base, then four rim sections with the actual opening left empty.
  box("pedestal", t.center, t.floor / 2, V3(t.outer.x(), t.outer.y(), t.floor), t.angle);
  const V2 wall = (t.outer - t.opening) / 2;
  const V2 shift = (t.outer + t.opening) / 4;
  const Eigen::Matrix2d rot = yaw(t.angle).topLeftCorner<2, 2>();
  for (const int sign : {-1, 1})
  {
    box("rim_x" + std::to_string(sign), t.center + rot * V2(sign * shift.x(), 0),
        t.floor + t.depth / 2, V3(wall.x(), t.outer.y(), t.depth), t.angle);
    box("rim_y" + std::to_string(sign), t.center + rot * V2(0, sign * shift.y()),
        t.floor + t.depth / 2, V3(t.opening.x(), wall.y(), t.depth), t.angle);
  }
  box("object", t.xy, t.floor + t.size.z() / 2, t.size, t.heading);
}

struct Arm
{
  Arm(const RobotModel& model, int index, const Joints& nominal)
    : side(index == 0 ? "left" : "right"), park(nominal)
  {
    const std::string code = index == 0 ? "l" : "r";
    group = model.getJointModelGroup("arm_" + code);
    tip = model.getLinkModel("end_effector_" + code + "_link");
    require(group && tip && group->isChain() && group->getVariableCount() == 7,
            "Expected a seven-joint SG2 chain for " + side);
    for (int j = 0; j < 7; ++j)
    {
      const auto& name = group->getVariableNames().at(j);
      require(name == "arm_" + code + "_joint" + std::to_string(j + 1), "Unexpected arm order");
      const auto& b = model.getVariableBounds(name);
      require(b.position_bounded_ && b.max_position_ - b.min_position_ > 2 * joint_buffer,
              "Missing limits for " + name);
      lo[j] = b.min_position_ + joint_buffer;
      hi[j] = b.max_position_ - joint_buffer;
    }
    require(inside(park), "Park posture violates limits for " + side);
  }

  bool inside(const Joints& q) const
  {
    return q.allFinite() && (q - lo).minCoeff() >= 0.0 && (hi - q).minCoeff() >= 0.0;
  }

  std::string side;
  Joints park, lo, hi;
  const JointModelGroup* group;
  const LinkModel* tip;
};

// At full lift the arm group root is translated, not rotated, relative to base_link.
// The last fixed transform places the TCP 215 mm below joint 7. Its local -Z is down.
struct Solver
{
  RobotState& state;
  const Arm& arm;

  Twist residual(const Joints& q, const V3& xyz, const Mat3& rotation)
  {
    state.setJointGroupPositions(arm.group, q.data());
    const auto& pose = state.getGlobalLinkTransform(arm.tip);
    const Eigen::AngleAxisd error(rotation * pose.linear().transpose());
    Twist delta;
    delta.head<3>() = xyz - pose.translation();
    delta.tail<3>() = angular_scale * error.angle() * error.axis();
    return delta;
  }

  Eigen::MatrixXd jacobian()
  {
    Eigen::MatrixXd j;
    require(state.getJacobian(arm.group, arm.tip, V3::Zero(), j) &&
            j.rows() == 6 && j.cols() == 7 && j.allFinite(), "Invalid arm Jacobian");
    j.bottomRows(3) *= angular_scale;
    return j;
  }

  // Bound-constrained damped least squares with backtracking. Continue from
  // the preceding solution on the vertical segment, never re-seed mid-path.
  bool solve(Joints& q, const V3& xyz, const Mat3& rotation)
  {
    for (int k = 0; k < 110; ++k)
    {
      const Twist err = residual(q, xyz, rotation);
      if (err.head<3>().norm() < 0.0003 && err.tail<3>().norm() < angular_scale * 0.002)
        return true;
      auto j = jacobian();
      Joints step;
      for (int pass = 0; pass <= 7; ++pass)
      {
        const Matrix6 normal = j * j.transpose() + 0.0001 * Matrix6::Identity();
        step = j.transpose() * normal.ldlt().solve(err);
        bool changed = false;
        for (int i = 0; i < 7; ++i)
        {
          if ((q[i] <= arm.lo[i] + 1e-8 && step[i] < 0) ||
              (q[i] >= arm.hi[i] - 1e-8 && step[i] > 0))
          {
            j.col(i).setZero();
            changed = true;
          }
        }
        if (!changed)
          break;
      }
      if (!step.allFinite())
        return false;
      step /= std::max(1.0, step.cwiseAbs().maxCoeff() / 0.25);
      bool improved = false;
      for (double scale = 1.0; scale >= 0.03125; scale *= 0.5)
      {
        const Joints trial = (q + scale * step).cwiseMax(arm.lo).cwiseMin(arm.hi);
        if (residual(trial, xyz, rotation).squaredNorm() < err.squaredNorm())
        {
          q = trial;
          improved = true;
          break;
        }
      }
      if (!improved)
        return false;
    }
    return false;
  }
};

struct Candidate
{
  int side;
  double heading;
  Joints init, grasp;
  double margin = 1.0;
  double sigma = std::numeric_limits<double>::infinity();
  double travel = 0.0;
  double cost = 0.0;
};

struct Counts
{
  int tried = 0, ik_failed = 0, discontinuous = 0, collision = 0, feasible = 0;
};

std::optional<Candidate> trace(const Task& t, const PlanningScene& scene, Solver& solver,
                               int side, double heading, Joints seed, Counts& counts)
{
  ++counts.tried;
  const Arm& a = solver.arm;
  const Mat3 target = yaw(heading);
  const int steps = static_cast<int>(std::ceil((t.init_z - t.grasp_z) / 0.005));
  Candidate c{side, heading, seed, seed};
  Joints q = seed;
  // Search backwards from the harder, lower endpoint. The chosen init is
  // the LAST solution here; reversing these samples gives the descent.
  for (int k = 0; k <= steps; ++k)
  {
    const double z = t.grasp_z + (t.init_z - t.grasp_z) * k / steps;
    const Joints previous = q;
    if (!solver.solve(q, V3(t.xy.x(), t.xy.y(), z), target))
    {
      ++counts.ik_failed;
      return std::nullopt;
    }
    if (k == 0)
      c.grasp = q;
    const double jump = k == 0 ? 0.0 : (q - previous).cwiseAbs().maxCoeff();
    if (jump > 0.12)
    {
      ++counts.discontinuous;
      return std::nullopt;
    }
    // Validate intermediate joint-space samples too. Sampling is not a
    // continuous collision proof or a motion plan from the current robot.
    const int segments = k == 0 ? 1 : std::max(2, static_cast<int>(std::ceil(jump / 0.02)));
    for (int i = 1; i <= segments; ++i)
    {
      const double u = static_cast<double>(i) / segments;
      const Joints sample = previous + u * (q - previous);
      const double sample_z = z - (1.0 - u) * (t.init_z - t.grasp_z) / steps;
      const Twist err = solver.residual(sample, V3(t.xy.x(), t.xy.y(), sample_z), target);
      if (!a.inside(sample) || !err.allFinite() || err.head<3>().norm() > 0.001 ||
          err.tail<3>().norm() > angular_scale * 0.005)
      {
        ++counts.discontinuous;
        return std::nullopt;
      }
      if (scene.isStateColliding(solver.state))
      {
        ++counts.collision;
        return std::nullopt;
      }
    }
    const auto margin = (q - a.lo).cwiseMin(a.hi - q).cwiseQuotient(a.hi - a.lo).eval();
    c.margin = std::min(c.margin, margin.minCoeff());
    const Eigen::JacobiSVD<Eigen::MatrixXd> svd(solver.jacobian());
    c.sigma = std::min(c.sigma, svd.singularValues().minCoeff());
    if (k)
      c.travel += (q - previous).norm();
  }
  c.init = q;
  // Lower is better. Reward worst-case joint room and manipulability.
  // The distance to park is a tie-breaker, not a claim that transit is clear.
  c.cost = 0.35 * c.travel + 0.08 * (c.init - a.park).norm()
           + 0.04 / (0.02 + c.margin) + 0.03 / (0.01 + c.sigma);
  require(std::isfinite(c.cost), "Non-finite candidate score");
  ++counts.feasible;
  return c;
}

void printJoints(const std::string& label, const Joints& q)
{
  std::cout << "  " << label << ": [";
  for (int i = 0; i < q.size(); ++i)
    std::cout << (i == 0 ? "" : ", ") << q[i];
  std::cout << "]\n";
}

// Check the complete arm, camera housings and fingers against the central
// slab. Both camera origins and every basket point lie inside this slab.
double insideEdge(RobotState& state, const RobotModel& model, const std::string& tag, double sign)
{
  double edge = std::numeric_limits<double>::infinity();
  int links = 0;
  for (const auto* l : model.getLinkModelsWithCollisionGeometry())
  {
    const auto& name = l->getName();
    if (name.find("arm_" + tag + "_") != 0 && name.find("gripper_" + tag + "_") != 0 &&
        name.find("camera_" + tag + "_") != 0)
      continue;
    ++links;
    for (std::size_t k = 0; k < l->getShapes().size(); ++k)
    {
      const auto& tf = state.getCollisionBodyTransform(l, k);
      const auto* shape = l->getShapes()[k].get();
      if (const auto* mesh = dynamic_cast<const shapes::Mesh*>(shape))
      {
        for (unsigned v = 0; v < mesh->vertex_count; ++v)
        {
          Eigen::Map<const V3> point(mesh->vertices + 3 * v);
          edge = std::min(edge, sign * (tf * point).y());
        }
      }
      else if (const auto* box = dynamic_cast<const shapes::Box*>(shape))
      {
        const Eigen::Map<const V3> dimensions(box->size);
        edge = std::min(edge, sign * tf.translation().y() -
                        0.5 * tf.linear().row(1).cwiseAbs().dot(dimensions));
      }
      else
        throw std::runtime_error("Unmodelled arm shape: " + name);
    }
  }
  require(links >= 13 && std::isfinite(edge), "Incomplete arm geometry: " + tag);
  return edge;
}

#include "motion.inc"

int findInit(rclcpp::Node& node)
{
  const Task t(node);
  const auto log = node.get_logger();
  if (!t.measured)
    RCLCPP_WARN(log, "EXAMPLE geometry: verify opening, box footprint and object size/XY. "
                     "Preflight uses the configured geometry.");
  const auto model = loadModel();
  PlanningScene scene(model);
  addWorkpiece(scene, t);

  const std::array<Arm, 2> arms{Arm(*model, 0, t.park[0]), Arm(*model, 1, t.park[1])};
  RobotState parked(model);
  parked.setToDefaultValues();
  for (const Arm& arm : arms)
    parked.setJointGroupPositions(arm.group, arm.park.data());
  for (const std::string joint : {"lift_joint", "head_joint1", "head_joint2",
                                  "gripper_l_joint1", "gripper_r_joint1"})
    require(model->hasJointModel(joint), "Missing SG2 joint " + joint);
  const auto& lift = model->getVariableBounds("lift_joint");
  const auto& tilt = model->getVariableBounds("head_joint1");
  require(lift.position_bounded_ && tilt.position_bounded_ &&
          std::abs(lift.max_position_) < 1e-6 && std::abs(tilt.max_position_ - 0.6951) < 1e-5,
          "Unexpected lift or tilt limits in this model");
  parked.setVariablePosition("lift_joint", lift.max_position_);
  parked.setVariablePosition("head_joint1", tilt.max_position_);
  parked.setVariablePosition("head_joint2", 0.0);
  parked.setVariablePosition("gripper_l_joint1", 0.0);
  parked.setVariablePosition("gripper_r_joint1", 0.0);
  parked.update();
  require(parked.satisfiesBounds(), "Fixed reference posture violates URDF bounds");
  const double half = scalar(node, "basket_half_width");
  const double buffer = scalar(node, "side_margin");
  require(half > 0 && buffer >= 0, "Invalid basket limits");
  require(std::abs(t.center.y()) + 0.5 * (std::abs(std::sin(t.angle)) * t.outer.x() +
          std::abs(std::cos(t.angle)) * t.outer.y()) <= half + 1e-8, "Basket exceeds protected Y band");
  const double yl = insideEdge(parked, *model, "l", 1);
  const double yr = insideEdge(parked, *model, "r", -1);
  require(std::min(yl, yr) >= half + buffer, "Arm inside protected basket strip");
  for (const char* camera : {"zedm_left_camera_optical_frame", "zedm_right_camera_optical_frame"})
    require(model->getLinkModel(camera) &&
            std::abs(parked.getGlobalLinkTransform(camera).translation().y()) < half,
            "Camera outside checked Y band");
  require(!scene.isStateColliding(parked), "Collision at symmetric observation pose");
  const Eigen::Isometry3d l = parked.getGlobalLinkTransform(arms[0].tip);
  const Eigen::Isometry3d r = parked.getGlobalLinkTransform(arms[1].tip);
  const Mat3 reflect = V3(1, -1, 1).asDiagonal();
  require((r.translation() - reflect * l.translation()).norm() < 0.0005 &&
          (r.linear() - reflect * l.linear() * reflect).norm() < 0.001 &&
          (l.linear().col(2) - V3::UnitZ()).norm() < 0.005, "Check mirrored tool frames");
  std::cout << std::fixed << std::setprecision(8)
            << "\n# Symmetric observation target\n"
            << "frame: base_link\ninit:\n  lift_joint: " << lift.max_position_
            << "\n  head_joints_rad: [" << tilt.max_position_ << ", 0.0]\n";
  printJoints("arm_l_joints_rad", t.park[0]);
  printJoints("arm_r_joints_rad", t.park[1]);
  std::cout << "  gripper_l_joint1: 0.0\n  gripper_r_joint1: 0.0\n"
            << "  left_tcp_xyz_m: [" << l.translation().transpose().format(Eigen::IOFormat(8,0,", ")) << "]\n"
            << "  right_tcp_xyz_m: [" << r.translation().transpose().format(Eigen::IOFormat(8,0,", ")) << "]\n"
            << "  basket_gap_m: " << std::min(yl, yr) - half << std::endl;
  const bool execute = node.declare_parameter<bool>("execute_motion", false);
  const bool preview = node.declare_parameter<bool>("preview_from_current", false);
  require(!(execute && preview), "Choose either preview_from_current or execute_motion");
  if (execute || preview) {
    moveToInit(node, scene, parked, execute);
    return 0;
  }
  if (!node.declare_parameter<bool>("check_grasp", false))
    return 0;
  // A separate, optional trial. Only the selected arm may enter the viewing strip.
  RCLCPP_INFO(log, "Offline search, base_link: rim %.3f, floor %.3f, TCP z %.3f -> %.3f m",
              t.rim, t.floor, t.init_z, t.grasp_z);

  std::optional<Candidate> best;
  for (int side = 0; side < 2; ++side)
  {
    const Arm& arm = arms[side];
    if (t.arm != "auto" && t.arm != arm.side)
      continue;
    RobotState state(parked);
    Solver solver{state, arm};
    std::mt19937 rng(4201 + side);
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    std::optional<Candidate> winner;
    Counts counts;
    for (int i = 0; i < t.seeds; ++i)
    {
      Joints seed = arm.park;
      if (i == 1)
        seed << 0.1, (side == 0 ? 0.35 : -0.35), 0.0, -1.35, 0.0, 1.25, 0.0;
      else if (i > 1)
        for (int j = 0; j < 7; ++j)
          seed[j] = arm.lo[j] + uniform(rng) * (arm.hi[j] - arm.lo[j]);
      for (double angle : t.yaws)
      {
        if (!rclcpp::ok())
          return 130;
        const auto candidate = trace(t, scene, solver, side, angle, seed, counts);
        if (candidate && (!winner || candidate->cost < winner->cost))
          winner = candidate;
      }
    }
    RCLCPP_INFO(log, "%s: valid %d/%d, IK failures %d, discontinuity/tolerance %d, collisions %d",
                arm.side.c_str(), counts.feasible, counts.tried, counts.ik_failed,
                counts.discontinuous, counts.collision);
    if (winner && (!best || winner->cost < best->cost))
      best = winner;
  }

  if (!best)
  {
    RCLCPP_ERROR(log, "No valid vertical approach found in this search at maximum lift. "
                      "Check measured XY, part dimensions and clearance. No grasp path. Observation pose is independent.");
    return 2;
  }

  const Candidate& c = *best;
  std::cout << std::fixed << std::setprecision(7)
            << "\n# SG2 offline candidate only. No transition from the live robot was planned.\n"
            << "geometry: " << (t.measured ? "user_measured" : "example") << "\n"
            << "selected_arm: " << arms[c.side].side << "\n"
            << "frame: base_link\n"
            << "tcp_yaw_deg: " << c.heading * 180 / pi << "\n"
            << "pregrasp_tcp_xyz_m: [" << t.xy.x() << ", " << t.xy.y() << ", " << t.init_z << "]\n"
            << "pregrasp:\n  lift_joint: " << lift.max_position_
            << "\n  head_joints_rad: [" << tilt.max_position_ << ", 0.0]\n";
  printJoints("arm_l_joints_rad", c.side == 0 ? c.init : t.park[0]);
  printJoints("arm_r_joints_rad", c.side == 1 ? c.init : t.park[1]);
  std::cout << "  gripper_l_joint1: 0.0\n  gripper_r_joint1: 0.0\n"
            << "descent_check:\n  grasp_tcp_z_m: " << t.grasp_z << "\n";
  printJoints("active_arm_at_grasp_rad", c.grasp);
  std::cout << "  min_joint_margin_fraction: " << c.margin
            << "\n  min_scaled_singular_value: " << c.sigma
            << "\n  path_length_rad: " << c.travel << "\n  score: " << c.cost << '\n';
  return 0;
}
}  // namespace

int main(int argc, char** argv)
{
  int code = 1;
  try
  {
    const auto path = get_package_share_directory("ffw_topdown_init") + "/config/scene.yaml";
    // Put defaults first so that explicit --ros-args on the command line win.
    std::vector<const char*> args{argv[0], "--ros-args", "--params-file", path.c_str(), "--"};
    args.insert(args.end(), argv + 1, argv + argc);
    rclcpp::init(static_cast<int>(args.size()), args.data());
    auto node = std::make_shared<rclcpp::Node>("find_init");
    code = findInit(*node);
  }
  catch (const std::exception& e)
  {
    std::cerr << "find_init: " << e.what() << '\n';
  }
  if (rclcpp::ok())
    rclcpp::shutdown();
  return code;
}
