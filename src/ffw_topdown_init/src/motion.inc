// Read the actual start for both preview and execution. Preview creates no
// command publishers. No bringup reset or external move_group is required.
void moveToInit(rclcpp::Node& node, const PlanningScene& scene, RobotState goal, bool execute)
{
  using JS = sensor_msgs::msg::JointState;
  using JT = init_path::Trajectory;
  using Clock = std::chrono::steady_clock;
  using namespace std::chrono_literals;
  const auto& groups = init_path::groups();
  const auto log = node.get_logger();
  JS::SharedPtr last;
  auto sub = node.create_subscription<JS>("/joint_states", rclcpp::SensorDataQoS().keep_last(1),
      [&](JS::SharedPtr m) { last = m; });
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node.get_node_base_interface());
  auto sample = [&]() {
    last.reset();
    const auto until = Clock::now() + 3s;
    while (!last && rclcpp::ok() && Clock::now() < until)
      exec.spin_once(20ms);
    require(last && sub->get_publisher_count() == 1,
            "Need one /joint_states source. Check bringup and ROS domain");
    require(std::abs((node.now() - rclcpp::Time(last->header.stamp)).seconds()) < .5,
            "Stale joint state");
    require(last->name.size() == last->position.size(), "Incomplete joint positions");
    RobotState st(goal);
    for (const auto& g : groups)
      for (const auto& name : g.names)
      {
        auto it = std::find(last->name.begin(), last->name.end(), name);
        require(it != last->name.end(), "Missing " + name);
        const double v = last->position.at(it - last->name.begin());
        require(std::isfinite(v), "Invalid " + name);
        st.setVariablePosition(name, v);
      }
    st.update();
    return st;
  };

  const auto start = sample();
  // A return after a pick must not silently release a held part. The local
  // planning scene models empty hands, not an unknown payload.
  if (!node.declare_parameter<bool>("open_grippers", false))
    for (const std::string name : {"gripper_l_joint1", "gripper_r_joint1"})
      if (std::abs(start.getVariablePosition(name)) >= .02)
      {
        goal.setVariablePosition(name, start.getVariablePosition(name));
        RCLCPP_WARN(log, "Preserving %s. Return assumes empty hands", name.c_str());
      }

  RCLCPP_INFO(log, "Planning from /joint_states, lift %.4f m", start.getVariablePosition("lift_joint"));
  const auto stages = init_path::plan(scene, start, goal);
  if (stages.empty())
  {
    RCLCPP_INFO(log, "Already at symmetric init, no command sent");
    return;
  }
  for (const auto& step : stages)
    RCLCPP_INFO(log, "Planned %s: %zu samples, %.2f s", step.command.joint_names.front().c_str(),
                step.command.points.size(),
                rclcpp::Duration(step.command.points.back().time_from_start).seconds());
  if (!execute)
  {
    RCLCPP_INFO(log, "Preview complete, no command sent");
    return;
  }

  std::vector<rclcpp::Publisher<JT>::SharedPtr> pubs(groups.size());
  for (const auto& step : stages)
    pubs[step.group] = node.create_publisher<JT>(
        "/leader/" + groups[step.group].controller + "/joint_trajectory", 1);
  const auto until = Clock::now() + 5s;
  while (Clock::now() < until && rclcpp::ok() &&
         std::any_of(pubs.begin(), pubs.end(), [](const auto& p) {
           return p && !p->get_subscription_count();
         }))
    exec.spin_once(30ms);

  RobotState expected(start);
  for (const auto& step : stages)
  {
    const auto& cmd = step.command;
    const auto& name = cmd.joint_names.front();
    const auto now = sample();
    require(init_path::near(now, expected), "Pose changed before " + name);
    for (size_t j = 0; j < cmd.joint_names.size(); ++j)
      require(std::abs(now.getVariablePosition(cmd.joint_names[j]) - cmd.points.front().positions[j])
                  < groups[step.group].tolerance * .25, "Start changed at " + cmd.joint_names[j]);
    require(init_path::validFrom(scene, now, step), "Path no longer valid at " + name);
    require(init_path::near(sample(), now, .25), "Robot moved before " + name);
    for (const auto& p : pubs)
      if (p)
        require(p->get_subscription_count() == 1 && node.count_publishers(p->get_topic_name()) == 1,
                std::string("Controller unavailable or competing command source: ") + p->get_topic_name());
    require(rclcpp::ok(), "Cancelled");
    const auto duration = std::chrono::nanoseconds(
        rclcpp::Duration(cmd.points.back().time_from_start).nanoseconds());
    RCLCPP_INFO(log, "Returning %s", name.c_str());
    pubs[step.group]->publish(cmd);
    const auto finish = Clock::now() + duration;
    for (size_t j = 0; j < cmd.joint_names.size(); ++j)
      expected.setVariablePosition(cmd.joint_names[j], cmd.points.back().positions[j]);
    // Do not advance just because a trajectory passes close to its endpoint.
    bool arrived = false;
    while (Clock::now() < finish + 6s && rclcpp::ok())
    {
      const auto actual = sample();
      if (Clock::now() >= finish && init_path::near(actual, expected))
      {
        arrived = true;
        break;
      }
    }
    require(arrived, "Could not confirm arrival at " + name + ". Remaining stages withheld");
  }
  require(init_path::near(sample(), goal), "Could not confirm final init");
  RCLCPP_INFO(log, "Symmetric init reached");
}
