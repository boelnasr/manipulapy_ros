#include "manipulapy_kinematics_plugin/manipulapy_kinematics_plugin.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>

#include <moveit/robot_state/robot_state.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <random_numbers/random_numbers.h>
#include <tf2_eigen/tf2_eigen.hpp>

namespace manipulapy_kinematics_plugin
{
namespace
{
using SolveIK = manipulapy_msgs::srv::SolveIK;
using Code = moveit_msgs::msg::MoveItErrorCodes;
using Clock = std::chrono::steady_clock;
using Seconds = std::chrono::duration<double>;

constexpr char SERVICE[] = "/manipulapy_node/solve_ik";
constexpr Seconds REPLY_MARGIN{ 0.1 };       // transport and one overrunning attempt
constexpr double POSITION_TOLERANCE = 1e-3;  // m
constexpr double ANGLE_TOLERANCE = 1e-2;     // rad

/// Pose of `link` in the frame of `base`.
Eigen::Isometry3d relativeTransform(moveit::core::RobotState& state, const std::string& base, const std::string& link)
{
  return state.getGlobalLinkTransform(base).inverse() * state.getGlobalLinkTransform(link);
}

/// Wrong-robot guard: does MoveIt's own FK of `q` give the requested pose?
bool reaches(const moveit::core::RobotModelConstPtr& model, const moveit::core::JointModelGroup* group,
             const std::string& base, const std::string& tip, const std::vector<double>& q,
             const geometry_msgs::msg::Pose& target)
{
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  state.setJointGroupPositions(group, q);
  state.update();
  const Eigen::Isometry3d actual = relativeTransform(state, base, tip);

  Eigen::Isometry3d expected;
  tf2::fromMsg(target, expected);
  const Eigen::Quaterniond wanted = Eigen::Quaterniond(expected.linear()).normalized();
  // written as <= so that a NaN anywhere fails the check
  return (actual.translation() - expected.translation()).norm() <= POSITION_TOLERANCE &&
         Eigen::Quaterniond(actual.linear()).angularDistance(wanted) <= ANGLE_TOLERANCE;
}
}  // namespace

ManipulaPyKinematicsPlugin::~ManipulaPyKinematicsPlugin()
{
  stop_ = true;
  if (spinner_.joinable())
    spinner_.join();
}

bool ManipulaPyKinematicsPlugin::initialize(const rclcpp::Node::SharedPtr& node,
                                            const moveit::core::RobotModel& robot_model,
                                            const std::string& group_name, const std::string& base_frame,
                                            const std::vector<std::string>& tip_frames, double search_discretization)
{
  node_ = node;
  storeValues(robot_model, group_name, base_frame, tip_frames, search_discretization);

  group_ = robot_model_->hasJointModelGroup(group_name) ? robot_model_->getJointModelGroup(group_name) : nullptr;
  if (!group_ || !group_->isChain() || tip_frames_.size() != 1 || !robot_model_->hasLinkModel(tip_frames_[0]) ||
      !robot_model_->hasLinkModel(base_frame_))
  {
    RCLCPP_ERROR(node_->get_logger(), "ManipulaPy IK needs a single-chain group with one tip; '%s' is not one",
                 group_name.c_str());
    return false;
  }

  // Ignore global arguments: move_group's `__node:=` remap would otherwise rename this node too.
  client_node_ = std::make_shared<rclcpp::Node>(
      "manipulapy_ik_client_" + std::to_string(reinterpret_cast<uintptr_t>(this)),
      rclcpp::NodeOptions().use_global_arguments(false).start_parameter_services(false).start_parameter_event_publisher(
          false));
  client_ = client_node_->create_client<SolveIK>(SERVICE);
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(client_node_);
  // spin_once in a loop: cancel() on an executor that has not started spinning yet would be lost
  spinner_ = std::thread([this] {
    while (!stop_ && rclcpp::ok())
      executor_->spin_once(std::chrono::milliseconds(100));
  });

  if (!client_->wait_for_service(std::chrono::seconds(1)))
    RCLCPP_WARN(node_->get_logger(), "%s is not available yet; IK fails until manipulapy_node is running", SERVICE);
  return true;
}

bool ManipulaPyKinematicsPlugin::solve(const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& seed,
                                       double timeout, bool single_attempt,
                                       const std::vector<double>& consistency_limits, std::vector<double>& solution,
                                       const IKCallbackFn& solution_callback, Code& error_code) const
{
  solution.clear();
  const auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(Seconds(timeout));
  const auto remaining = [&deadline] { return std::max(Seconds(deadline - Clock::now()), Seconds(0.0)); };
  const auto finish = [&error_code](int32_t code) {
    error_code.val = code;
    return code == Code::SUCCESS;
  };

  const size_t size = group_->getVariableCount();
  if (!consistency_limits.empty() && (consistency_limits.size() != size || seed.size() != size))
  {
    RCLCPP_ERROR(node_->get_logger(), "Seed and consistency limits must have %zu values", size);
    return finish(Code::FAILURE);
  }

  auto request = std::make_shared<SolveIK::Request>();
  request->target_pose.header.frame_id = base_frame_;
  request->target_pose.pose = ik_pose;
  request->joint_names = getJointNames();
  request->seed = seed;

  std::optional<random_numbers::RandomNumberGenerator> rng;
  bool rejected = false;
  do
  {
    // negative would mean "wait forever"; remaining() never is
    if (!client_->wait_for_service(std::chrono::duration_cast<std::chrono::nanoseconds>(remaining())))
    {
      RCLCPP_ERROR(node_->get_logger(), "%s is not available; is manipulapy_node running?", SERVICE);
      return finish(Code::FAILURE);
    }

    const Seconds left = remaining();
    request->timeout = single_attempt ? 0.0 : left.count();
    // The stamp lets the busy node drop requests nobody waits for any more. A single attempt
    // has no timeout to add to it, so it is sent without one. MoveIt's clock follows sim time.
    request->target_pose.header.stamp =
        request->timeout > 0.0 ? builtin_interfaces::msg::Time(node_->now()) : builtin_interfaces::msg::Time();

    auto future = client_->async_send_request(request);
    if (future.wait_for(left + REPLY_MARGIN) != std::future_status::ready)
    {
      client_->remove_pending_request(future);
      if (client_->service_is_ready())
      {
        RCLCPP_WARN(node_->get_logger(), "No reply from %s in time; it is busy or has just started", SERVICE);
        return finish(Code::TIMED_OUT);
      }
      RCLCPP_ERROR(node_->get_logger(), "%s disappeared while solving", SERVICE);
      return finish(Code::FAILURE);
    }
    const auto response = future.get();

    switch (response->status)
    {
      case SolveIK::Response::SUCCESS:
        break;
      case SolveIK::Response::NO_SOLUTION:
        return finish(rejected ? Code::TIMED_OUT : Code::NO_IK_SOLUTION);
      case SolveIK::Response::EXPIRED:
        return finish(Code::TIMED_OUT);
      default:
        RCLCPP_ERROR(node_->get_logger(), "%s refused the request: %s", SERVICE, response->message.c_str());
        return finish(Code::FAILURE);
    }

    const std::vector<double>& q = response->solution;
    if (q.size() != size || !reaches(robot_model_, group_, base_frame_, tip_frames_[0], q, ik_pose))
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "The solution from %s does not reach the target in MoveIt's model. "
                   "Is manipulapy_node loaded with the same robot_description?",
                   SERVICE);
      return finish(Code::FAILURE);
    }

    bool accepted = group_->satisfiesPositionBounds(q.data());
    for (size_t i = 0; accepted && i < consistency_limits.size(); ++i)
      accepted = std::abs(q[i] - seed[i]) <= consistency_limits[i];
    if (accepted && solution_callback)
    {
      solution_callback(ik_pose, q, error_code);
      accepted = error_code.val == Code::SUCCESS;
    }
    if (accepted)
    {
      solution = q;
      return finish(Code::SUCCESS);
    }

    rejected = true;
    if (!rng)
      rng.emplace();
    if (consistency_limits.empty())
      group_->getVariableRandomPositions(*rng, request->seed);
    else
      group_->getVariableRandomPositionsNearBy(*rng, request->seed, seed, consistency_limits);
  } while (!single_attempt && Clock::now() < deadline);

  return finish(Code::TIMED_OUT);
}

bool ManipulaPyKinematicsPlugin::getPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                                               const std::vector<double>& ik_seed_state, std::vector<double>& solution,
                                               Code& error_code, const kinematics::KinematicsQueryOptions&) const
{
  return solve(ik_pose, ik_seed_state, default_timeout_, true, {}, solution, {}, error_code);
}

bool ManipulaPyKinematicsPlugin::searchPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                                                  const std::vector<double>& ik_seed_state, double timeout,
                                                  std::vector<double>& solution, Code& error_code,
                                                  const kinematics::KinematicsQueryOptions&) const
{
  return solve(ik_pose, ik_seed_state, timeout, false, {}, solution, {}, error_code);
}

bool ManipulaPyKinematicsPlugin::searchPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                                                  const std::vector<double>& ik_seed_state, double timeout,
                                                  const std::vector<double>& consistency_limits,
                                                  std::vector<double>& solution, Code& error_code,
                                                  const kinematics::KinematicsQueryOptions&) const
{
  return solve(ik_pose, ik_seed_state, timeout, false, consistency_limits, solution, {}, error_code);
}

bool ManipulaPyKinematicsPlugin::searchPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                                                  const std::vector<double>& ik_seed_state, double timeout,
                                                  std::vector<double>& solution, const IKCallbackFn& solution_callback,
                                                  Code& error_code, const kinematics::KinematicsQueryOptions&) const
{
  return solve(ik_pose, ik_seed_state, timeout, false, {}, solution, solution_callback, error_code);
}

bool ManipulaPyKinematicsPlugin::searchPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                                                  const std::vector<double>& ik_seed_state, double timeout,
                                                  const std::vector<double>& consistency_limits,
                                                  std::vector<double>& solution, const IKCallbackFn& solution_callback,
                                                  Code& error_code, const kinematics::KinematicsQueryOptions&) const
{
  return solve(ik_pose, ik_seed_state, timeout, false, consistency_limits, solution, solution_callback, error_code);
}

bool ManipulaPyKinematicsPlugin::getPositionFK(const std::vector<std::string>& link_names,
                                               const std::vector<double>& joint_angles,
                                               std::vector<geometry_msgs::msg::Pose>& poses) const
{
  poses.clear();
  if (joint_angles.size() != group_->getVariableCount() ||
      !std::all_of(link_names.begin(), link_names.end(),
                   [this](const std::string& link) { return robot_model_->hasLinkModel(link); }))
    return false;

  moveit::core::RobotState state(robot_model_);
  state.setToDefaultValues();
  state.setJointGroupPositions(group_, joint_angles);
  state.update();
  for (const std::string& link : link_names)
    poses.push_back(tf2::toMsg(relativeTransform(state, base_frame_, link)));
  return true;
}

const std::vector<std::string>& ManipulaPyKinematicsPlugin::getJointNames() const
{
  return group_->getActiveJointModelNames();
}

const std::vector<std::string>& ManipulaPyKinematicsPlugin::getLinkNames() const
{
  return tip_frames_;
}

}  // namespace manipulapy_kinematics_plugin

PLUGINLIB_EXPORT_CLASS(manipulapy_kinematics_plugin::ManipulaPyKinematicsPlugin, kinematics::KinematicsBase)
