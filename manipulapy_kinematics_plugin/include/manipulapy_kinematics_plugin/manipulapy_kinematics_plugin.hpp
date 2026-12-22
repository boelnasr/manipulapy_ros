// MoveIt kinematics plugin backed by manipulapy_node's SolveIK service.
// It does no IK itself: it forwards requests and checks every answer against MoveIt's robot model.
#pragma once

#include <atomic>
#include <string>
#include <thread>
#include <vector>

#include <manipulapy_msgs/srv/solve_ik.hpp>
#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <rclcpp/rclcpp.hpp>

namespace manipulapy_kinematics_plugin
{

/// Units: m, rad, s. Poses are the tip in the group's base frame.
/// All query methods may be called from several threads at once.
class ManipulaPyKinematicsPlugin : public kinematics::KinematicsBase
{
public:
  using kinematics::KinematicsBase::getPositionIK;
  using kinematics::KinematicsBase::searchPositionIK;

  ~ManipulaPyKinematicsPlugin() override;

  bool initialize(const rclcpp::Node::SharedPtr& node, const moveit::core::RobotModel& robot_model,
                  const std::string& group_name, const std::string& base_frame,
                  const std::vector<std::string>& tip_frames, double search_discretization) override;

  bool getPositionIK(const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
                     std::vector<double>& solution, moveit_msgs::msg::MoveItErrorCodes& error_code,
                     const kinematics::KinematicsQueryOptions& options) const override;

  bool searchPositionIK(const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
                        double timeout, std::vector<double>& solution, moveit_msgs::msg::MoveItErrorCodes& error_code,
                        const kinematics::KinematicsQueryOptions& options) const override;

  bool searchPositionIK(const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
                        double timeout, const std::vector<double>& consistency_limits, std::vector<double>& solution,
                        moveit_msgs::msg::MoveItErrorCodes& error_code,
                        const kinematics::KinematicsQueryOptions& options) const override;

  bool searchPositionIK(const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
                        double timeout, std::vector<double>& solution, const IKCallbackFn& solution_callback,
                        moveit_msgs::msg::MoveItErrorCodes& error_code,
                        const kinematics::KinematicsQueryOptions& options) const override;

  bool searchPositionIK(const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
                        double timeout, const std::vector<double>& consistency_limits, std::vector<double>& solution,
                        const IKCallbackFn& solution_callback, moveit_msgs::msg::MoveItErrorCodes& error_code,
                        const kinematics::KinematicsQueryOptions& options) const override;

  bool getPositionFK(const std::vector<std::string>& link_names, const std::vector<double>& joint_angles,
                     std::vector<geometry_msgs::msg::Pose>& poses) const override;

  const std::vector<std::string>& getJointNames() const override;
  const std::vector<std::string>& getLinkNames() const override;

private:
  /// The one IK implementation. timeout bounds the whole call; with single_attempt the node
  /// tries once from the seed and nothing is reseeded.
  bool solve(const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& seed, double timeout,
             bool single_attempt, const std::vector<double>& consistency_limits, std::vector<double>& solution,
             const IKCallbackFn& solution_callback, moveit_msgs::msg::MoveItErrorCodes& error_code) const;

  const moveit::core::JointModelGroup* group_ = nullptr;

  // A private node with its own executor thread: MoveIt's node is already spinning, and a
  // blocking call from inside one of its callbacks could otherwise never receive the reply.
  rclcpp::Node::SharedPtr client_node_;
  rclcpp::Client<manipulapy_msgs::srv::SolveIK>::SharedPtr client_;
  rclcpp::executors::SingleThreadedExecutor::UniquePtr executor_;
  std::atomic<bool> stop_{ false };
  std::thread spinner_;
};

}  // namespace manipulapy_kinematics_plugin
