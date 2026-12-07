#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

using FollowJT = control_msgs::action::FollowJointTrajectory;
using Client = rclcpp_action::Client<FollowJT>;

// Moves the given joints to one pose, takes `seconds` to get there,
// and waits until the controller says it is done. Returns true on success.
bool send_goal_and_wait(
  rclcpp::Node::SharedPtr node, Client::SharedPtr client,
  const std::vector<std::string> & joints,
  const std::vector<double> & angles, double seconds)
{
  FollowJT::Goal goal;
  goal.trajectory.joint_names = joints;

  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = angles;
  point.time_from_start = rclcpp::Duration::from_seconds(seconds);
  goal.trajectory.points.push_back(point);

  auto goal_future = client->async_send_goal(goal);
  if (rclcpp::spin_until_future_complete(node, goal_future) !=
      rclcpp::FutureReturnCode::SUCCESS) {
    return false;
  }
  auto handle = goal_future.get();
  if (!handle) {
    return false;  // goal was rejected
  }
  auto result_future = client->async_get_result(handle);
  rclcpp::spin_until_future_complete(node, result_future);
  return result_future.get().code == rclcpp_action::ResultCode::SUCCEEDED;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("commander");

  auto arm_client = rclcpp_action::create_client<FollowJT>(
    node, "/arm_controller/follow_joint_trajectory");
  auto gripper_client = rclcpp_action::create_client<FollowJT>(
    node, "/gripper_controller/follow_joint_trajectory");

  if (!arm_client->wait_for_action_server(std::chrono::seconds(10)) ||
      !gripper_client->wait_for_action_server(std::chrono::seconds(10))) {
    RCLCPP_ERROR(node->get_logger(), "Action server not available");
    return 1;
  }

  const std::vector<std::string> arm_joints = {
    "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"};
  const double OPEN = 1.0;    // gripper values (radians)
  const double CLOSED = 0.0;

  // Two small helpers so each step is one short line
  auto arm = [&](std::vector<double> angles, double seconds) {
    return send_goal_and_wait(node, arm_client, arm_joints, angles, seconds);
  };
  auto gripper = [&](double angle, double seconds) {
    return send_goal_and_wait(node, gripper_client, {"gripper"}, {angle}, seconds);
  };
  // Logs the step name; stops the program if the step failed
  auto check = [&](const char * name, bool ok) {
    if (ok) {
      RCLCPP_INFO(node->get_logger(), "Done: %s", name);
    } else {
      RCLCPP_ERROR(node->get_logger(), "FAILED: %s", name);
    }
    return ok;
  };

  // Pose order: pan, lift, elbow, wrist_flex, wrist_roll
  if (!check("home, wrist turned", arm({0.0, 0.0, 0.0, 0.0, 1.57}, 1.0))) return 1;
  if (!check("open gripper", gripper(OPEN, 1.0))) return 1;
  if (!check("approach", arm({0.06, 0.8, 0.8, 0.0, 1.57}, 1.0))) return 1;
  if (!check("grasp pose", arm({0.06, 0.39, 0.39, 0.0, 1.57}, 1.0))) return 1;

  // The cube stops the jaws before 0.0, so this step may report a failure
  // even when the grip is fine. We log it but carry on.
  check("close gripper", gripper(CLOSED, 1.0));

  if (!check("lift a little", arm({0.06, -0.5, 0.75, 0.0, 1.57}, 1.0))) return 1;
  if (!check("lift", arm({0.06, -1.0, 1.0, 0.0, 1.57}, 1.0))) return 1;
  if (!check("carry", arm({1.0, -1.0, 1.0, 0.0, 1.57}, 1.0))) return 1;
  if (!check("lower", arm({1.0, 0.41, 0.39, 0.0, 1.57}, 1.0))) return 1;
  if (!check("release", gripper(OPEN, 1.0))) return 1;
  if (!check("lift clear", arm({0.8, -0.5, 0.8, 0.0, 1.57}, 1.0))) return 1;
  if (!check("home", arm({0.0, 0.0, 0.0, 0.0, 1.57}, 1.0))) return 1;

  RCLCPP_INFO(node->get_logger(), "Pick and place finished");
  rclcpp::shutdown();
  return 0;
}