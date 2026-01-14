#include "navigation_behaviors.h"

#include <behaviortree_cpp/bt_factory.h>
#include <yaml-cpp/yaml.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <string>
#include <vector>

GoToPose::GoToPose(const std::string & name,
                   const BT::NodeConfiguration & config,
                   rclcpp::Node::SharedPtr node_ptr)
: BT::StatefulActionNode(name, config),
  node_ptr_(node_ptr),
  done_flag_(false)
{
  action_client_ptr_ =
    rclcpp_action::create_client<NavigateToPose>(
      node_ptr_, "/navigate_to_pose");
}

BT::PortsList GoToPose::providedPorts()
{
  return {
    BT::InputPort<std::string>("loc")
  };
}

BT::NodeStatus GoToPose::onStart()
{
  /* -----------------------------
   * Get BT input (BT.CPP v4)
   * ----------------------------- */
  auto loc = getInput<std::string>("loc");
  if (!loc)
  {
    throw BT::RuntimeError(
      "GoToPose missing required input [loc]: ",
      loc.error());
  }

  /* -----------------------------
   * Load YAML locations
   * ----------------------------- */
  const std::string location_file =
    node_ptr_->get_parameter("location_file").as_string();

  YAML::Node locations = YAML::LoadFile(location_file);

  if (!locations[loc.value()])
  {
    throw BT::RuntimeError(
      "Location key not found in YAML: ", loc.value());
  }

  std::vector<float> pose =
    locations[loc.value()].as<std::vector<float>>();

  if (pose.size() < 3)
  {
    throw BT::RuntimeError(
      "Pose must have at least [x, y, yaw]");
  }

  /* -----------------------------
   * Prepare Nav2 goal
   * ----------------------------- */
  auto goal_msg = NavigateToPose::Goal();
  goal_msg.pose.header.frame_id = "map";
  goal_msg.pose.header.stamp = node_ptr_->now();

  goal_msg.pose.pose.position.x = pose[0];
  goal_msg.pose.pose.position.y = pose[1];

  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, pose[2]);
  q.normalize();
  goal_msg.pose.pose.orientation = tf2::toMsg(q);

  /* -----------------------------
   * Send goal
   * ----------------------------- */
  done_flag_ = false;

  auto send_goal_options =
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions();

  send_goal_options.result_callback =
    std::bind(&GoToPose::nav_to_pose_callback,
              this,
              std::placeholders::_1);

  action_client_ptr_->async_send_goal(goal_msg, send_goal_options);

  RCLCPP_INFO(
    node_ptr_->get_logger(),
    "[GoToPose] Sent goal [%s]",
    loc.value().c_str());

  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus GoToPose::onRunning()
{
  if (done_flag_)
  {
    RCLCPP_INFO(
      node_ptr_->get_logger(),
      "[GoToPose] Goal reached");

    return BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::RUNNING;
}

void GoToPose::nav_to_pose_callback(
  const GoalHandleNav::WrappedResult & result)
{
  if (result.code == rclcpp_action::ResultCode::SUCCEEDED)
  {
    done_flag_ = true;
  }
}
