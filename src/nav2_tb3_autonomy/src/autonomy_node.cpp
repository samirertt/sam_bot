#include "autonomy_node.h"
#include "navigation_behaviors.h"

#include <behaviortree_cpp/bt_factory.h>
#include <chrono>


using namespace std::chrono_literals;

const std::string bt_xml_dir =
  ament_index_cpp::get_package_share_directory("nav2_tb3_autonomy") + "/bt_xml";

AutonomyNode::AutonomyNode(const std::string & node_name)
: Node(node_name)
{
  declare_parameter("location_file", "none");
}

void AutonomyNode::setup()
{
  create_behavior_tree();

  timer_ = create_wall_timer(
    500ms,
    std::bind(&AutonomyNode::update_behavior_tree, this));
}

void AutonomyNode::create_behavior_tree()
{
  BT::BehaviorTreeFactory factory;

  factory.registerBuilder<GoToPose>(
    "GoToPose",
    [this](const std::string & name,
           const BT::NodeConfiguration & config)
    {
      return std::make_unique<GoToPose>(
        name, config, shared_from_this());
    });

  tree_ = factory.createTreeFromFile(bt_xml_dir + "/tree.xml");
}

void AutonomyNode::update_behavior_tree()
{
  auto status = tree_.tickOnce();

  switch (status)
  {
    case BT::NodeStatus::RUNNING:
      return;

    case BT::NodeStatus::SUCCESS:
      timer_->cancel();
      RCLCPP_INFO(get_logger(), "BT finished successfully");
      return;

    case BT::NodeStatus::FAILURE:
      timer_->cancel();
      RCLCPP_ERROR(get_logger(), "BT failed");
      return;

    case BT::NodeStatus::IDLE:
    case BT::NodeStatus::SKIPPED:
      return;
  }
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<AutonomyNode>("autonomy_node");
  node->setup();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
