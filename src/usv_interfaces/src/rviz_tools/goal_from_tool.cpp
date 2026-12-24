#include "usv_interfaces/rviz_tools/goal_from_tool.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_rendering/objects/arrow.hpp>

namespace usv_interfaces
{
namespace rviz_tools
{

GoalFromTool::GoalFromTool()
{
  shortcut_key_ = 'f';
}

void GoalFromTool::onInitialize()
{
  PoseTool::onInitialize();
  setName("GoalFrom");
  arrow_->setColor(0.0, 0.0, 1.0, 1.0); // RGBA

  auto node = context_->getRosNodeAbstraction().lock()->get_raw_node();
  publisher_ = node->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_from", 1);
}

void GoalFromTool::onPoseSet(double x, double y, double theta)
{
  std::string fixed_frame = context_->getFixedFrame().toStdString();
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = fixed_frame;
  pose.header.stamp = context_->getClock()->now();
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.position.z = 0.0;
  
  tf2::Quaternion quat;
  quat.setRPY(0.0, 0.0, theta);
  pose.pose.orientation.x = quat.x();
  pose.pose.orientation.y = quat.y();
  pose.pose.orientation.z = quat.z();
  pose.pose.orientation.w = quat.w();
  
  publisher_->publish(pose);
}

}  // namespace rviz_tools
}  // namespace usv_interfaces

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(usv_interfaces::rviz_tools::GoalFromTool, rviz_common::Tool)
