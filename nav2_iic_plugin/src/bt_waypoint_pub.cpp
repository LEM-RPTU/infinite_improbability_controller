// Copyright (c) 2021 Samsung Research America
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// based on https://github.com/ros-navigation/navigation2/blob/humble/nav2_behavior_tree/plugins/action/remove_passed_goals_action.cpp

#include <string>
#include <memory>
#include <limits>
#include <chrono>
using namespace std::chrono_literals;

#include "nav_msgs/msg/path.hpp"
#include "nav2_util/geometry_utils.hpp"

#include "nav2_iic_plugin/bt_waypoint_pub.hpp"

namespace nav2_behavior_tree
{

PublishGoalsViaServiceRequest::PublishGoalsViaServiceRequest(
  const std::string & name,
  const BT::NodeConfiguration & conf)
: BtServiceNode<nav2_iic_interfaces::srv::GiveWaypointsToMpc>(name, conf)
{}


BT::PortsList PublishGoalsViaServiceRequest::providedPorts()
  {
    return providedBasicPorts( 
      {
      BT::InputPort<Goals>("goals", "Goals (waypoints), that will be published")
    });
  }

void PublishGoalsViaServiceRequest::on_tick()
{
  Goals goal_poses;
  getInput("goals", goal_poses);
  request_->waypoints.poses = goal_poses;
  //RCLCPP_INFO(node_->get_logger(), "Requesting service call to give waypoints to MPC with %zu waypoints", request_->waypoints.poses.size());
}

BT::NodeStatus PublishGoalsViaServiceRequest::on_completion(const std::shared_ptr<nav2_iic_interfaces::srv::GiveWaypointsToMpc::Response> future_result_)
{
  if (!future_result_) {
    RCLCPP_ERROR(node_->get_logger(), "Service call to give waypoints to MPC failed");
    return BT::NodeStatus::FAILURE;
  }
  //RCLCPP_INFO(node_->get_logger(), "Give waypoints to MPC responded");
  // -> will also succeed if service was called but failed!!
  return BT::NodeStatus::SUCCESS;
}

}  // namespace nav2_behavior_tree

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_behavior_tree::PublishGoalsViaServiceRequest>("PublishGoalsViaServiceRequest");
}