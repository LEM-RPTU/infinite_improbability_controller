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
#include "nav2_iic_interfaces/srv/give_waypoints_to_mpc.hpp"
#include "nav2_util/geometry_utils.hpp"

#include "nav2_iic_behavior_tree/bt_waypoint_pub.hpp"

namespace nav2_behavior_tree
{

PublishGoalsViaServiceRequest::PublishGoalsViaServiceRequest(
  const std::string & name,
  const BT::NodeConfiguration & conf)
: BT::ActionNodeBase(name, conf),
  initialized_(false)
{}

void PublishGoalsViaServiceRequest::initialize()
{
  auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

  RCLCPP_INFO(
    node->get_logger(),
    "test output of my BT node PublishGoalsViaServiceRequest");

  RCLCPP_INFO(
    node->get_logger(),
    "test namespace: %s", node->get_namespace());

  waypoints_srv_client = node->create_client<nav2_iic_interfaces::srv::GiveWaypointsToMpc>("give_waypoints_to_mpc");
  RCLCPP_INFO(
    node->get_logger(),
    "GIVIVNG WAYPOINTS THRU service client");
    
  while (!waypoints_srv_client->wait_for_service(1s))
  {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(node->get_logger(), "Interrupted while waiting for the service. Exiting.");
    }
    RCLCPP_INFO(node->get_logger(), "service not available, waiting again... inside the new pkg");
  }
  initialized_ = true;
}

inline BT::NodeStatus PublishGoalsViaServiceRequest::tick()
{
  setStatus(BT::NodeStatus::RUNNING);

  if (!initialized_) {
    initialize();
  }

  // Stays empty if the port is not set (NavigateToPose): the controller then clears its waypoints.
  Goals goal_poses;
  getInput("goals", goal_poses);

  using namespace nav2_util::geometry_utils;  // NOLINT

  auto request = std::make_shared<nav2_iic_interfaces::srv::GiveWaypointsToMpc::Request>();
  request->waypoints.poses = goal_poses;
  if(goal_poses.size() > 0)
    request->waypoints.header = goal_poses[0].header;
  else
    request->waypoints.header.frame_id = "map";
  auto future = waypoints_srv_client->async_send_request(request);
  //future.wait(); // TODO: fix this! The whole point of using a service instead of a topic is, that I can wait here until I can be sure, that the python-node has stored the waypoints before we continue here. But somehow I get stuck because of the wait()


  return BT::NodeStatus::SUCCESS;
}

}  // namespace nav2_behavior_tree

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_behavior_tree::PublishGoalsViaServiceRequest>("PublishGoalsViaServiceRequest");
}