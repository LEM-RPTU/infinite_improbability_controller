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

#include "nav2_iic_plugin/bt_waypoint_pub.hpp"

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
  rclcpp::Node::SharedPtr node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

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
  rclcpp::Node::SharedPtr node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  callback_group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
  callback_group_executor_.add_callback_group(callback_group_, node->get_node_base_interface());
  
  

  if (!initialized_) {
    initialize();
    RCLCPP_INFO(node->get_logger(), "initialized the BT node PublishGoalsViaServiceRequest");
  }
    Goals goal_poses;
    getInput("goals", goal_poses);
    using namespace nav2_util::geometry_utils;  // NOLINT
    std::shared_ptr<nav2_iic_interfaces::srv::GiveWaypointsToMpc_Request> request = std::make_shared<nav2_iic_interfaces::srv::GiveWaypointsToMpc::Request>();
    request->waypoints.poses = goal_poses;
    RCLCPP_INFO(node->get_logger(), "Requesting service call to give waypoints to MPC with %zu waypoints", request->waypoints.poses.size());

    auto future = waypoints_srv_client->async_send_request(request);
    auto rc = callback_group_executor_.spin_until_future_complete(future, 1s);
      if (rc != rclcpp::FutureReturnCode::SUCCESS) {
        waypoints_srv_client->remove_pending_request(future);
        return BT::NodeStatus::FAILURE;
      }

      auto response = future.get();  // SharedPtr to Response, only after SUCCESS
      if (!response) {
        return BT::NodeStatus::FAILURE;
      }

      RCLCPP_INFO(node->get_logger(), "Give waypoints to MPC responded");
      return BT::NodeStatus::SUCCESS;

    // rclcpp::Client<nav2_iic_interfaces::srv::GiveWaypointsToMpc>::FutureAndRequestId future = waypoints_srv_client->async_send_request(request);
    // if (rclcpp::spin_until_future_complete(node, future) == rclcpp::FutureReturnCode::SUCCESS){
    //   rclcpp::Client<nav2_iic_interfaces::srv::GiveWaypointsToMpc>::SharedResponse reponse = future.get();
    //   RCLCPP_INFO(node->get_logger(), "Give waypoints to MPC responded with success");
    //   return BT::NodeStatus::SUCCESS; 
    // } else {
    //   return BT::NodeStatus::FAILURE;
    // }
  }
}  // namespace nav2_behavior_tree

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_behavior_tree::PublishGoalsViaServiceRequest>("PublishGoalsViaServiceRequest");
}