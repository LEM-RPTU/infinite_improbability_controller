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

// based on https://github.com/ros-navigation/navigation2/blob/humble/nav2_behavior_tree/include/nav2_behavior_tree/plugins/action/remove_passed_goals_action.hpp

#ifndef NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__PUBLISH_WAYPOINTS_TO_CONTROLLER_HPP_
#define NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__PUBLISH_WAYPOINTS_TO_CONTROLLER_HPP_

#include <vector>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "behaviortree_cpp_v3/action_node.h"

namespace nav2_behavior_tree
{

class PublishGoalsViaServiceRequest : public BT::ActionNodeBase
{
public:
  typedef std::vector<geometry_msgs::msg::PoseStamped> Goals;

  PublishGoalsViaServiceRequest(
    const std::string & xml_tag_name,
    const BT::NodeConfiguration & conf);

  /**
   * @brief Function to read parameters and initialize class variables
   */
  void initialize();

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<Goals>("goals", "Goals (waypoints), that will be published"),
    };
  }

  rclcpp::Client<nav2_iic_interfaces::srv::GiveWaypointsToMpc>::SharedPtr waypoints_srv_client;

private:
  void halt() override {}
  BT::NodeStatus tick() override;

  bool initialized_;
};

}  // namespace nav2_behavior_tree

#endif  // NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__PUBLISH_WAYPOINTS_TO_CONTROLLER_HPP_