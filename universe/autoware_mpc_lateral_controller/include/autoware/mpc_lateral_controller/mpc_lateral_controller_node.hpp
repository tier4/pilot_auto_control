// Copyright 2026 TIER IV, Inc.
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

#ifndef AUTOWARE__MPC_LATERAL_CONTROLLER__MPC_LATERAL_CONTROLLER_NODE_HPP_
#define AUTOWARE__MPC_LATERAL_CONTROLLER__MPC_LATERAL_CONTROLLER_NODE_HPP_

#include "autoware/mpc_lateral_controller/mpc_lateral_controller.hpp"
#include "autoware/mpc_lateral_controller/ros_log_writer.hpp"
#include "autoware/trajectory_follower_base/lateral_controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"

#include <autoware/agnocast_wrapper/diagnostic_updater.hpp>
#include <autoware/agnocast_wrapper/node.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>

#include "autoware_internal_debug_msgs/msg/float32_multi_array_stamped.hpp"
#include "autoware_internal_debug_msgs/msg/float32_stamped.hpp"
#include "autoware_internal_debug_msgs/msg/float64_stamped.hpp"
#include "autoware_planning_msgs/msg/trajectory.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::motion::control::mpc_lateral_controller
{
using autoware_internal_debug_msgs::msg::Float32MultiArrayStamped;
using autoware_internal_debug_msgs::msg::Float32Stamped;
using autoware_internal_debug_msgs::msg::Float64Stamped;
using autoware_planning_msgs::msg::Trajectory;
using geometry_msgs::msg::PoseStamped;

/// The node side of the lateral controller. It declares the parameters, builds the
/// controller from them, publishes what a cycle produced and writes what it reported.
class MpcLateralControllerNode : public trajectory_follower::LateralControllerInterface
{
public:
  /// \param node Reference to the node used only for the component and parameter initialization.
  explicit MpcLateralControllerNode(
    autoware::agnocast_wrapper::Node & node,
    std::shared_ptr<autoware::agnocast_wrapper::diagnostic_updater::Updater> diag_updater);
  ~MpcLateralControllerNode() = default;

  /// Read the parameters the controller needs from the node, declaring them on it.
  static MpcLateralControllerConfig createConfig(autoware::agnocast_wrapper::Node & node);

private:
  tl::expected<trajectory_follower::LateralOutput, std::string> run(
    const trajectory_follower::InputData & input_data, const rclcpp::Time & stamp) override;

  void publish(const MpcLateralControllerResult & result);

  void setStatus(diagnostic_updater::DiagnosticStatusWrapper & stat);

  /// Declare the parameters of the optimisation, which can be changed while the node runs.
  static MPCParam declareMPCparameters(autoware::agnocast_wrapper::Node & node);

  rcl_interfaces::msg::SetParametersResult paramCallback(
    const std::vector<rclcpp::Parameter> & parameters);

  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_;

  RosLogWriter writer_;

  std::unique_ptr<MpcLateralController> m_controller;
  std::shared_ptr<autoware::agnocast_wrapper::diagnostic_updater::Updater> diag_updater_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr m_set_param_res;

  AUTOWARE_PUBLISHER_PTR(Trajectory) m_pub_predicted_traj;
  AUTOWARE_PUBLISHER_PTR(Trajectory) m_pub_predicted_traj_frenet;
  AUTOWARE_PUBLISHER_PTR(Trajectory) m_pub_resampled_reference_traj;
  AUTOWARE_PUBLISHER_PTR(PoseStamped) m_pub_nearest_pose;
  AUTOWARE_PUBLISHER_PTR(Trajectory) m_pub_nearest_segment_traj;
  AUTOWARE_PUBLISHER_PTR(Float32MultiArrayStamped) m_pub_nearest_info;
  AUTOWARE_PUBLISHER_PTR(Float32MultiArrayStamped) m_pub_debug_values;
  AUTOWARE_PUBLISHER_PTR(Float32Stamped) m_pub_steer_offset;
  AUTOWARE_PUBLISHER_PTR(Float64Stamped) m_pub_processing_time_ms;
};
}  // namespace autoware::motion::control::mpc_lateral_controller

#endif  // AUTOWARE__MPC_LATERAL_CONTROLLER__MPC_LATERAL_CONTROLLER_NODE_HPP_
