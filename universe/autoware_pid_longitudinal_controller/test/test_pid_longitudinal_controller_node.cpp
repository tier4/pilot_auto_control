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

#include "autoware/pid_longitudinal_controller/pid_longitudinal_controller_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware/agnocast_wrapper/node.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace
{
using autoware::motion::control::pid_longitudinal_controller::PidLongitudinalControllerConfig;
using autoware::motion::control::pid_longitudinal_controller::PidLongitudinalControllerNode;

/// One parameter, the field of the configuration it has to reach, and the value expected
/// there.
struct Mapping
{
  rclcpp::Parameter parameter;
  std::function<double(const PidLongitudinalControllerConfig &)> field;
  double expected;
};

/// Every parameter that reaches a single field. Each value differs from the value the
/// shipped parameter file carries and from every other value here, so that a parameter
/// which is not read, or which is read into the field of another, fails the test.
std::vector<Mapping> single_field_mappings()
{
  using Config = PidLongitudinalControllerConfig;
  return {
    {rclcpp::Parameter("ctrl_period", 0.04),
     [](const Config & c) { return c.longitudinal_ctrl_period; }, 0.04},
    {rclcpp::Parameter("trajectory_reference_mode", std::string("temporal")),
     [](const Config & c) { return c.use_temporal_trajectory; }, 1.0},
    {rclcpp::Parameter("wheel_base", 2.9), [](const Config & c) { return c.wheel_base; }, 2.9},
    {rclcpp::Parameter("front_overhang", 1.11), [](const Config & c) { return c.front_overhang; },
     1.11},
    {rclcpp::Parameter("delay_compensation_time", 0.23),
     [](const Config & c) { return c.delay_compensation_time; }, 0.23},
    {rclcpp::Parameter("enable_smooth_stop", false),
     [](const Config & c) { return c.enable_smooth_stop; }, 0.0},
    {rclcpp::Parameter("enable_overshoot_emergency", false),
     [](const Config & c) { return c.enable_overshoot_emergency; }, 0.0},
    {rclcpp::Parameter("enable_large_tracking_error_emergency", false),
     [](const Config & c) { return c.enable_large_tracking_error_emergency; }, 0.0},
    {rclcpp::Parameter("enable_emergency_exit_without_stop", true),
     [](const Config & c) { return c.enable_emergency_exit_without_stop; }, 1.0},
    {rclcpp::Parameter("enable_slope_compensation", false),
     [](const Config & c) { return c.enable_slope_compensation; }, 0.0},
    {rclcpp::Parameter("enable_keep_stopped_until_steer_convergence", false),
     [](const Config & c) { return c.enable_keep_stopped_until_steer_convergence; }, 0.0},
    {rclcpp::Parameter("drive_state_stop_dist", 0.61),
     [](const Config & c) { return c.state_transition_params.drive_state_stop_dist; }, 0.61},
    {rclcpp::Parameter("drive_state_offset_stop_dist", 1.12),
     [](const Config & c) { return c.state_transition_params.drive_state_offset_stop_dist; }, 1.12},
    {rclcpp::Parameter("stopping_state_stop_dist", 0.63),
     [](const Config & c) { return c.state_transition_params.stopping_state_stop_dist; }, 0.63},
    {rclcpp::Parameter("stopped_state_entry_duration_time", 0.14),
     [](const Config & c) { return c.state_transition_params.stopped_state_entry_duration_time; },
     0.14},
    {rclcpp::Parameter("stopped_state_entry_vel", 0.015),
     [](const Config & c) { return c.state_transition_params.stopped_state_entry_vel; }, 0.015},
    {rclcpp::Parameter("stopped_state_entry_acc", 0.16),
     [](const Config & c) { return c.state_transition_params.stopped_state_entry_acc; }, 0.16},
    {rclcpp::Parameter("emergency_state_overshoot_stop_dist", 1.57),
     [](const Config & c) { return c.state_transition_params.emergency_state_overshoot_stop_dist; },
     1.57},
    {rclcpp::Parameter("kp", 1.08), [](const Config & c) { return c.pid_gains.kp; }, 1.08},
    {rclcpp::Parameter("ki", 0.18), [](const Config & c) { return c.pid_gains.ki; }, 0.18},
    {rclcpp::Parameter("kd", 0.019), [](const Config & c) { return c.pid_gains.kd; }, 0.019},
    {rclcpp::Parameter("max_out", 1.21), [](const Config & c) { return c.pid_limits.max_out; },
     1.21},
    {rclcpp::Parameter("min_out", -1.22), [](const Config & c) { return c.pid_limits.min_out; },
     -1.22},
    {rclcpp::Parameter("max_p_effort", 1.23),
     [](const Config & c) { return c.pid_limits.max_p_effort; }, 1.23},
    {rclcpp::Parameter("min_p_effort", -1.24),
     [](const Config & c) { return c.pid_limits.min_p_effort; }, -1.24},
    {rclcpp::Parameter("max_i_effort", 0.34),
     [](const Config & c) { return c.pid_limits.max_i_effort; }, 0.34},
    {rclcpp::Parameter("min_i_effort", -0.35),
     [](const Config & c) { return c.pid_limits.min_i_effort; }, -0.35},
    {rclcpp::Parameter("max_d_effort", 0.036),
     [](const Config & c) { return c.pid_limits.max_d_effort; }, 0.036},
    {rclcpp::Parameter("min_d_effort", -0.037),
     [](const Config & c) { return c.pid_limits.min_d_effort; }, -0.037},
    {rclcpp::Parameter("lpf_vel_error_gain", 0.91),
     [](const Config & c) { return c.lpf_vel_error_gain; }, 0.91},
    {rclcpp::Parameter("enable_integration_at_low_speed", true),
     [](const Config & c) { return c.enable_integration_at_low_speed; }, 1.0},
    {rclcpp::Parameter("current_vel_threshold_pid_integration", 0.52),
     [](const Config & c) { return c.current_vel_threshold_pid_integrate; }, 0.52},
    {rclcpp::Parameter("time_threshold_before_pid_integration", 2.13),
     [](const Config & c) { return c.time_threshold_before_pid_integrate; }, 2.13},
    {rclcpp::Parameter("ff_scale_min", 0.54), [](const Config & c) { return c.ff_scale_min; },
     0.54},
    {rclcpp::Parameter("ff_scale_max", 2.15), [](const Config & c) { return c.ff_scale_max; },
     2.15},
    {rclcpp::Parameter("enable_velocity_lookahead_feedback", false),
     [](const Config & c) { return c.enable_velocity_lookahead_feedback; }, 0.0},
    {rclcpp::Parameter("velocity_lookahead_time", 1.16),
     [](const Config & c) { return c.velocity_lookahead_time; }, 1.16},
    {rclcpp::Parameter("velocity_lookahead_blend_weight", 0.56),
     [](const Config & c) { return c.velocity_lookahead_blend_weight; }, 0.56},
    {rclcpp::Parameter("enable_brake_keeping_before_stop", true),
     [](const Config & c) { return c.enable_brake_keeping_before_stop; }, 1.0},
    {rclcpp::Parameter("brake_keeping_acc", -0.27),
     [](const Config & c) { return c.brake_keeping_acc; }, -0.27},
    {rclcpp::Parameter("smooth_stop_max_strong_acc", -0.58),
     [](const Config & c) { return c.smooth_stop_params.max_strong_acc; }, -0.58},
    {rclcpp::Parameter("smooth_stop_min_strong_acc", -0.81),
     [](const Config & c) { return c.smooth_stop_params.min_strong_acc; }, -0.81},
    {rclcpp::Parameter("smooth_stop_weak_acc", -0.31),
     [](const Config & c) { return c.smooth_stop_params.weak_acc; }, -0.31},
    {rclcpp::Parameter("smooth_stop_weak_stop_acc", -0.82),
     [](const Config & c) { return c.smooth_stop_params.weak_stop_acc; }, -0.82},
    {rclcpp::Parameter("smooth_stop_strong_stop_acc", -3.41),
     [](const Config & c) { return c.smooth_stop_params.strong_stop_acc; }, -3.41},
    {rclcpp::Parameter("smooth_stop_max_fast_vel", 0.57),
     [](const Config & c) { return c.smooth_stop_params.min_fast_vel; }, 0.57},
    {rclcpp::Parameter("smooth_stop_min_running_vel", 0.011),
     [](const Config & c) { return c.smooth_stop_params.min_running_vel; }, 0.011},
    {rclcpp::Parameter("smooth_stop_min_running_acc", 0.012),
     [](const Config & c) { return c.smooth_stop_params.min_running_acc; }, 0.012},
    {rclcpp::Parameter("smooth_stop_weak_stop_time", 0.83),
     [](const Config & c) { return c.smooth_stop_params.weak_stop_time; }, 0.83},
    {rclcpp::Parameter("smooth_stop_weak_stop_dist", -0.32),
     [](const Config & c) { return c.smooth_stop_params.weak_stop_dist; }, -0.32},
    {rclcpp::Parameter("smooth_stop_strong_stop_dist", -0.53),
     [](const Config & c) { return c.smooth_stop_params.strong_stop_dist; }, -0.53},
    {rclcpp::Parameter("stopped_vel", 0.013),
     [](const Config & c) { return c.stopped_state_params.vel; }, 0.013},
    {rclcpp::Parameter("stopped_acc", -3.42),
     [](const Config & c) { return c.stopped_state_params.acc; }, -3.42},
    {rclcpp::Parameter("emergency_vel", 0.017),
     [](const Config & c) { return c.emergency_state_params.vel; }, 0.017},
    {rclcpp::Parameter("emergency_acc", -5.1),
     [](const Config & c) { return c.emergency_state_params.acc; }, -5.1},
    {rclcpp::Parameter("emergency_jerk", -3.1),
     [](const Config & c) { return c.emergency_state_params.jerk; }, -3.1},
    {rclcpp::Parameter("lpf_acc_error_gain", 0.97),
     [](const Config & c) { return c.lpf_acc_error_gain; }, 0.97},
    {rclcpp::Parameter("acc_feedback_gain", 0.024),
     [](const Config & c) { return c.acc_feedback_gain; }, 0.024},
    {rclcpp::Parameter("max_acc", 3.2), [](const Config & c) { return c.max_acc; }, 3.2},
    {rclcpp::Parameter("min_acc", -5.2), [](const Config & c) { return c.min_acc; }, -5.2},
    {rclcpp::Parameter("max_jerk", 2.25), [](const Config & c) { return c.max_jerk; }, 2.25},
    {rclcpp::Parameter("min_jerk", -5.3), [](const Config & c) { return c.min_jerk; }, -5.3},
    {rclcpp::Parameter("max_acc_cmd_diff", 49.0),
     [](const Config & c) { return c.max_acc_cmd_diff; }, 49.0},
    {rclcpp::Parameter("adaptive_trajectory_velocity_th", 1.17),
     [](const Config & c) { return c.adaptive_trajectory_velocity_th; }, 1.17},
    {rclcpp::Parameter("lpf_pitch_gain", 0.94), [](const Config & c) { return c.lpf_pitch_gain; },
     0.94},
    {rclcpp::Parameter("max_pitch_rad", 0.19), [](const Config & c) { return c.max_pitch_rad; },
     0.19},
    {rclcpp::Parameter("min_pitch_rad", -0.18), [](const Config & c) { return c.min_pitch_rad; },
     -0.18},
    {rclcpp::Parameter("ego_nearest_dist_threshold", 3.6),
     [](const Config & c) { return c.ego_nearest_dist_threshold; }, 3.6},
    {rclcpp::Parameter("ego_nearest_yaw_threshold", 1.07),
     [](const Config & c) { return c.ego_nearest_yaw_threshold; }, 1.07},
  };
}

class PidLongitudinalControllerNodeTest : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }

  /// A node that carries the shipped parameter file, the values the trajectory follower
  /// node and the vehicle description package provide in production, and the given
  /// parameters over all of them.
  autoware::agnocast_wrapper::Node & make_node(
    const std::vector<rclcpp::Parameter> & parameters = {})
  {
    const auto share_dir =
      ament_index_cpp::get_package_share_directory("autoware_pid_longitudinal_controller");

    rclcpp::NodeOptions options;
    options.arguments(
      {"--ros-args", "--params-file",
       share_dir + "/config/autoware_pid_longitudinal_controller.param.yaml"});

    options.append_parameter_override("ctrl_period", 0.03);
    options.append_parameter_override("ego_nearest_dist_threshold", 3.0);
    options.append_parameter_override("ego_nearest_yaw_threshold", 1.046);

    options.append_parameter_override("wheel_radius", 0.39);
    options.append_parameter_override("wheel_width", 0.42);
    options.append_parameter_override("wheel_base", 2.74);
    options.append_parameter_override("wheel_tread", 1.63);
    options.append_parameter_override("front_overhang", 1.0);
    options.append_parameter_override("rear_overhang", 1.03);
    options.append_parameter_override("left_overhang", 0.1);
    options.append_parameter_override("right_overhang", 0.1);
    options.append_parameter_override("vehicle_height", 2.5);
    options.append_parameter_override("max_steer_angle", 0.70);

    for (const auto & parameter : parameters) {
      options.parameter_overrides().push_back(parameter);
    }

    node_ = std::make_shared<autoware::agnocast_wrapper::Node>("test_node", options);
    // The trajectory follower node declares this one before building the controller.
    node_->declare_parameter<double>("ctrl_period");
    return *node_;
  }

  std::shared_ptr<autoware::agnocast_wrapper::Node> node_;
};
}  // namespace

/// createConfig copies each parameter into one field of the configuration. Every parameter
/// is given a value that no other parameter has, so a parameter that is not read, or that
/// is copied into the field of another parameter, leaves a field with an unexpected value.
TEST_F(PidLongitudinalControllerNodeTest, EachParameterIsCopiedIntoItsOwnField)
{
  const auto mappings = single_field_mappings();
  std::vector<rclcpp::Parameter> parameters;
  for (const auto & mapping : mappings) {
    parameters.push_back(mapping.parameter);
  }
  auto & node = make_node(parameters);

  const auto config = PidLongitudinalControllerNode::createConfig(node);

  for (const auto & mapping : mappings) {
    EXPECT_DOUBLE_EQ(mapping.field(config), mapping.expected) << mapping.parameter.get_name();
  }
}

/// Each slope_source name selects its own source.
TEST_F(PidLongitudinalControllerNodeTest, EachSlopeSourceNameSelectsItsSource)
{
  using SlopeSource = PidLongitudinalControllerConfig::SlopeSource;
  const std::vector<std::pair<std::string, SlopeSource>> sources = {
    {"raw_pitch", SlopeSource::RAW_PITCH},
    {"trajectory_pitch", SlopeSource::TRAJECTORY_PITCH},
    {"trajectory_adaptive", SlopeSource::TRAJECTORY_ADAPTIVE},
    {"trajectory_goal_adaptive", SlopeSource::TRAJECTORY_GOAL_ADAPTIVE},
  };
  for (const auto & [name, source] : sources) {
    auto & node = make_node({rclcpp::Parameter("slope_source", name)});

    const auto config = PidLongitudinalControllerNode::createConfig(node);

    EXPECT_EQ(config.slope_source, source) << name;
  }
}

/// The trajectory follower node declares trajectory_reference_mode before it builds the
/// controller, so the controller reads the value already declared instead of declaring it.
TEST_F(PidLongitudinalControllerNodeTest, ReferenceModeDeclaredByTheTrajectoryFollowerIsApplied)
{
  auto & node = make_node();
  node.declare_parameter<std::string>("trajectory_reference_mode", "temporal");

  const auto config = PidLongitudinalControllerNode::createConfig(node);

  EXPECT_TRUE(config.use_temporal_trajectory);
}
