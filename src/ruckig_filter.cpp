/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2024, Andrew Zelenak
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of PickNik Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Author: Andy Zelenak
   Modified for ROS 2 Humble compatibility with std::vector interface.
 */

#include <online_signal_smoothing/ruckig_filter.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/logging.hpp>

// Disable -Wold-style-cast because all _THROTTLE macros trigger this
#pragma GCC diagnostic ignored "-Wold-style-cast"

namespace online_signal_smoothing
{

bool RuckigFilterPlugin::initialize(rclcpp::Node::SharedPtr node, moveit::core::RobotModelConstPtr robot_model,
                                    size_t num_joints)
{
  node_ = node;
  robot_model_ = robot_model;
  num_joints_ = num_joints;

  // Declare and get parameters
  if (!node_->has_parameter("update_period"))
  {
    node_->declare_parameter("update_period", 0.02);
  }
  node_->get_parameter("update_period", update_period_);

  if (!node_->has_parameter("planning_group_name"))
  {
    node_->declare_parameter("planning_group_name", "");
  }
  node_->get_parameter("planning_group_name", planning_group_name_);

  if (planning_group_name_.empty())
  {
    RCLCPP_ERROR(node_->get_logger(), "RuckigFilterPlugin requires 'planning_group_name' parameter to be set.");
    return false;
  }

  if (update_period_ <= 0.0)
  {
    RCLCPP_ERROR(node_->get_logger(), "update_period must be > 0.0, got %f", update_period_);
    return false;
  }

  RCLCPP_INFO(node_->get_logger(), "RuckigFilterPlugin initialized with update_period: %f, planning_group: %s",
              update_period_, planning_group_name_.c_str());

  // Ruckig needs the joint vel/accel/jerk bounds
  ruckig::InputParameter<ruckig::DynamicDOFs> ruckig_input(num_joints);
  if (!getVelAccelJerkBounds(ruckig_input.max_velocity, ruckig_input.max_acceleration, ruckig_input.max_jerk))
  {
    return false;
  }
  ruckig_input.current_position = std::vector<double>(num_joints, 0.0);
  ruckig_input.current_velocity = std::vector<double>(num_joints, 0.0);
  ruckig_input.current_acceleration = std::vector<double>(num_joints, 0.0);
  ruckig_input.synchronization = ruckig::Synchronization::Phase;

  ruckig_input_ = ruckig_input;

  ruckig_output_.emplace(ruckig::OutputParameter<ruckig::DynamicDOFs>(num_joints));

  ruckig_.emplace(ruckig::Ruckig<ruckig::DynamicDOFs>(num_joints, update_period_));

  return true;
}

bool RuckigFilterPlugin::doSmoothing(std::vector<double>& positions)
{
  if (!ruckig_input_ || !ruckig_output_ || !ruckig_)
  {
    RCLCPP_ERROR(node_->get_logger(), "The Ruckig smoother was not initialized");
    return false;
  }

  if (positions.size() != num_joints_)
  {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                          "Position vector size mismatch: expected %zu, got %zu", num_joints_, positions.size());
    return false;
  }

  if (have_initial_ruckig_output_)
  {
    ruckig_output_->pass_to_input(*ruckig_input_);
  }

  // Update Ruckig target state
  ruckig_input_->target_position = positions;
  // We don't know what the next command will be. Assume velocity continues forward based on current state,
  // target_acceleration is zero.
  for (size_t i = 0; i < num_joints_; ++i)
  {
    ruckig_input_->target_velocity.at(i) =
        ruckig_input_->current_velocity.at(i) + ruckig_input_->current_acceleration.at(i) * update_period_;
  }
  // target_acceleration remains a vector of zeroes

  // Call the Ruckig algorithm
  ruckig::Result ruckig_result = ruckig_->update(*ruckig_input_, *ruckig_output_);

  // Finished means the target state can be reached in this timestep.
  // Working means the target state can be reached but not in this timestep.
  // ErrorSynchronizationCalculation means smoothing was successful but the robot will deviate a bit from the desired
  // path.
  // See https://github.com/pantor/ruckig/blob/master/include/ruckig/input_parameter.hpp
  if (ruckig_result != ruckig::Result::Finished && ruckig_result != ruckig::Result::Working &&
      ruckig_result != ruckig::Result::ErrorSynchronizationCalculation)
  {
    RCLCPP_ERROR(node_->get_logger(), "Ruckig jerk-limited smoothing failed with code: %d",
                 static_cast<int>(ruckig_result));
    printRuckigState();
    // Return without modifying the positions
    have_initial_ruckig_output_ = false;
    return true;
  }

  // Update the target state with Ruckig output
  positions = ruckig_output_->new_position;
  have_initial_ruckig_output_ = true;

  return true;
}

bool RuckigFilterPlugin::reset(const std::vector<double>& positions)
{
  if (!ruckig_input_)
  {
    RCLCPP_ERROR(node_->get_logger(), "Cannot reset - Ruckig not initialized");
    return false;
  }

  // Initialize Ruckig with positions and zero velocity/acceleration
  ruckig_input_->current_position = positions;
  ruckig_input_->current_velocity = std::vector<double>(positions.size(), 0.0);
  ruckig_input_->current_acceleration = std::vector<double>(positions.size(), 0.0);

  have_initial_ruckig_output_ = false;
  return true;
}

bool RuckigFilterPlugin::getVelAccelJerkBounds(std::vector<double>& joint_velocity_bounds,
                                               std::vector<double>& joint_acceleration_bounds,
                                               std::vector<double>& joint_jerk_bounds)
{
  if (!robot_model_)
  {
    RCLCPP_ERROR(node_->get_logger(), "The robot model was not initialized.");
    return false;
  }

  joint_velocity_bounds.clear();
  joint_acceleration_bounds.clear();
  joint_jerk_bounds.clear();

  auto joint_model_group = robot_model_->getJointModelGroup(planning_group_name_);
  if (!joint_model_group)
  {
    RCLCPP_ERROR(node_->get_logger(), "Could not find joint model group '%s'", planning_group_name_.c_str());
    return false;
  }

  for (const auto& joint : joint_model_group->getActiveJointModels())
  {
    const auto& bound = joint->getVariableBounds(joint->getName());

    if (bound.velocity_bounded_)
    {
      // Assume symmetric limits
      joint_velocity_bounds.push_back(bound.max_velocity_);
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "No joint velocity limit defined for %s.", joint->getName().c_str());
      return false;
    }

    if (bound.acceleration_bounded_)
    {
      // Assume symmetric limits
      joint_acceleration_bounds.push_back(bound.max_acceleration_);
    }
    else
    {
      RCLCPP_WARN(node_->get_logger(), "No joint acceleration limit defined for %s.", joint->getName().c_str());
      return false;
    }

    if (bound.jerk_bounded_)
    {
      // Assume symmetric limits
      joint_jerk_bounds.push_back(bound.max_jerk_);
    }
    else
    {
      RCLCPP_WARN(node_->get_logger(), "No joint jerk limit was defined for %s. The output from Ruckig will not be jerk-limited.",
                  joint->getName().c_str());
      return false;
    }
  }

  return true;
}

void RuckigFilterPlugin::printRuckigState()
{
  if (ruckig_ && ruckig_input_ && ruckig_output_)
  {
    RCLCPP_INFO(node_->get_logger(), "Ruckig delta_time: %f\nRuckig input:\n%s\nRuckig output:\n%s",
                ruckig_->delta_time, ruckig_input_->to_string().c_str(), ruckig_output_->to_string().c_str());
  }
}
}  // namespace online_signal_smoothing

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(online_signal_smoothing::RuckigFilterPlugin, online_signal_smoothing::SmoothingBaseClass)
