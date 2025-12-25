/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2024, PickNik Inc.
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

/* Author: Paul Gesel
Description: applies smoothing by limiting the acceleration between consecutive commands.
The purpose of the plugin is to prevent the robot's acceleration limits from being violated by instantaneous changes
to the servo command topics.

Modified for ROS 2 Humble compatibility with std::vector interface.
 */

#pragma once

#include <cstddef>
#include <memory>
#include <vector>

#include <online_signal_smoothing/smoothing_base_class.hpp>
#include <moveit/robot_model/robot_model.h>

#include <osqp.h>
#include <Eigen/Core>
#include <Eigen/Sparse>

namespace online_signal_smoothing
{

// Forward declaration
struct OSQPDataWrapper;

// Plugin
class AccelerationLimitedPlugin : public SmoothingBaseClass
{
public:
  /**
   * Initialize the acceleration based smoothing plugin
   * @param node ROS node, used for parameter retrieval
   * @param robot_model typically used to retrieve vel/accel/jerk limits
   * @param num_joints number of actuated joints in the JointGroup Servo controls
   * @return True if initialization was successful
   */
  bool initialize(rclcpp::Node::SharedPtr node, moveit::core::RobotModelConstPtr robot_model,
                  size_t num_joints) override;

  /**
   * Smooth the command signals for all DOF. This function limits the change in velocity using the acceleration
   * specified in the robot model.
   * @param positions array of joint position commands
   * @return True if smoothing was successful
   */
  bool doSmoothing(std::vector<double>& positions) override;

  /**
   * Reset to a given joint state. This method must be called before doSmoothing.
   * @param positions reset the filters to the joint positions
   * @return True if reset was successful
   */
  bool reset(const std::vector<double>& positions) override;

  /**
   * memory allocated by osqp is freed in destructor
   */
  ~AccelerationLimitedPlugin() override;

private:
  /** \brief Pointer to rclcpp node handle.  */
  rclcpp::Node::SharedPtr node_;
  /** \brief The number of joints in the robot's planning group.  */
  size_t num_joints_;
  /** \brief Update period for velocity calculations */
  double update_period_;
  /** \brief Planning group name */
  std::string planning_group_name_;
  /** \brief Last velocities and positions received */
  Eigen::VectorXd last_velocities_;
  Eigen::VectorXd last_positions_;
  /** \brief Intermediate variables used in calculations */
  Eigen::VectorXd cur_acceleration_;
  Eigen::VectorXd positions_offset_;
  Eigen::VectorXd velocities_offset_;
  /** \brief Extracted joint limits from robot model */
  Eigen::VectorXd max_acceleration_limits_;
  Eigen::VectorXd min_acceleration_limits_;
  /** \brief Pointer to robot model */
  moveit::core::RobotModelConstPtr robot_model_;
  /** \brief Constraint matrix for optimization problem */
  Eigen::SparseMatrix<double> constraints_sparse_;
  /** \brief osqp types used for optimization problem */
  std::shared_ptr<OSQPDataWrapper> osqp_data_;
  OSQPWorkspace* osqp_workspace_ = nullptr;
  OSQPSettings osqp_settings_;
};
}  // namespace online_signal_smoothing
