#include <algorithm>
#include <string>
#include <memory>

#include "nav2_core/exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "AROB_lab4/llc_controller.hpp"
#include "nav2_util/geometry_utils.hpp"

using std::hypot;
using std::min;
using std::max;
using std::abs;
using nav2_util::declare_parameter_if_not_declared;
using nav2_util::geometry_utils::euclidean_distance;

namespace p10_llc_controller
{

/**
 * Find element in iterator with the minimum calculated value
 */
template<typename Iter, typename Getter>
Iter min_by(Iter begin, Iter end, Getter getCompareVal)
{
  if (begin == end) {
    return end;
  }
  auto lowest = getCompareVal(*begin);
  Iter lowest_it = begin;
  for (Iter it = ++begin; it != end; ++it) {
    auto comp = getCompareVal(*it);
    if (comp < lowest) {
      lowest = comp;
      lowest_it = it;
    }
  }
  return lowest_it;
}

void LLCLocalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, const std::shared_ptr<tf2_ros::Buffer> tf,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;

  auto node = node_.lock();

  costmap_ros_ = costmap_ros;
  tf_ = tf;
  plugin_name_ = name;
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  declare_parameter_if_not_declared(
    node, plugin_name_ + ".lookahead_dist",
    rclcpp::ParameterValue(0.4));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".transform_tolerance", rclcpp::ParameterValue(
      0.1));

  // I start adding here for Exercise 7
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".k_p",
    rclcpp::ParameterValue(1.5));

declare_parameter_if_not_declared(
    node, plugin_name_ + ".k_i",
    rclcpp::ParameterValue(0.001));

declare_parameter_if_not_declared(
    node, plugin_name_ + ".k_d",
    rclcpp::ParameterValue(0.2));

declare_parameter_if_not_declared(
    node, plugin_name_ + ".k_rho",
    rclcpp::ParameterValue(0.5));

declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_linear_vel",
    rclcpp::ParameterValue(0.20));

declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_angular_vel",
    rclcpp::ParameterValue(1.0));

  node->get_parameter(plugin_name_ + ".lookahead_dist", lookahead_dist_);    
  double transform_tolerance;
  node->get_parameter(plugin_name_ + ".transform_tolerance", transform_tolerance);
  node->get_parameter(plugin_name_ + ".k_p", k_p_);
  node->get_parameter(plugin_name_ + ".k_i", k_i_);
  node->get_parameter(plugin_name_ + ".k_d", k_d_);
  node->get_parameter(plugin_name_ + ".k_rho", krho_);
  node->get_parameter(plugin_name_ + ".max_linear_vel", max_linear_vel_);
  node->get_parameter(plugin_name_ + ".max_angular_vel", max_angular_vel_);

  transform_tolerance_ = rclcpp::Duration::from_seconds(transform_tolerance);

  global_pub_ = node->create_publisher<nav_msgs::msg::Path>("received_global_plan", 1);
}

void LLCLocalPlanner::cleanup()
{
  RCLCPP_INFO(
    logger_,
    "Cleaning up controller: %s of type llc_controller::LLCLocalPlanner",
    plugin_name_.c_str());
  global_pub_.reset();
}

void LLCLocalPlanner::activate()
{
  integral_error_ = 0.0;
  previous_error_ = 0.0;
  initialized_ = false;
  RCLCPP_INFO(
    logger_,
    "Activating controller: %s of type llc_controller::LLCLocalPlanner\"  %s",
    plugin_name_.c_str(),plugin_name_.c_str());
  global_pub_->on_activate();
}

void LLCLocalPlanner::deactivate()
{
  RCLCPP_INFO(
    logger_,
    "Dectivating controller: %s of type llc_controller::LLCLocalPlanner\"  %s",
    plugin_name_.c_str(),plugin_name_.c_str());
  global_pub_->on_deactivate();
}

void LLCLocalPlanner::setSpeedLimit(const double& speed_limit, const bool& percentage)
{
  (void) speed_limit;
  (void) percentage;
}

geometry_msgs::msg::TwistStamped LLCLocalPlanner::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
   (void)velocity;
  // (void)goal_checker;

  auto transformed_plan = transformGlobalPlan(pose);

  // Find the first pose which is at a distance greater than the specified lookahed distance
  auto goal_pose_it = std::find_if(
    transformed_plan.poses.begin(), transformed_plan.poses.end(), [&](const auto & ps) {
      return hypot(ps.pose.position.x, ps.pose.position.y) >= lookahead_dist_;
    });

  // If the last pose is still within lookahed distance, take the last pose
  if (goal_pose_it == transformed_plan.poses.end()) {
    goal_pose_it = std::prev(transformed_plan.poses.end());
  }
  
  auto goal_pose = goal_pose_it->pose;

  //include here your code for the low level controller
  double x = goal_pose.position.x;
  double y = goal_pose.position.y;
  double alpha = std::atan2(y, x);

  auto final_goal = global_plan_.poses.back();
  final_goal.header.frame_id = global_plan_.header.frame_id;
  final_goal.header.stamp = pose.header.stamp;
  geometry_msgs::msg::PoseStamped final_goal_local;

  if (!transformPose(tf_, costmap_ros_->getBaseFrameID(),
    final_goal, final_goal_local, transform_tolerance_))
    {
        throw nav2_core::PlannerException("Unable to transform final goal");
    }
  double rho = hypot(final_goal_local.pose.position.x, final_goal_local.pose.position.y);

  if (!initialized_) { // If it is the first time, we dont have previous values
      previous_error_ = alpha;
      integral_error_ = 0.0;
      initialized_ = true;
  }

  // Discrete PID controller
  integral_error_ += alpha;
  integral_error_ = max(-50.0, min(50.0, integral_error_));
  double derivative = alpha - previous_error_;
  double omega = k_p_ * alpha + k_i_ * integral_error_ + k_d_ * derivative;
  previous_error_ = alpha;

  // Linear velocity
  double v = krho_ * rho * std::cos(alpha);

  // We stop when the goal is reached
  geometry_msgs::msg::Pose pose_tolerance;
  geometry_msgs::msg::Twist velocity_tolerance;
  if (!goal_checker ||
      !goal_checker->getTolerances(pose_tolerance, velocity_tolerance))
  {
      throw nav2_core::PlannerException("Unable to obtain goal tolerances");
  }
  double xy_tolerance = pose_tolerance.position.x;
  double yaw_tolerance = tf2::getYaw(pose_tolerance.orientation);

  if (rho <= xy_tolerance) {
    v = 0.0;
    double yaw_error = tf2::getYaw(final_goal_local.pose.orientation);
    if (abs(yaw_error) <= yaw_tolerance) {
      omega = 0.0;
    }
    else {
      omega = k_p_ * yaw_error;
    }

    integral_error_ = 0.0;
    initialized_ = false;
  }

  // Velocity saturation
  v = max(0.0, min(max_linear_vel_, v));
  omega = max(-max_angular_vel_, min(max_angular_vel_, omega));

  // Create and publish a TwistStamped message with the desired velocity
  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header.frame_id = costmap_ros_->getBaseFrameID();//pose.header.frame_id;
  cmd_vel.header.stamp = clock_->now();
  cmd_vel.twist.linear.x = v; // 0.0;
  cmd_vel.twist.angular.z = omega; //0.0;

  return cmd_vel;
}

void LLCLocalPlanner::setPlan(const nav_msgs::msg::Path & path)
{
  global_pub_->publish(path);
  global_plan_ = path;
}

nav_msgs::msg::Path
LLCLocalPlanner::transformGlobalPlan(
  const geometry_msgs::msg::PoseStamped & pose)
{
  // Original mplementation taken fron nav2_dwb_controller

  if (global_plan_.poses.empty()) {
    throw nav2_core::PlannerException("Received plan with zero length");
  }

  // let's get the pose of the robot in the frame of the plan
  geometry_msgs::msg::PoseStamped robot_pose;
  if (!transformPose(
      tf_, global_plan_.header.frame_id, pose,
      robot_pose, transform_tolerance_))
  {
    throw nav2_core::PlannerException("Unable to transform robot pose into global plan's frame");
  }

  // We'll discard points on the plan that are outside the local costmap
  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
  double dist_threshold = std::max(costmap->getSizeInCellsX(), costmap->getSizeInCellsY()) *
    costmap->getResolution() / 2.0;

  // First find the closest pose on the path to the robot
  auto transformation_begin =
    min_by(
    global_plan_.poses.begin(), global_plan_.poses.end(),
    [&robot_pose](const geometry_msgs::msg::PoseStamped & ps) {
      return euclidean_distance(robot_pose, ps);
    });

  // From the closest point, look for the first point that's further then dist_threshold from the
  // robot. These points are definitely outside of the costmap so we won't transform them.
  auto transformation_end = std::find_if(
    transformation_begin, end(global_plan_.poses),
    [&](const auto & global_plan_pose) {
      return euclidean_distance(robot_pose, global_plan_pose) > dist_threshold;
    });

  // Helper function for the transform below. Transforms a PoseStamped from global frame to local
  auto transformGlobalPoseToLocal = [&](const auto & global_plan_pose) {
      // We took a copy of the pose, let's lookup the transform at the current time
      geometry_msgs::msg::PoseStamped stamped_pose, transformed_pose;
      stamped_pose.header.frame_id = global_plan_.header.frame_id;
      stamped_pose.header.stamp = pose.header.stamp;
      stamped_pose.pose = global_plan_pose.pose;
      transformPose(
        tf_, costmap_ros_->getBaseFrameID(),
        stamped_pose, transformed_pose, transform_tolerance_);
      return transformed_pose;
    };

  // Transform the near part of the global plan into the robot's frame of reference.
  nav_msgs::msg::Path transformed_plan;
  std::transform(
    transformation_begin, transformation_end,
    std::back_inserter(transformed_plan.poses),
    transformGlobalPoseToLocal);
  transformed_plan.header.frame_id = costmap_ros_->getBaseFrameID();
  transformed_plan.header.stamp = pose.header.stamp;

  // Remove the portion of the global plan that we've already passed so we don't
  // process it on the next iteration (this is called path pruning)
  global_plan_.poses.erase(begin(global_plan_.poses), transformation_begin);
  global_pub_->publish(transformed_plan);

  if (transformed_plan.poses.empty()) {
    throw nav2_core::PlannerException("Resulting plan has 0 poses in it.");
  }

  return transformed_plan;
}

bool LLCLocalPlanner::transformPose(
  const std::shared_ptr<tf2_ros::Buffer> tf,
  const std::string frame,
  const geometry_msgs::msg::PoseStamped & in_pose,
  geometry_msgs::msg::PoseStamped & out_pose,
  const rclcpp::Duration & transform_tolerance
) const
{
  // Implementation taken as is from nav_2d_utils in nav2_dwb_controller

  if (in_pose.header.frame_id == frame) {
    out_pose = in_pose;
    return true;
  }

  try {
    tf->transform(in_pose, out_pose, frame);
    return true;
  } catch (tf2::ExtrapolationException & ex) {
    auto transform = tf->lookupTransform(
      frame,
      in_pose.header.frame_id,
      tf2::TimePointZero
    );
    if (
      (rclcpp::Time(in_pose.header.stamp) - rclcpp::Time(transform.header.stamp)) >
      transform_tolerance)
    {
      RCLCPP_ERROR(
        rclcpp::get_logger("tf_help"),
        "Transform data too old when converting from %s to %s",
        in_pose.header.frame_id.c_str(),
        frame.c_str()
      );
      RCLCPP_ERROR(
        rclcpp::get_logger("tf_help"),
        "Data time: %ds %uns, Transform time: %ds %uns",
        in_pose.header.stamp.sec,
        in_pose.header.stamp.nanosec,
        transform.header.stamp.sec,
        transform.header.stamp.nanosec
      );
      return false;
    } else {
      tf2::doTransform(in_pose, out_pose, transform);
      return true;
    }
  } catch (tf2::TransformException & ex) {
    RCLCPP_ERROR(
      rclcpp::get_logger("tf_help"),
      "Exception in transformPose: %s",
      ex.what()
    );
    return false;
  }
  return false;
}

}  // namespace p10_llc_controller

// Register this controller as a nav2_core plugin
PLUGINLIB_EXPORT_CLASS(p10_llc_controller::LLCLocalPlanner, nav2_core::Controller)