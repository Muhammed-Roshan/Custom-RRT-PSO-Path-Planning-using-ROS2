#ifndef NAV2_RRT_PLANNER__RRT_PLANNER_HPP_
#define NAV2_RRT_PLANNER__RRT_PLANNER_HPP_

#include <string>
#include <memory>
#include <vector>

#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "tf2_ros/buffer.h"

namespace nav2_rrt_planner
{

class RRTPSOPlanner : public nav2_core::GlobalPlanner
{
public:
  RRTPSOPlanner() = default;
  ~RRTPSOPlanner() override = default;

  // lifecycle interface
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  // main planner call
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

protected:
  // RRT helpers (simple RRT, no rewiring)
  nav_msgs::msg::Path runRRT(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal);

  // PSO refinement on intermediate points
  nav_msgs::msg::Path refineWithPSO(
    const nav_msgs::msg::Path & raw_path,
    const geometry_msgs::msg::PoseStamped & goal);

  // members
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::shared_ptr<tf2_ros::Buffer> tf_;

  std::string name_;
  std::string global_frame_;

  // RRT params
  double step_size_{0.3};
  double goal_threshold_{0.35};
  int max_iter_{800};
  double resolution_{0.05};

  // PSO params
  int pso_iters_{30};
  double inertia_{0.5};
  double cognitive_{1.0};
  double social_{1.2};

  // visualization
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr tree_pub_;
  std::vector<std::pair<geometry_msgs::msg::Point, geometry_msgs::msg::Point>> tree_edges_;
};

}  // namespace nav2_rrt_planner

#endif  // NAV2_RRT_PLANNER__RRT_PLANNER_HPP_
