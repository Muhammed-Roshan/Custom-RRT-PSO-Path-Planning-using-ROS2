#include "nav2_rrt_planner/rrt_planner.hpp"
#include "pluginlib/class_list_macros.hpp"

#include <random>
#include <cmath>
#include <algorithm>

namespace nav2_rrt_planner
{

struct Node {
  geometry_msgs::msg::Point point;
  int parent;
};

// simple euclidean dist
static double euclid(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

static bool pointIsFree(const nav2_costmap_2d::Costmap2D *costmap, double x, double y)
{
  if (!costmap) return false;
  unsigned int mx, my;
  if (!costmap->worldToMap(x, y, mx, my)) return false;
  unsigned char c = costmap->getCost(mx, my);
  return c < nav2_costmap_2d::LETHAL_OBSTACLE;
}

static bool segmentIsFree(const nav2_costmap_2d::Costmap2D *costmap,
                          const geometry_msgs::msg::Point &a,
                          const geometry_msgs::msg::Point &b,
                          double resolution)
{
  double d = euclid(a, b);
  int steps = std::max(2, static_cast<int>(std::ceil(d / resolution)));
  for (int i = 0; i <= steps; ++i) {
    double t = static_cast<double>(i) / steps;
    double x = a.x + t * (b.x - a.x);
    double y = a.y + t * (b.y - a.y);
    if (!pointIsFree(costmap, x, y)) return false;
  }
  return true;
}

static geometry_msgs::msg::Point steer(const geometry_msgs::msg::Point &from,
                                       const geometry_msgs::msg::Point &to,
                                       double step)
{
  geometry_msgs::msg::Point p = from;
  double d = euclid(from, to);
  if (d <= step) return to;
  p.x += step * (to.x - from.x) / d;
  p.y += step * (to.y - from.y) / d;
  return p;
}

void RRTPSOPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  name_ = std::move(name);
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  if (costmap_ros_) {
    costmap_ = costmap_ros_->getCostmap();
    global_frame_ = costmap_ros_->getGlobalFrameID();
    resolution_ = costmap_->getResolution();
  }

  // declare & fetch parameters
  node_->declare_parameter(name_ + ".step_size", step_size_);
  node_->declare_parameter(name_ + ".goal_threshold", goal_threshold_);
  node_->declare_parameter(name_ + ".max_iter", max_iter_);
  node_->declare_parameter(name_ + ".pso_iters", pso_iters_);
  node_->declare_parameter(name_ + ".inertia", inertia_);
  node_->declare_parameter(name_ + ".cognitive", cognitive_);
  node_->declare_parameter(name_ + ".social", social_);

  step_size_ = node_->get_parameter(name_ + ".step_size").as_double();
  goal_threshold_ = node_->get_parameter(name_ + ".goal_threshold").as_double();
  max_iter_ = node_->get_parameter(name_ + ".max_iter").as_int();
  pso_iters_ = node_->get_parameter(name_ + ".pso_iters").as_int();
  inertia_ = node_->get_parameter(name_ + ".inertia").as_double();
  cognitive_ = node_->get_parameter(name_ + ".cognitive").as_double();
  social_ = node_->get_parameter(name_ + ".social").as_double();

  tree_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("rrt_star_pso", 10);

  RCLCPP_INFO(node_->get_logger(), "[RRT+PSO] configured (frame: %s)", global_frame_.c_str());
}

void RRTPSOPlanner::cleanup()
{
  tree_pub_.reset();
  costmap_ = nullptr;
  costmap_ros_.reset();
  node_.reset();
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "[RRT+PSO] cleaned up");
}

void RRTPSOPlanner::activate()
{
  RCLCPP_INFO(node_->get_logger(), "[RRT+PSO] activated");
}

void RRTPSOPlanner::deactivate()
{
  RCLCPP_INFO(node_->get_logger(), "[RRT+PSO] deactivated");
}

nav_msgs::msg::Path RRTPSOPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path empty;
  empty.header = start.header;

  if (!costmap_ros_ || !costmap_) {
    RCLCPP_ERROR(node_->get_logger(), "[RRT+PSO] costmap not ready");
    return empty;
  }

  if (start.header.frame_id != global_frame_ || goal.header.frame_id != global_frame_) {
    RCLCPP_ERROR(node_->get_logger(), "[RRT+PSO] frame mismatch (expected %s)", global_frame_.c_str());
    return empty;
  }

  nav_msgs::msg::Path raw = runRRT(start, goal);
  if (raw.poses.empty()) {
    RCLCPP_WARN(node_->get_logger(), "[RRT+PSO] RRT failed to find a path");
    return raw;
  }

  nav_msgs::msg::Path refined = refineWithPSO(raw, goal);
  refined.header = raw.header;
  refined.header.stamp = node_->now();

  RCLCPP_INFO(node_->get_logger(), "[RRT+PSO] plan produced with %zu poses", refined.poses.size());
  return refined;
}

nav_msgs::msg::Path RRTPSOPlanner::runRRT(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path path;
  path.header = start.header;
  tree_edges_.clear();

  // costmap area
  double min_x = costmap_->getOriginX();
  double min_y = costmap_->getOriginY();
  double max_x = min_x + costmap_->getSizeInCellsX() * costmap_->getResolution();
  double max_y = min_y + costmap_->getSizeInCellsY() * costmap_->getResolution();

  // rng
  std::random_device rd;
  std::mt19937 gen(rd());
  std::uniform_real_distribution<> ux(min_x, max_x);
  std::uniform_real_distribution<> uy(min_y, max_y);

  // nodes
  std::vector<Node> nodes;
  Node s; s.point = start.pose.position; s.parent = -1;
  nodes.push_back(s);

  int goal_idx = -1;

  for (int iter = 0; iter < max_iter_; ++iter) {
    geometry_msgs::msg::Point sample;
    if ((iter % 10) == 0) {
      sample = goal.pose.position;
    } else {
      sample.x = ux(gen);
      sample.y = uy(gen);
      sample.z = 0.0;
    }

    // nearest node
    int nearest = 0;
    double best_d = euclid(nodes[0].point, sample);
    for (size_t i = 1; i < nodes.size(); ++i) {
      double d = euclid(nodes[i].point, sample);
      if (d < best_d) { best_d = d; nearest = static_cast<int>(i); }
    }

    geometry_msgs::msg::Point new_p = steer(nodes[nearest].point, sample, step_size_);
    if (!segmentIsFree(costmap_, nodes[nearest].point, new_p, resolution_)) continue;

    // add node
    Node nn; nn.point = new_p; nn.parent = nearest;
    nodes.push_back(nn);
    tree_edges_.push_back({nodes[nearest].point, new_p});
    int new_idx = static_cast<int>(nodes.size()) - 1;

    // goal check
    if (euclid(new_p, goal.pose.position) < goal_threshold_) {
      Node g; g.point = goal.pose.position; g.parent = new_idx;
      nodes.push_back(g);
      tree_edges_.push_back({nodes[new_idx].point, g.point});
      goal_idx = static_cast<int>(nodes.size()) - 1;
      RCLCPP_INFO(node_->get_logger(), "[RRT] goal reached at iter %d (nodes=%zu)", iter, nodes.size());
      break;
    }
  }

  if (goal_idx != -1) {
    std::vector<geometry_msgs::msg::PoseStamped> poses;
    int idx = goal_idx;
    while (idx != -1) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position = nodes[idx].point;
      ps.pose.orientation.w = 1.0;
      poses.push_back(ps);
      idx = nodes[idx].parent;
    }
    std::reverse(poses.begin(), poses.end());
    path.poses = poses;
  } else {
    RCLCPP_WARN(node_->get_logger(), "[RRT] failed to reach goal (nodes=%zu)", tree_edges_.size());
  }

  // publish tree
  if (tree_pub_) {
    visualization_msgs::msg::Marker mk;
    mk.header.frame_id = global_frame_;
    mk.header.stamp = node_->now();
    mk.ns = "rrt_pso_tree";
    mk.id = 0;
    mk.type = visualization_msgs::msg::Marker::LINE_LIST;
    mk.action = visualization_msgs::msg::Marker::ADD;
    mk.scale.x = 0.02;
    mk.color.r = 1.0; mk.color.g = 0.0; mk.color.b = 0.0; mk.color.a = 1.0;
    for (auto &e : tree_edges_) {
      mk.points.push_back(e.first);
      mk.points.push_back(e.second);
    }
    tree_pub_->publish(mk);
  }

  return path;
}

nav_msgs::msg::Path RRTPSOPlanner::refineWithPSO(
  const nav_msgs::msg::Path & raw_path,
  const geometry_msgs::msg::PoseStamped & /*goal*/)
{
  nav_msgs::msg::Path out = raw_path;
  if (out.poses.size() < 3) return out;

  // interior waypoints are particles (exclude first & last)
  int n = static_cast<int>(out.poses.size()) - 2;
  std::vector<std::array<double,2>> pos(n), vel(n), pbest(n), gbest;
  std::vector<double> pbest_cost(n, 1e9);

  for (int i = 0; i < n; ++i) {
    pos[i][0] = out.poses[i+1].pose.position.x;
    pos[i][1] = out.poses[i+1].pose.position.y;
    vel[i][0] = vel[i][1] = 0.0;
    pbest[i] = pos[i];
    pbest_cost[i] = 1e9;
  }

  auto compute_cost = [&](const std::vector<std::array<double,2>> &cand)->double {
    double cost = 0.0;
    geometry_msgs::msg::Point prev = out.poses.front().pose.position;
    for (int i = 0; i < n; ++i) {
      geometry_msgs::msg::Point cur; cur.x = cand[i][0]; cur.y = cand[i][1]; cur.z = 0.0;
      if (!segmentIsFree(costmap_, prev, cur, resolution_)) return 1e9;
      cost += euclid(prev, cur);
      prev = cur;
    }
    geometry_msgs::msg::Point last = out.poses.back().pose.position;
    if (!segmentIsFree(costmap_, prev, last, resolution_)) return 1e9;
    cost += euclid(prev, last);
    return cost;
  };

  gbest = pos;
  double gbest_cost = compute_cost(pos);
  for (int it = 0; it < pso_iters_; ++it) {
    // random generator
    static thread_local std::mt19937 gen((std::random_device())());
    std::uniform_real_distribution<> ur(0.0, 1.0);
    for (int i = 0; i < n; ++i) {
      double r1 = ur(gen), r2 = ur(gen);
      vel[i][0] = inertia_ * vel[i][0] + cognitive_ * r1 * (pbest[i][0] - pos[i][0])
                  + social_ * r2 * (gbest[i][0] - pos[i][0]);
      vel[i][1] = inertia_ * vel[i][1] + cognitive_ * r1 * (pbest[i][1] - pos[i][1])
                  + social_ * r2 * (gbest[i][1] - pos[i][1]);

      pos[i][0] += vel[i][0];
      pos[i][1] += vel[i][1];

      // clamp to costmap bounds
      double ox = costmap_->getOriginX();
      double oy = costmap_->getOriginY();
      double mx = costmap_->getSizeInCellsX() * costmap_->getResolution();
      double my = costmap_->getSizeInCellsY() * costmap_->getResolution();
      pos[i][0] = std::clamp(pos[i][0], ox, ox + mx);
      pos[i][1] = std::clamp(pos[i][1], oy, oy + my);
    }

    double cost = compute_cost(pos);
    if (cost < gbest_cost) {
      gbest_cost = cost;
      gbest = pos;
    }

    // update personal bests simply by comparing current overall cost (conservative)
    for (int i = 0; i < n; ++i) {
      double c = compute_cost(pos);
      if (c < pbest_cost[i]) {
        pbest_cost[i] = c;
        pbest[i] = pos[i];
      }
    }
  }

  // write back
  for (int i = 0; i < n; ++i) {
    out.poses[i+1].pose.position.x = gbest[i][0];
    out.poses[i+1].pose.position.y = gbest[i][1];
  }

  return out;
}

}  // namespace nav2_rrt_planner

PLUGINLIB_EXPORT_CLASS(nav2_rrt_planner::RRTPSOPlanner, nav2_core::GlobalPlanner);
