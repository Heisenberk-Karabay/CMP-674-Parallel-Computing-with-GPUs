#include "mppi_controller/mppi_controller.hpp"
#include <algorithm>

MPPIController::MPPIController(ros::NodeHandle& nh)
  : state_received_(false),
    current_waypoint_idx_(0),
    rng_(std::random_device{}()),
    noise_dist_(0.0, 1.0)
{
  nh.param("K", K_, 1000);
  nh.param("T", T_, 30);
  nh.param("dt", dt_, 0.05);
  nh.param("lambda", lambda_, 1.0);
  nh.param("max_acc", max_acc_, 3.0);
  nh.param("sigma", sigma_, 1.5);
  nh.param("w_goal", w_goal_, 10.0);
  nh.param("w_vel", w_vel_, 0.1);
  nh.param("w_acc", w_acc_, 0.01);
  nh.param("w_height", w_height_, 5000.0);
  nh.param("w_terminal", w_terminal_, 20.0);
  nh.param("min_height", min_height_, 0.5);
  nh.param("waypoint_threshold", waypoint_threshold_, 1.0);

  U_.resize(T_, Eigen::Vector3d::Zero());
  buildTrack();

  std::string metrics_file;
  nh.param<std::string>("metrics_file", metrics_file, "/home/dev/cpu_metrics.csv");
  metrics_ = std::make_unique<MetricsRecorder>(metrics_file);

  odom_sub_ = nh.subscribe("/hummingbird/ground_truth/odometry", 1,
                            &MPPIController::odomCallback, this);

  cmd_pub_ = nh.advertise<trajectory_msgs::MultiDOFJointTrajectory>(
    "/hummingbird/command/trajectory", 1);

  marker_pub_ = nh.advertise<visualization_msgs::MarkerArray>(
    "/mppi/sampled_trajectories", 1);

  best_path_pub_ = nh.advertise<nav_msgs::Path>(
    "/mppi/best_trajectory", 1);

  ref_path_pub_ = nh.advertise<nav_msgs::Path>(
    "/mppi/reference_path", 1);

  timer_ = nh.createTimer(ros::Duration(dt_),
                           &MPPIController::runMPPI, this);

  ROS_INFO("MPPI Controller (CPU) ready");
  ROS_INFO("K=%d T=%d dt=%.2f lambda=%.2f sigma=%.2f", K_, T_, dt_, lambda_, sigma_);
  ROS_INFO("min_height=%.2f", min_height_);
  ROS_INFO("metrics -> %s", metrics_file.c_str());
}

void MPPIController::saveMetrics()
{
  if (metrics_) metrics_->printSummary();
}

void MPPIController::buildTrack()
{
  int num_points = 20;
  double radius = 3.0;
  double height = 2.0;

  for (int i = 0; i < num_points; ++i)
  {
    double angle = 2.0 * M_PI * i / num_points;
    track_.push_back(Eigen::Vector3d(
      radius * std::cos(angle),
      radius * std::sin(angle),
      height));
  }
  ROS_INFO("Track: %zu waypoints radius=%.1f height=%.1f", track_.size(), radius, height);
}

Eigen::Vector3d MPPIController::getCurrentWaypoint()
{
  return track_[current_waypoint_idx_];
}

void MPPIController::updateWaypoint()
{
  Eigen::Vector3d wp = getCurrentWaypoint();
  if ((pos_ - wp).norm() < waypoint_threshold_)
  {
    current_waypoint_idx_ = (current_waypoint_idx_ + 1) % track_.size();
    ROS_INFO("Next waypoint: %d/%zu", current_waypoint_idx_, track_.size());
  }
}

void MPPIController::odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
{
  pos_ << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;
  vel_ << msg->twist.twist.linear.x, msg->twist.twist.linear.y, msg->twist.twist.linear.z;

  if (!state_received_)
    ROS_INFO("First state: [%.2f, %.2f, %.2f]", pos_.x(), pos_.y(), pos_.z());

  state_received_ = true;
}

std::pair<Eigen::Vector3d, Eigen::Vector3d> MPPIController::dynamics(
  const Eigen::Vector3d& pos,
  const Eigen::Vector3d& vel,
  const Eigen::Vector3d& acc,
  double dt)
{
  return {pos + vel * dt + 0.5 * acc * dt * dt, vel + acc * dt};
}

double MPPIController::stageCost(
  const Eigen::Vector3d& pos,
  const Eigen::Vector3d& vel,
  const Eigen::Vector3d& acc,
  const Eigen::Vector3d& waypoint)
{
  double height_cost = 0.0;
  if (pos.z() < min_height_)
    height_cost = w_height_ * std::pow(min_height_ - pos.z(), 2);

  return w_goal_ * (pos - waypoint).squaredNorm()
       + w_vel_ * vel.squaredNorm()
       + w_acc_ * acc.squaredNorm()
       + height_cost;
}

double MPPIController::terminalCost(
  const Eigen::Vector3d& pos,
  const Eigen::Vector3d& waypoint)
{
  return w_terminal_ * (pos - waypoint).squaredNorm();
}

void MPPIController::runMPPI(const ros::TimerEvent&)
{
  if (!state_received_) return;

  metrics_->startLoop();

  if (pos_.z() < min_height_)
  {
    ROS_WARN_THROTTLE(0.5, "Below min height %.2f - climbing!", min_height_);
    Eigen::Vector3d safe = pos_;
    safe.z() = min_height_ + 0.5;
    publishCommand(safe);
    return;
  }

  updateWaypoint();
  Eigen::Vector3d waypoint = getCurrentWaypoint();

  std::vector<std::vector<Eigen::Vector3d>> eps(K_, std::vector<Eigen::Vector3d>(T_));
  for (int k = 0; k < K_; ++k)
    for (int t = 0; t < T_; ++t)
      eps[k][t] = Eigen::Vector3d(
        noise_dist_(rng_) * sigma_,
        noise_dist_(rng_) * sigma_,
        noise_dist_(rng_) * sigma_);

  metrics_->startRollout();

  std::vector<double> costs(K_, 0.0);
  std::vector<std::vector<Eigen::Vector3d>> trajs(K_, std::vector<Eigen::Vector3d>(T_));

  for (int k = 0; k < K_; ++k)
  {
    Eigen::Vector3d pos = pos_;
    Eigen::Vector3d vel = vel_;
    for (int t = 0; t < T_; ++t)
    {
      Eigen::Vector3d acc = (U_[t] + eps[k][t]).cwiseMax(-max_acc_).cwiseMin(max_acc_);
      costs[k] += stageCost(pos, vel, acc, waypoint);
      auto [np, nv] = dynamics(pos, vel, acc, dt_);
      pos = np; vel = nv;
      trajs[k][t] = pos;
    }
    costs[k] += terminalCost(pos, waypoint);
  }

  metrics_->endRollout();

  double beta = *std::min_element(costs.begin(), costs.end());
  std::vector<double> weights(K_);
  double wsum = 0.0;
  for (int k = 0; k < K_; ++k)
  {
    weights[k] = std::exp(-(costs[k] - beta) / lambda_);
    wsum += weights[k];
  }
  for (int k = 0; k < K_; ++k) weights[k] /= wsum;

  for (int t = 0; t < T_; ++t)
  {
    Eigen::Vector3d we = Eigen::Vector3d::Zero();
    for (int k = 0; k < K_; ++k) we += weights[k] * eps[k][t];
    U_[t] = (U_[t] + we).cwiseMax(-max_acc_).cwiseMin(max_acc_);
  }

  int best_k = std::min_element(costs.begin(), costs.end()) - costs.begin();

  Eigen::Vector3d acc = U_[0];
  for (int t = 0; t < T_ - 1; ++t) U_[t] = U_[t + 1];
  U_[T_ - 1] = Eigen::Vector3d::Zero();

  Eigen::Vector3d dir = (waypoint - pos_).normalized();
  double step = std::min((waypoint - pos_).norm(), 0.3);
  Eigen::Vector3d blend = (0.7 * dir + 0.3 * acc.normalized()).normalized();
  Eigen::Vector3d target = pos_ + blend * step;
  target.z() = std::max(target.z(), min_height_);

  publishCommand(target);
  publishVisualization(trajs, costs, trajs[best_k]);
  publishReferencePath();

  double err = (pos_ - waypoint).norm();
  metrics_->endLoop(K_, err, current_waypoint_idx_);

  ROS_INFO_THROTTLE(1.0,
    "WP[%d/%zu] pos=[%.1f,%.1f,%.1f] dist=%.2f rollout=%.2fms iter=%d",
    current_waypoint_idx_, track_.size(),
    pos_.x(), pos_.y(), pos_.z(),
    err, metrics_->getLastRolloutTime(), metrics_->getSampleCount());
}

void MPPIController::publishCommand(const Eigen::Vector3d& target_pos)
{
  trajectory_msgs::MultiDOFJointTrajectory msg;
  msg.header.stamp = ros::Time::now();
  msg.header.frame_id = "world";

  trajectory_msgs::MultiDOFJointTrajectoryPoint pt;
  geometry_msgs::Transform tf;
  tf.translation.x = target_pos.x();
  tf.translation.y = target_pos.y();
  tf.translation.z = target_pos.z();
  tf.rotation.w = 1.0;
  pt.transforms.push_back(tf);
  pt.velocities.push_back(geometry_msgs::Twist());
  pt.accelerations.push_back(geometry_msgs::Twist());
  pt.time_from_start = ros::Duration(dt_);
  msg.points.push_back(pt);
  cmd_pub_.publish(msg);
}

void MPPIController::publishVisualization(
  const std::vector<std::vector<Eigen::Vector3d>>& trajs,
  const std::vector<double>& costs,
  const std::vector<Eigen::Vector3d>& best_traj)
{
  visualization_msgs::MarkerArray arr;
  double cmin = *std::min_element(costs.begin(), costs.end());
  double cmax = *std::max_element(costs.begin(), costs.end());
  double crng = cmax - cmin + 1e-6;

  for (int k = 0; k < K_; k += 10)
  {
    visualization_msgs::Marker m;
    m.header.frame_id = "world";
    m.header.stamp = ros::Time::now();
    m.ns = "sampled"; m.id = k;
    m.type = visualization_msgs::Marker::LINE_STRIP;
    m.action = visualization_msgs::Marker::ADD;
    m.scale.x = 0.02;
    double t = (costs[k] - cmin) / crng;
    m.color.r = t; m.color.g = 1.0 - t; m.color.b = 0.0; m.color.a = 0.3;

    geometry_msgs::Point s;
    s.x = pos_.x(); s.y = pos_.y(); s.z = pos_.z();
    m.points.push_back(s);

    for (const auto& p : trajs[k])
    {
      geometry_msgs::Point gp;
      gp.x = p.x(); gp.y = p.y(); gp.z = p.z();
      m.points.push_back(gp);
    }
    m.lifetime = ros::Duration(dt_ * 2);
    arr.markers.push_back(m);
  }

  visualization_msgs::Marker bm;
  bm.header.frame_id = "world";
  bm.header.stamp = ros::Time::now();
  bm.ns = "best"; bm.id = 0;
  bm.type = visualization_msgs::Marker::LINE_STRIP;
  bm.action = visualization_msgs::Marker::ADD;
  bm.scale.x = 0.08;
  bm.color.r = 0.0; bm.color.g = 0.5; bm.color.b = 1.0; bm.color.a = 1.0;

  geometry_msgs::Point s;
  s.x = pos_.x(); s.y = pos_.y(); s.z = pos_.z();
  bm.points.push_back(s);
  for (const auto& p : best_traj)
  {
    geometry_msgs::Point gp;
    gp.x = p.x(); gp.y = p.y(); gp.z = p.z();
    bm.points.push_back(gp);
  }
  bm.lifetime = ros::Duration(dt_ * 2);
  arr.markers.push_back(bm);
  marker_pub_.publish(arr);

  nav_msgs::Path path;
  path.header.frame_id = "world";
  path.header.stamp = ros::Time::now();
  for (const auto& p : best_traj)
  {
    geometry_msgs::PoseStamped ps;
    ps.header.frame_id = "world";
    ps.pose.position.x = p.x();
    ps.pose.position.y = p.y();
    ps.pose.position.z = p.z();
    ps.pose.orientation.w = 1.0;
    path.poses.push_back(ps);
  }
  best_path_pub_.publish(path);
}

void MPPIController::publishReferencePath()
{
  nav_msgs::Path path;
  path.header.frame_id = "world";
  path.header.stamp = ros::Time::now();
  for (const auto& wp : track_)
  {
    geometry_msgs::PoseStamped ps;
    ps.header.frame_id = "world";
    ps.pose.position.x = wp.x();
    ps.pose.position.y = wp.y();
    ps.pose.position.z = wp.z();
    ps.pose.orientation.w = 1.0;
    path.poses.push_back(ps);
  }
  ref_path_pub_.publish(path);
}
