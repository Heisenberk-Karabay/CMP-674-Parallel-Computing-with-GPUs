#pragma once

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <trajectory_msgs/MultiDOFJointTrajectory.h>
#include <trajectory_msgs/MultiDOFJointTrajectoryPoint.h>
#include <geometry_msgs/Transform.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/MarkerArray.h>
#include <Eigen/Dense>
#include <random>
#include <vector>
#include <cmath>
#include <memory>
#include "mppi_controller/metrics.hpp"

class MPPIController
{
public:
  MPPIController(ros::NodeHandle& nh);
  void saveMetrics();

private:
  ros::Subscriber odom_sub_;
  ros::Publisher cmd_pub_;
  ros::Publisher marker_pub_;
  ros::Publisher best_path_pub_;
  ros::Publisher ref_path_pub_;
  ros::Timer timer_;

  Eigen::Vector3d pos_;
  Eigen::Vector3d vel_;
  bool state_received_;

  std::vector<Eigen::Vector3d> track_;
  int current_waypoint_idx_;
  double waypoint_threshold_;

  int K_;
  int T_;
  double dt_;
  double lambda_;
  double max_acc_;
  double sigma_;

  double w_goal_;
  double w_vel_;
  double w_acc_;
  double w_height_;
  double w_terminal_;
  double min_height_;

  std::vector<Eigen::Vector3d> U_;

  std::mt19937 rng_;
  std::normal_distribution<double> noise_dist_;

  std::unique_ptr<MetricsRecorder> metrics_;

  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
  void runMPPI(const ros::TimerEvent& event);
  void buildTrack();
  Eigen::Vector3d getCurrentWaypoint();
  void updateWaypoint();

  std::pair<Eigen::Vector3d, Eigen::Vector3d> dynamics(
    const Eigen::Vector3d& pos,
    const Eigen::Vector3d& vel,
    const Eigen::Vector3d& acc,
    double dt);

  double stageCost(
    const Eigen::Vector3d& pos,
    const Eigen::Vector3d& vel,
    const Eigen::Vector3d& acc,
    const Eigen::Vector3d& waypoint);

  double terminalCost(
    const Eigen::Vector3d& pos,
    const Eigen::Vector3d& waypoint);

  void publishCommand(const Eigen::Vector3d& target_pos);

  void publishVisualization(
    const std::vector<std::vector<Eigen::Vector3d>>& trajectories,
    const std::vector<double>& costs,
    const std::vector<Eigen::Vector3d>& best_traj);

  void publishReferencePath();
};
