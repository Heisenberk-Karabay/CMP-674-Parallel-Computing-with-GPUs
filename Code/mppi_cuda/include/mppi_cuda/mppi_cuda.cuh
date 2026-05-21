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
#include <vector>
#include <memory>
#include <random>
#include <cmath>
#include "mppi_cuda/metrics.hpp"

class MPPICudaController
{
public:
  MPPICudaController(ros::NodeHandle& nh);
  ~MPPICudaController();
  void saveMetrics();

private:
  ros::Subscriber odom_sub_;
  ros::Publisher  cmd_pub_;
  ros::Publisher  marker_pub_;
  ros::Publisher  best_path_pub_;
  ros::Publisher  ref_path_pub_;
  ros::Timer      timer_;

  Eigen::Vector3f pos_;
  Eigen::Vector3f vel_;
  bool state_received_;

  std::vector<Eigen::Vector3f> track_;
  int    current_waypoint_idx_;
  double waypoint_threshold_;

  int   K_;
  int   T_;
  float dt_;
  float lambda_;
  float max_acc_;
  float sigma_;
  float w_goal_;
  float w_vel_;
  float w_acc_;
  float w_height_;
  float w_terminal_;
  float min_height_;

  // CPU buffers
  std::vector<float> h_U_;
  std::vector<float> h_eps_;
  std::vector<float> h_costs_;
  std::vector<float> h_weights_;
  std::vector<float> h_trajs_;

  // GPU buffers
  float* d_pos_;
  float* d_vel_;
  float* d_waypoint_;
  float* d_U_;
  float* d_eps_;
  float* d_costs_;
  float* d_weights_;
  float* d_trajs_;

  std::mt19937 rng_;
  std::normal_distribution<float> noise_dist_;

  std::unique_ptr<MetricsRecorder> metrics_;

  void allocateGPU();
  void freeGPU();
  void buildTrack();
  Eigen::Vector3f getCurrentWaypoint();
  void updateWaypoint();
  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
  void runMPPI(const ros::TimerEvent& event);
  void publishCommand(const Eigen::Vector3f& target_pos);
  void publishVisualization(const std::vector<double>& costs, int best_k);
  void publishReferencePath();
};
