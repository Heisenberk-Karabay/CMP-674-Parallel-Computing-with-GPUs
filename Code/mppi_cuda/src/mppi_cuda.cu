#include "mppi_cuda/mppi_cuda.cuh"
#include <cuda_runtime.h>
#include <algorithm>
#include <numeric>

// ── Helper macro ────────────────────────────────────────────────────────────
#define CUDA_CHECK(call) \
  do { \
    cudaError_t err = call; \
    if (err != cudaSuccess) { \
      ROS_ERROR("CUDA error %s:%d: %s", __FILE__, __LINE__, cudaGetErrorString(err)); \
    } \
  } while(0)

// ── CUDA Kernels ─────────────────────────────────────────────────────────────

// Rollout kernel: one thread per trajectory
// Each thread rolls out a full T-step trajectory with its own noise eps[k]
__global__ void rolloutKernel(
  const float* pos,        // [3] current drone position
  const float* vel,        // [3] current drone velocity
  const float* U,          // [T*3] nominal control sequence
  const float* eps,        // [K*T*3] noise samples
  const float* waypoint,   // [3] current waypoint target
  float* costs,            // [K] output: total cost per trajectory
  float* trajectories,     // [K*T*3] output: position trace per trajectory
  int K, int T,
  float dt, float max_acc,
  float w_goal, float w_vel, float w_acc,
  float w_height, float w_terminal,
  float min_height)
{
  int k = blockIdx.x * blockDim.x + threadIdx.x;
  if (k >= K) return;

  float px = pos[0], py = pos[1], pz = pos[2];
  float vx = vel[0], vy = vel[1], vz = vel[2];
  float total_cost = 0.0f;

  for (int t = 0; t < T; ++t)
  {
    // Noisy control = nominal + noise
    float ax = U[t*3+0] + eps[k*T*3 + t*3+0];
    float ay = U[t*3+1] + eps[k*T*3 + t*3+1];
    float az = U[t*3+2] + eps[k*T*3 + t*3+2];

    // Clamp to max acceleration
    ax = fmaxf(-max_acc, fminf(max_acc, ax));
    ay = fmaxf(-max_acc, fminf(max_acc, ay));
    az = fmaxf(-max_acc, fminf(max_acc, az));

    // Stage cost
    float dx = px - waypoint[0];
    float dy = py - waypoint[1];
    float dz = pz - waypoint[2];
    float goal_cost   = w_goal * (dx*dx + dy*dy + dz*dz);
    float vel_cost    = w_vel  * (vx*vx + vy*vy + vz*vz);
    float acc_cost    = w_acc  * (ax*ax + ay*ay + az*az);
    float height_cost = 0.0f;
    if (pz < min_height)
    {
      float diff = min_height - pz;
      height_cost = w_height * diff * diff;
    }
    total_cost += goal_cost + vel_cost + acc_cost + height_cost;

    // Double integrator dynamics
    float npx = px + vx*dt + 0.5f*ax*dt*dt;
    float npy = py + vy*dt + 0.5f*ay*dt*dt;
    float npz = pz + vz*dt + 0.5f*az*dt*dt;
    vx = vx + ax*dt;
    vy = vy + ay*dt;
    vz = vz + az*dt;
    px = npx; py = npy; pz = npz;

    // Store trajectory position
    trajectories[k*T*3 + t*3+0] = px;
    trajectories[k*T*3 + t*3+1] = py;
    trajectories[k*T*3 + t*3+2] = pz;
  }

  // Terminal cost
  float dx = px - waypoint[0];
  float dy = py - waypoint[1];
  float dz = pz - waypoint[2];
  total_cost += w_terminal * (dx*dx + dy*dy + dz*dz);

  costs[k] = total_cost;
}

// Weight kernel: compute exp(-(cost - beta) / lambda) per trajectory
__global__ void computeWeightsKernel(
  const float* costs,
  float* weights,
  float beta,
  float lambda,
  int K)
{
  int k = blockIdx.x * blockDim.x + threadIdx.x;
  if (k >= K) return;
  weights[k] = expf(-(costs[k] - beta) / lambda);
}

// Control update kernel: weighted sum of noise over all trajectories
__global__ void updateControlKernel(
  float* U,
  const float* eps,
  const float* weights,
  int K, int T)
{
  int t = blockIdx.x * blockDim.x + threadIdx.x;
  if (t >= T) return;

  float we0 = 0.0f, we1 = 0.0f, we2 = 0.0f;
  for (int k = 0; k < K; ++k)
  {
    float w = weights[k];
    we0 += w * eps[k*T*3 + t*3+0];
    we1 += w * eps[k*T*3 + t*3+1];
    we2 += w * eps[k*T*3 + t*3+2];
  }
  U[t*3+0] += we0;
  U[t*3+1] += we1;
  U[t*3+2] += we2;
}

// ── Controller Implementation ─────────────────────────────────────────────────

MPPICudaController::MPPICudaController(ros::NodeHandle& nh)
  : state_received_(false),
    current_waypoint_idx_(0),
    d_pos_(nullptr), d_vel_(nullptr),
    d_waypoint_(nullptr), d_U_(nullptr),
    d_eps_(nullptr), d_costs_(nullptr),
    d_weights_(nullptr), d_trajs_(nullptr),
    rng_(std::random_device{}()),
    noise_dist_(0.0f, 1.0f)
{
  int K, T;
  double dt, lambda, max_acc, sigma;
  double w_goal, w_vel, w_acc, w_height, w_terminal, min_height, wt;

  nh.param("K",       K,       1000);
  nh.param("T",       T,       30);
  nh.param("dt",      dt,      0.05);
  nh.param("lambda",  lambda,  1.0);
  nh.param("max_acc", max_acc, 3.0);
  nh.param("sigma",   sigma,   1.5);
  nh.param("w_goal",     w_goal,     10.0);
  nh.param("w_vel",      w_vel,      0.1);
  nh.param("w_acc",      w_acc,      0.01);
  nh.param("w_height",   w_height,   5000.0);
  nh.param("w_terminal", w_terminal, 20.0);
  nh.param("min_height", min_height, 0.5);
  nh.param("waypoint_threshold", wt, 1.0);

  K_          = K;
  T_          = T;
  dt_         = (float)dt;
  lambda_     = (float)lambda;
  max_acc_    = (float)max_acc;
  sigma_      = (float)sigma;
  w_goal_     = (float)w_goal;
  w_vel_      = (float)w_vel;
  w_acc_      = (float)w_acc;
  w_height_   = (float)w_height;
  w_terminal_ = (float)w_terminal;
  min_height_ = (float)min_height;
  waypoint_threshold_ = wt;

  h_U_.assign(T_ * 3, 0.0f);
  h_eps_.resize(K_ * T_ * 3);
  h_costs_.resize(K_);
  h_weights_.resize(K_);
  h_trajs_.resize(K_ * T_ * 3);

  allocateGPU();
  buildTrack();

  std::string metrics_file;
  nh.param<std::string>("metrics_file", metrics_file, "/home/dev/cuda_metrics.csv");
  metrics_ = std::make_unique<MetricsRecorder>(metrics_file);

  odom_sub_ = nh.subscribe("/hummingbird/ground_truth/odometry", 1,
                            &MPPICudaController::odomCallback, this);

  cmd_pub_ = nh.advertise<trajectory_msgs::MultiDOFJointTrajectory>(
    "/hummingbird/command/trajectory", 1);

  marker_pub_ = nh.advertise<visualization_msgs::MarkerArray>(
    "/mppi_cuda/sampled_trajectories", 1);

  best_path_pub_ = nh.advertise<nav_msgs::Path>(
    "/mppi_cuda/best_trajectory", 1);

  ref_path_pub_ = nh.advertise<nav_msgs::Path>(
    "/mppi_cuda/reference_path", 1);

  timer_ = nh.createTimer(ros::Duration(dt_),
                           &MPPICudaController::runMPPI, this);

  ROS_INFO("MPPI CUDA Controller ready");
  ROS_INFO("K=%d T=%d dt=%.2f lambda=%.2f sigma=%.2f", K_, T_, dt_, lambda_, sigma_);

  cudaDeviceProp prop;
  cudaGetDeviceProperties(&prop, 0);
  ROS_INFO("GPU: %s | SM count: %d | VRAM: %.0f MB",
           prop.name, prop.multiProcessorCount,
           prop.totalGlobalMem / 1024.0 / 1024.0);
  ROS_INFO("metrics -> %s", metrics_file.c_str());
}

MPPICudaController::~MPPICudaController()
{
  freeGPU();
}

void MPPICudaController::allocateGPU()
{
  CUDA_CHECK(cudaMalloc(&d_pos_,      3 * sizeof(float)));
  CUDA_CHECK(cudaMalloc(&d_vel_,      3 * sizeof(float)));
  CUDA_CHECK(cudaMalloc(&d_waypoint_, 3 * sizeof(float)));
  CUDA_CHECK(cudaMalloc(&d_U_,        T_ * 3 * sizeof(float)));
  CUDA_CHECK(cudaMalloc(&d_eps_,      K_ * T_ * 3 * sizeof(float)));
  CUDA_CHECK(cudaMalloc(&d_costs_,    K_ * sizeof(float)));
  CUDA_CHECK(cudaMalloc(&d_weights_,  K_ * sizeof(float)));
  CUDA_CHECK(cudaMalloc(&d_trajs_,    K_ * T_ * 3 * sizeof(float)));

  float total_mb = (3+3+3 + T_*3 + K_*T_*3*2 + K_*2) * sizeof(float) / 1024.0f / 1024.0f;
  ROS_INFO("GPU memory allocated: %.2f MB", total_mb);
}

void MPPICudaController::freeGPU()
{
  cudaFree(d_pos_);
  cudaFree(d_vel_);
  cudaFree(d_waypoint_);
  cudaFree(d_U_);
  cudaFree(d_eps_);
  cudaFree(d_costs_);
  cudaFree(d_weights_);
  cudaFree(d_trajs_);
}

void MPPICudaController::buildTrack()
{
  int num_points = 20;
  float radius = 3.0f;
  float height = 2.0f;

  for (int i = 0; i < num_points; ++i)
  {
    float angle = 2.0f * M_PI * i / num_points;
    track_.push_back(Eigen::Vector3f(
      radius * std::cos(angle),
      radius * std::sin(angle),
      height));
  }
  ROS_INFO("Track: %zu waypoints radius=%.1f height=%.1f", track_.size(), radius, height);
}

Eigen::Vector3f MPPICudaController::getCurrentWaypoint()
{
  return track_[current_waypoint_idx_];
}

void MPPICudaController::updateWaypoint()
{
  Eigen::Vector3f wp = getCurrentWaypoint();
  if ((pos_ - wp).norm() < (float)waypoint_threshold_)
  {
    current_waypoint_idx_ = (current_waypoint_idx_ + 1) % track_.size();
    ROS_INFO("Next waypoint: %d/%zu", current_waypoint_idx_, track_.size());
  }
}

void MPPICudaController::odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
{
  pos_ << (float)msg->pose.pose.position.x,
          (float)msg->pose.pose.position.y,
          (float)msg->pose.pose.position.z;
  vel_ << (float)msg->twist.twist.linear.x,
          (float)msg->twist.twist.linear.y,
          (float)msg->twist.twist.linear.z;

  if (!state_received_)
    ROS_INFO("First state: [%.2f, %.2f, %.2f]", pos_.x(), pos_.y(), pos_.z());

  state_received_ = true;
}

void MPPICudaController::saveMetrics()
{
  if (metrics_) metrics_->printSummary();
}

void MPPICudaController::runMPPI(const ros::TimerEvent&)
{
  if (!state_received_) return;

  metrics_->startLoop();

  if (pos_.z() < min_height_)
  {
    ROS_WARN_THROTTLE(0.5, "Below min height %.2f - climbing!", min_height_);
    Eigen::Vector3f safe = pos_;
    safe.z() = min_height_ + 0.5f;
    publishCommand(safe);
    return;
  }

  updateWaypoint();
  Eigen::Vector3f waypoint = getCurrentWaypoint();

  // Generate noise on CPU
  for (int i = 0; i < K_ * T_ * 3; ++i)
    h_eps_[i] = noise_dist_(rng_) * sigma_;

  // Upload state to GPU
  float h_pos[3] = {pos_.x(), pos_.y(), pos_.z()};
  float h_vel[3] = {vel_.x(), vel_.y(), vel_.z()};
  float h_wp[3]  = {waypoint.x(), waypoint.y(), waypoint.z()};

  CUDA_CHECK(cudaMemcpy(d_pos_,      h_pos,         3*sizeof(float),        cudaMemcpyHostToDevice));
  CUDA_CHECK(cudaMemcpy(d_vel_,      h_vel,         3*sizeof(float),        cudaMemcpyHostToDevice));
  CUDA_CHECK(cudaMemcpy(d_waypoint_, h_wp,          3*sizeof(float),        cudaMemcpyHostToDevice));
  CUDA_CHECK(cudaMemcpy(d_U_,        h_U_.data(),   T_*3*sizeof(float),     cudaMemcpyHostToDevice));
  CUDA_CHECK(cudaMemcpy(d_eps_,      h_eps_.data(), K_*T_*3*sizeof(float),  cudaMemcpyHostToDevice));

  // ── ROLLOUT ──────────────────────────────────────────────────────────────
  metrics_->startRollout();

  int threads = 256;
  int blocks  = (K_ + threads - 1) / threads;
  rolloutKernel<<<blocks, threads>>>(
    d_pos_, d_vel_, d_U_, d_eps_, d_waypoint_,
    d_costs_, d_trajs_,
    K_, T_, dt_, max_acc_,
    w_goal_, w_vel_, w_acc_, w_height_, w_terminal_,
    min_height_);
  CUDA_CHECK(cudaDeviceSynchronize());

  metrics_->endRollout();
  // ─────────────────────────────────────────────────────────────────────────

  // Download costs
  CUDA_CHECK(cudaMemcpy(h_costs_.data(), d_costs_, K_*sizeof(float), cudaMemcpyDeviceToHost));

  float beta = *std::min_element(h_costs_.begin(), h_costs_.end());

  // Compute weights on GPU
  computeWeightsKernel<<<blocks, threads>>>(d_costs_, d_weights_, beta, lambda_, K_);
  CUDA_CHECK(cudaDeviceSynchronize());

  // Normalize on CPU
  CUDA_CHECK(cudaMemcpy(h_weights_.data(), d_weights_, K_*sizeof(float), cudaMemcpyDeviceToHost));
  float wsum = std::accumulate(h_weights_.begin(), h_weights_.end(), 0.0f);
  for (float& w : h_weights_) w /= wsum;
  CUDA_CHECK(cudaMemcpy(d_weights_, h_weights_.data(), K_*sizeof(float), cudaMemcpyHostToDevice));

  // Update control on GPU
  int t_threads = 32;
  int t_blocks  = (T_ + t_threads - 1) / t_threads;
  updateControlKernel<<<t_blocks, t_threads>>>(d_U_, d_eps_, d_weights_, K_, T_);
  CUDA_CHECK(cudaDeviceSynchronize());

  // Download updated control
  CUDA_CHECK(cudaMemcpy(h_U_.data(), d_U_, T_*3*sizeof(float), cudaMemcpyDeviceToHost));

  // Clamp control
  for (int t = 0; t < T_; ++t)
    for (int i = 0; i < 3; ++i)
      h_U_[t*3+i] = std::max(-max_acc_, std::min(max_acc_, h_U_[t*3+i]));

  int best_k = std::min_element(h_costs_.begin(), h_costs_.end()) - h_costs_.begin();

  Eigen::Vector3f acc(h_U_[0], h_U_[1], h_U_[2]);
  for (int t = 0; t < T_ - 1; ++t)
    for (int i = 0; i < 3; ++i)
      h_U_[t*3+i] = h_U_[(t+1)*3+i];
  h_U_[(T_-1)*3+0] = 0.0f;
  h_U_[(T_-1)*3+1] = 0.0f;
  h_U_[(T_-1)*3+2] = 0.0f;

  Eigen::Vector3f dir = (waypoint - pos_).normalized();
  float step = std::min((waypoint - pos_).norm(), 0.3f);
  Eigen::Vector3f blend = (0.7f * dir + 0.3f * acc.normalized()).normalized();
  Eigen::Vector3f target = pos_ + blend * step;
  target.z() = std::max(target.z(), min_height_);

  publishCommand(target);

  CUDA_CHECK(cudaMemcpy(h_trajs_.data(), d_trajs_, K_*T_*3*sizeof(float), cudaMemcpyDeviceToHost));

  std::vector<double> costs_d(h_costs_.begin(), h_costs_.end());
  publishVisualization(costs_d, best_k);
  publishReferencePath();

  double err = (pos_ - waypoint).norm();
  metrics_->endLoop(K_, err, current_waypoint_idx_);

  ROS_INFO_THROTTLE(1.0,
    "WP[%d/%zu] pos=[%.1f,%.1f,%.1f] dist=%.2f rollout=%.3fms iter=%d",
    current_waypoint_idx_, track_.size(),
    pos_.x(), pos_.y(), pos_.z(),
    err, metrics_->getLastRolloutTime(), metrics_->getSampleCount());
}

void MPPICudaController::publishCommand(const Eigen::Vector3f& target_pos)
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

void MPPICudaController::publishVisualization(const std::vector<double>& costs, int best_k)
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
    m.ns = "cuda_sampled"; m.id = k;
    m.type = visualization_msgs::Marker::LINE_STRIP;
    m.action = visualization_msgs::Marker::ADD;
    m.scale.x = 0.02;
    double t = (costs[k] - cmin) / crng;
    m.color.r = t; m.color.g = 1.0 - t; m.color.b = 0.0; m.color.a = 0.3;

    geometry_msgs::Point s;
    s.x = pos_.x(); s.y = pos_.y(); s.z = pos_.z();
    m.points.push_back(s);

    for (int step = 0; step < T_; ++step)
    {
      geometry_msgs::Point p;
      p.x = h_trajs_[k*T_*3 + step*3+0];
      p.y = h_trajs_[k*T_*3 + step*3+1];
      p.z = h_trajs_[k*T_*3 + step*3+2];
      m.points.push_back(p);
    }
    m.lifetime = ros::Duration(dt_ * 2);
    arr.markers.push_back(m);
  }

  visualization_msgs::Marker bm;
  bm.header.frame_id = "world";
  bm.header.stamp = ros::Time::now();
  bm.ns = "cuda_best"; bm.id = 0;
  bm.type = visualization_msgs::Marker::LINE_STRIP;
  bm.action = visualization_msgs::Marker::ADD;
  bm.scale.x = 0.08;
  bm.color.r = 1.0; bm.color.g = 0.5; bm.color.b = 0.0; bm.color.a = 1.0;

  geometry_msgs::Point s;
  s.x = pos_.x(); s.y = pos_.y(); s.z = pos_.z();
  bm.points.push_back(s);
  for (int step = 0; step < T_; ++step)
  {
    geometry_msgs::Point p;
    p.x = h_trajs_[best_k*T_*3 + step*3+0];
    p.y = h_trajs_[best_k*T_*3 + step*3+1];
    p.z = h_trajs_[best_k*T_*3 + step*3+2];
    bm.points.push_back(p);
  }
  bm.lifetime = ros::Duration(dt_ * 2);
  arr.markers.push_back(bm);
  marker_pub_.publish(arr);

  nav_msgs::Path path;
  path.header.frame_id = "world";
  path.header.stamp = ros::Time::now();
  for (int step = 0; step < T_; ++step)
  {
    geometry_msgs::PoseStamped ps;
    ps.header.frame_id = "world";
    ps.pose.position.x = h_trajs_[best_k*T_*3 + step*3+0];
    ps.pose.position.y = h_trajs_[best_k*T_*3 + step*3+1];
    ps.pose.position.z = h_trajs_[best_k*T_*3 + step*3+2];
    ps.pose.orientation.w = 1.0;
    path.poses.push_back(ps);
  }
  best_path_pub_.publish(path);
}

void MPPICudaController::publishReferencePath()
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
