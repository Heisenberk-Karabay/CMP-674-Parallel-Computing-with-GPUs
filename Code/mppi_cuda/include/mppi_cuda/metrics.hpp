#pragma once

#include <ros/ros.h>
#include <chrono>
#include <vector>
#include <numeric>
#include <cmath>
#include <fstream>
#include <string>
#include <iomanip>

class MetricsRecorder
{
public:
  MetricsRecorder(const std::string& filename)
    : filename_(filename),
      sample_count_(0),
      rollout_time_ms_(0.0)
  {
    file_.open(filename_);
    if (!file_.is_open())
    {
      ROS_ERROR("Cannot open metrics file: %s", filename_.c_str());
      return;
    }
    file_ << "timestamp,rollout_time_ms,total_loop_time_ms,K,samples_per_sec,tracking_error_m,waypoint_idx\n";
    file_.flush();
    ROS_INFO("Metrics file opened: %s", filename_.c_str());
  }

  ~MetricsRecorder()
  {
    if (file_.is_open()) file_.close();
  }

  void startRollout()
  {
    rollout_start_ = std::chrono::high_resolution_clock::now();
  }

  void endRollout()
  {
    auto rollout_end = std::chrono::high_resolution_clock::now();
    rollout_time_ms_ = std::chrono::duration<double, std::milli>(
      rollout_end - rollout_start_).count();
    rollout_times_.push_back(rollout_time_ms_);
  }

  void startLoop()
  {
    loop_start_ = std::chrono::high_resolution_clock::now();
  }

  void endLoop(int K, double tracking_error, int waypoint_idx)
  {
    auto loop_end = std::chrono::high_resolution_clock::now();
    double loop_time_ms = std::chrono::duration<double, std::milli>(
      loop_end - loop_start_).count();

    double samples_per_sec = 0.0;
    if (rollout_time_ms_ > 0.0)
      samples_per_sec = (K / rollout_time_ms_) * 1000.0;

    loop_times_.push_back(loop_time_ms);
    tracking_errors_.push_back(tracking_error);

    if (file_.is_open())
    {
      file_ << std::fixed << std::setprecision(4)
            << ros::Time::now().toSec() << ","
            << rollout_time_ms_ << ","
            << loop_time_ms << ","
            << K << ","
            << samples_per_sec << ","
            << tracking_error << ","
            << waypoint_idx << "\n";
      file_.flush();
    }

    sample_count_++;

    if (sample_count_ % 50 == 0)
    {
      ROS_INFO("[Metrics %d] rollout=%.2fms loop=%.2fms sps=%.0f err=%.3fm",
               sample_count_, rollout_time_ms_, loop_time_ms,
               samples_per_sec, tracking_error);
    }
  }

  void printSummary()
  {
    if (rollout_times_.empty())
    {
      ROS_WARN("No metrics recorded.");
      return;
    }

    auto mean = [](const std::vector<double>& v) -> double {
      return std::accumulate(v.begin(), v.end(), 0.0) / v.size();
    };
    auto stddev = [&mean](const std::vector<double>& v) -> double {
      double m = mean(v);
      double sq = 0.0;
      for (double x : v) sq += (x - m) * (x - m);
      return std::sqrt(sq / v.size());
    };
    auto rmse = [](const std::vector<double>& v) -> double {
      double sq = 0.0;
      for (double x : v) sq += x * x;
      return std::sqrt(sq / v.size());
    };

    double mean_rollout = mean(rollout_times_);
    double total_rollout = std::accumulate(rollout_times_.begin(), rollout_times_.end(), 0.0);
    double avg_sps = (total_rollout > 0.0) ? (1000.0 * sample_count_ / total_rollout) : 0.0;

    ROS_INFO("========== MPPI METRICS SUMMARY ==========");
    ROS_INFO("Total iterations : %d", sample_count_);
    ROS_INFO("Rollout time     : %.4f +/- %.4f ms", mean_rollout, stddev(rollout_times_));
    ROS_INFO("Loop time        : %.4f +/- %.4f ms", mean(loop_times_), stddev(loop_times_));
    ROS_INFO("Tracking RMSE    : %.4f m", rmse(tracking_errors_));
    ROS_INFO("Avg samples/sec  : %.0f", avg_sps);
    ROS_INFO("==========================================");
  }

  double getLastRolloutTime() const { return rollout_time_ms_; }
  int getSampleCount() const { return sample_count_; }

private:
  std::string filename_;
  std::ofstream file_;
  int sample_count_;
  double rollout_time_ms_;
  std::chrono::high_resolution_clock::time_point rollout_start_, loop_start_;
  std::vector<double> rollout_times_;
  std::vector<double> loop_times_;
  std::vector<double> tracking_errors_;
};
