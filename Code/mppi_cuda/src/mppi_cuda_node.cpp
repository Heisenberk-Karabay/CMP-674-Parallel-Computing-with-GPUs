#include <ros/ros.h>
#include "mppi_cuda/mppi_cuda.cuh"
#include <fstream>
#include <chrono>

void copyFile(const std::string& src, const std::string& dst)
{
  std::ifstream in(src, std::ios::binary);
  std::ofstream out(dst, std::ios::binary);
  if (!in.is_open()) { ROS_ERROR("Cannot open: %s", src.c_str()); return; }
  if (!out.is_open()) { ROS_ERROR("Cannot open: %s", dst.c_str()); return; }
  out << in.rdbuf();
  ROS_INFO("Copied to: %s", dst.c_str());
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "mppi_cuda");
  ros::NodeHandle nh("~");

  std::string metrics_file = "/home/dev/cuda_metrics.csv";
  nh.param<std::string>("metrics_file", metrics_file, metrics_file);

  MPPICudaController controller(nh);

  ROS_INFO("=============================");
  ROS_INFO("CUDA MPPI running 120 seconds (wall time)...");
  ROS_INFO("=============================");

  auto start = std::chrono::steady_clock::now();
  ros::Rate rate(10);
  int last_logged = 0;

  while (ros::ok())
  {
    ros::spinOnce();
    rate.sleep();

    double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start).count();

    if (elapsed >= 30  && last_logged < 30) { ROS_INFO("30 sec / 120 sec"); last_logged = 30; }
    if (elapsed >= 60  && last_logged < 60) { ROS_INFO("60 sec / 120 sec"); last_logged = 60; }
    if (elapsed >= 90  && last_logged < 90) { ROS_INFO("90 sec / 120 sec"); last_logged = 90; }
    if (elapsed >= 120.0) { ROS_INFO("120 seconds done!"); break; }
  }

  ROS_INFO("Saving CUDA metrics...");
  controller.saveMetrics();

  copyFile(metrics_file, "/home/dev/catkin_ws/cuda_metrics.csv");

  if (std::ifstream("/home/dev/Desktop").good())
    copyFile(metrics_file, "/home/dev/Desktop/cuda_metrics.csv");

  ROS_INFO("CUDA metrics saved to ~/flightmare_ws/cuda_metrics.csv");

  return 0;
}
