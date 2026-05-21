# MPPI UAV Controller - CPU vs CUDA

Model Predictive Path Integral (MPPI) controller for the Hummingbird quadrotor
in Flightmare / Gazebo. Contains two implementations for benchmarking:

- `mppi_controller` — pure C++ CPU implementation
- `mppi_cuda`       — CUDA GPU-accelerated implementation (RTX 5070)

---

## Project Structure

```
mppi_project/
├── flightmare_docker/
│   ├── Dockerfile          # Ubuntu 20.04 + CUDA 11.4 + ROS Noetic image
│   └── run.sh              # Docker launch script
├── mppi_controller/        # CPU MPPI ROS package
│   ├── include/mppi_controller/
│   │   ├── metrics.hpp     # Timing + tracking error recorder (shared)
│   │   └── mppi_controller.hpp
│   ├── src/
│   │   ├── mppi_controller.cpp
│   │   └── mppi_node.cpp   # Runs 120 s, saves cpu_metrics.csv
│   ├── CMakeLists.txt
│   └── package.xml
└── mppi_cuda/              # CUDA MPPI ROS package
    ├── include/mppi_cuda/
    │   ├── metrics.hpp     # Copy of shared metrics recorder
    │   └── mppi_cuda.cuh   # Controller class header (no __global__ here)
    ├── src/
    │   ├── mppi_cuda.cu    # CUDA kernels + controller implementation
    │   └── mppi_cuda_node.cpp  # Runs 120 s, saves cuda_metrics.csv
    ├── CMakeLists.txt
    └── package.xml
```

---

## Prerequisites (host machine)

- Ubuntu 24.04
- NVIDIA driver 570+ (for RTX 50 series, use open kernel modules)
- Docker (official APT repo, not snap)
- nvidia-container-toolkit

---

## Build the Docker image

```bash
cd ~/flightmare_docker
docker build -t flightmare:noetic .
```

---

## Start the container

```bash
xhost +local:docker
mkdir -p ~/flightmare_ws/src ~/Desktop
bash ~/flightmare_docker/run.sh
```

---

## First-time workspace setup (inside container)

```bash
# Clone Flightmare and dependencies
cd ~/catkin_ws/src
git clone https://github.com/uzh-rpg/flightmare.git
vcs-import < flightmare/flightros/dependencies.yaml

# Fix SSH URLs to HTTPS
sed -i 's|git@github.com:|https://github.com/|g' \
  flightmare/flightros/dependencies.yaml

# Apply Ubuntu 20.04 patches
sed -i 's/CV_RGB2BGR/cv::COLOR_RGB2BGR/g' \
  flightmare/flightlib/src/bridges/unity_bridge.cpp

sed -i 's/except Exception, e:/except Exception as e:/g' \
  rotors_simulator/rotors_evaluation/src/rosbag_tools/analyze_bag.py

# Copy mppi packages into workspace
cp -r /path/to/mppi_controller ~/catkin_ws/src/
cp -r /path/to/mppi_cuda       ~/catkin_ws/src/

# Build everything
cd ~/catkin_ws
catkin build
source devel/setup.bash
```

---

## Running the experiments

### Step 1 — Terminal 1: Start Gazebo + Hummingbird

```bash
roslaunch rotors_gazebo mav_hovering_example.launch \
  mav_name:=hummingbird world_name:=basic
```

### Step 2 — Terminal 2: Climb the drone to 2m

```bash
rostopic pub /hummingbird/command/trajectory \
  trajectory_msgs/MultiDOFJointTrajectory \
  '{header: {frame_id: "world"}, points: [{transforms: [{translation: {x: 0.0, y: 0.0, z: 2.0}, rotation: {w: 1.0}}], velocities: [{}], accelerations: [{}], time_from_start: {secs: 0}}]}' \
  --rate 10
```

Wait until drone is at 2m, then Ctrl+C.

### Step 3 — CPU experiment (120 seconds)

```bash
rosrun mppi_controller mppi_node \
  _K:=1000 _T:=30 _lambda:=1.0 _sigma:=1.5 \
  _min_height:=0.5 \
  _metrics_file:=/home/dev/cpu_metrics.csv
```

### Step 4 — CUDA experiment (120 seconds)

Repeat steps 1 and 2, then:

```bash
rosrun mppi_cuda mppi_cuda_node \
  _K:=1000 _T:=30 _lambda:=1.0 _sigma:=1.5 \
  _min_height:=0.5 \
  _metrics_file:=/home/dev/cuda_metrics.csv
```

Results are saved to:
- `~/flightmare_ws/cpu_metrics.csv`
- `~/flightmare_ws/cuda_metrics.csv`
- `~/Desktop/cpu_metrics.csv`
- `~/Desktop/cuda_metrics.csv`

---

## RViz visualization

```bash
rviz
```

Add the following topics:

| Display Type | Topic |
|---|---|
| MarkerArray | `/mppi/sampled_trajectories` (CPU) or `/mppi_cuda/sampled_trajectories` |
| Path | `/mppi/best_trajectory` or `/mppi_cuda/best_trajectory` |
| Path | `/mppi/reference_path` |

Set **Fixed Frame** to `world`.

---

## Parameters

| Parameter | Default | Description |
|---|---|---|
| K | 1000 | Number of sampled trajectories |
| T | 30 | Horizon steps |
| dt | 0.05 | Timestep (s) |
| lambda | 1.0 | MPPI temperature |
| sigma | 1.5 | Noise standard deviation |
| max_acc | 3.0 | Max acceleration (m/s^2) |
| min_height | 0.5 | Minimum safe altitude (m) |
| w_goal | 10.0 | Waypoint distance cost weight |
| w_vel | 0.1 | Velocity cost weight |
| w_acc | 0.01 | Acceleration cost weight |
| w_height | 5000.0 | Height safety cost weight |
| w_terminal | 20.0 | Terminal cost weight |
| waypoint_threshold | 1.0 | Distance to switch waypoint (m) |
| metrics_file | /home/dev/xxx_metrics.csv | Output CSV path |

---

## Results (K=1000, T=30, 120 seconds)

| Metric | CPU | CUDA | Speedup |
|---|---|---|---|
| Rollout time | 0.150 ms | 0.044 ms | 3.44x |
| Loop time | 2.642 ms | 1.557 ms | 1.70x |
| Throughput | 6.7M sps | 23.6M sps | 3.52x |
| Max control Hz | 378 Hz | 642 Hz | 1.70x |
| Tracking RMSE | 1.474 m | 1.487 m | similar |

Hardware: RTX 5070 (12 GB), AMD Ryzen 7 9700X, CUDA 11.4, Ubuntu 20.04 (Docker)
