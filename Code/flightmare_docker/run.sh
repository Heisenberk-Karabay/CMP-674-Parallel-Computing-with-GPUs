#!/usr/bin/env bash
# ──────────────────────────────────────────────────────────────────────────────
# run.sh  --  Launch the Flightmare / MPPI development container
#
# Usage:
#   bash run.sh
#
# Mounts:
#   ~/flightmare_ws  ->  /home/dev/catkin_ws   (your ROS workspace)
#   ~/Desktop        ->  /home/dev/Desktop      (CSV results land here)
# ──────────────────────────────────────────────────────────────────────────────

docker run -it --rm \
  --name flightmare \
  --gpus all \
  --runtime=nvidia \
  --net=host \
  --env DISPLAY=$DISPLAY \
  --env QT_X11_NO_MITSHM=1 \
  --env NVIDIA_DRIVER_CAPABILITIES=all \
  --env NVIDIA_VISIBLE_DEVICES=all \
  --volume /tmp/.X11-unix:/tmp/.X11-unix:rw \
  --volume $HOME/flightmare_ws:/home/dev/catkin_ws \
  --volume $HOME/Desktop:/home/dev/Desktop \
  flightmare:noetic
