#!/usr/bin/env bash
set -euo pipefail
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo '请先按 ROS 官方说明安装 ROS 2 Humble（Ubuntu 22.04）。' >&2
  exit 1
fi
sudo apt-get update
sudo apt-get install -y --no-install-recommends \
  build-essential cmake git libgoogle-glog-dev python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml python3-usb libusb-1.0-0 \
  qtbase5-dev libqt5opengl5-dev libvtk9-qt-dev fonts-noto-cjk \
  ros-humble-pcl-ros ros-humble-tf2-eigen ros-humble-tf2-geometry-msgs \
  ros-humble-rosbag2 ros-humble-rosbag2-storage-mcap ros-humble-ament-cmake-auto \
  ros-humble-std-srvs ros-humble-visualization-msgs
