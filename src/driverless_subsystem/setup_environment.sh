#!/bin/bash

echo "Setting up Driverless Subsystem Environment..."

# Update system
sudo apt update && sudo apt upgrade -y

# Install ROS 2 Jazzy
sudo apt install -y software-properties-common
sudo add-apt-repository universe -y
sudo apt update && sudo apt install -y curl gnupg lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-jazzy-desktop python3-rosdep python3-colcon-common-extensions python3-venv python3-pip
sudo rosdep init
rosdep update

# Install Gazebo Harmonic
sudo apt install -y gazebo-harmonic libgazebo-harmonic-dev

# Install system dependencies for Python packages
sudo apt install -y python3-opencv libopencv-dev python3-numpy

# Create and activate virtual environment
python3 -m venv ~/driverless_venv
source ~/driverless_venv/bin/activate

# Install Python dependencies in virtual environment
pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
pip install ultralytics opencv-python scipy matplotlib Pillow

# Create workspace
mkdir -p ~/driverless_ws/src
cd ~/driverless_ws

echo "Environment setup complete!"
echo "To activate the virtual environment, run: source ~/driverless_venv/bin/activate"