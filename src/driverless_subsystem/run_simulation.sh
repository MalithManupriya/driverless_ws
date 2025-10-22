#!/bin/bash

echo "Starting Autonomous Navigation Simulation..."

# Activate virtual environment
source ~/driverless_venv/bin/activate

# Source ROS 2 and workspace
source /opt/ros/jazzy/setup.bash
source ~/driverless_ws/install/setup.bash

# Launch the complete system
ros2 launch driverless_subsystem autonomous_nav.launch.py

echo "Simulation started!"