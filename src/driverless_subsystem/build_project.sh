#!/bin/bash

echo "Building Driverless Subsystem Project..."

# Activate virtual environment
source ~/driverless_venv/bin/activate

# Source ROS 2
source /opt/ros/jazzy/setup.bash

# Create workspace if it doesn't exist
if [ ! -d "~/driverless_ws/src/driverless_subsystem" ]; then
    mkdir -p ~/driverless_ws/src
    cp -r . ~/driverless_ws/src/driverless_subsystem/
fi

# Build the workspace
cd ~/driverless_ws
colcon build --packages-select driverless_subsystem

# Source the workspace
source install/setup.bash

echo "Build complete!"