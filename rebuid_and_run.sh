#!/bin/bash

rm -rf build/ install/ log/
colcon build
source install/setup.bash
ros2 launch bringup rviz_and_gazebo.launch.py