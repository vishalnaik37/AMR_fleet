#!/bin/bash
# Stop every leftover SLAM / navigation process of this repository (pkill -f ros2 alone misses the nodes).
for pat in "ros2 launch" "robot_state_publisher" "joint_state_publisher" "static_transform_publisher" \
           "slam_toolbox" "lib/rviz2/rviz2" "agv_tag_nav/lib/agv_tag_nav" "my_bot_description"; do
  pkill -TERM -f "$pat" 2>/dev/null
done
echo "stopped"
