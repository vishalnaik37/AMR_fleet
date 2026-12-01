"""ONE command to map with agv_01: robot model (robot_state_publisher) + SLAM Toolbox + lidar safety stop + RViz.

ros2 launch agv_tag_nav agv01_mapping.launch.py
   rviz:=false   use_sim_time:=false
Start the robot's drivers first (lidar /scan, wheel odometry /odom + TF odom->base_footprint, motors on /cmd_vel).
Drive:  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_nav
Save the map:  src/agv_tag_nav/scripts/save_map.sh warehouse
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    L = LaunchConfiguration
    rsp_launch = os.path.join(get_package_share_directory('my_bot_description'), 'launch', 'rsp.launch.py')
    slam_launch = os.path.join(get_package_share_directory('agv_tag_nav'), 'launch', 'slam_mapping.launch.py')
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in {'rviz': 'true', 'use_sim_time': 'false'}.items()]
    rsp = IncludeLaunchDescription(PythonLaunchDescriptionSource(rsp_launch),
                                   launch_arguments={'use_sim_time': L('use_sim_time')}.items())
    slam = IncludeLaunchDescription(PythonLaunchDescriptionSource(slam_launch),
                                    launch_arguments={'rviz': L('rviz'), 'use_sim_time': L('use_sim_time')}.items())
    return LaunchDescription([*args, rsp, slam])
