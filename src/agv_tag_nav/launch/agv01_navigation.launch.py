"""ONE command to navigate with agv_01: robot model (robot_state_publisher) + tag navigation stack + RViz.

ros2 launch agv_tag_nav agv01_navigation.launch.py
   layout:=ortho   orthogonal lanes (default)      layout:=grid   the older map with diagonal lanes (backup)
   tag_map:=<yaml> your own tag map (overrides layout)    rviz:=false   use_sim_time:=false
Start the robot's drivers first (cameras, lidar, wheel odometry + TF odom->base_footprint, motors on /cmd_vel),
and put the robot where one camera sees a tag.
Goal: in RViz pick "2D Goal Pose" / "Publish Point" and click a tag, or
      ros2 topic pub --once /agv/goal_node std_msgs/msg/Int32 "{data: 100}"      (-1 cancels)
Do not run together with agv01_mapping.launch.py (both publish map->odom).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    L = lambda k: LaunchConfiguration(k).perform(context)
    share = get_package_share_directory('agv_tag_nav')
    rsp_launch = os.path.join(get_package_share_directory('my_bot_description'), 'launch', 'rsp.launch.py')
    stack_launch = os.path.join(share, 'launch', 'agv_tag_nav.launch.py')
    tag_map = L('tag_map') or os.path.join(share, 'config', f'tag_map_warehouse_{L("layout")}.yaml')
    rsp = IncludeLaunchDescription(PythonLaunchDescriptionSource(rsp_launch),
                                   launch_arguments={'use_sim_time': L('use_sim_time')}.items())
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(stack_launch),
        launch_arguments={'rviz': L('rviz'), 'tag_map': tag_map, 'use_sim_time': L('use_sim_time'),
                          'footprint_length': '0.60', 'footprint_width': '0.515'}.items())
    return [rsp, stack]


def generate_launch_description():
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in
            {'layout': 'ortho', 'tag_map': '', 'rviz': 'true', 'use_sim_time': 'false'}.items()]
    return LaunchDescription([*args, OpaqueFunction(function=launch_setup)])
