"""View the agv_01 robot model in RViz (no robot or drivers needed).

ros2 launch amr_description display.launch.py            # model + TF frames
ros2 launch amr_description display.launch.py gui:=true  # + slider window to turn the two drive wheels
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('amr_description')
    L = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false', description='joint_state_publisher_gui sliders for the wheels'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(share, 'rviz', 'view_robot.rviz')),
        # robot_state_publisher; plain joint_state_publisher (zero wheel angles) unless the GUI is wanted
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'rsp.launch.py')),
                                 launch_arguments={'joint_state_publisher': 'false'}.items()),
        Node(package='joint_state_publisher', executable='joint_state_publisher', name='joint_state_publisher',
             condition=UnlessCondition(L('gui'))),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui', name='joint_state_publisher_gui',
             condition=IfCondition(L('gui'))),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log', arguments=['-d', L('rviz_config')]),
    ])
