#!/usr/bin/env python3
"""启动多点巡检节点（需要 Nav2 已经在运行）。

先启动导航：
    ros2 launch nav_bot_bringup bringup.launch.py
再开一个终端：
    ros2 launch nav_bot_patrol patrol.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('nav_bot_patrol')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg, 'config', 'patrol_waypoints.yaml'),
            description='航点参数文件'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='使用仿真时间'),
        Node(
            package='nav_bot_patrol',
            executable='patrol_node',
            name='patrol_node',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}]),
    ])
