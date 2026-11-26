#!/usr/bin/env python3
"""启动动态障碍物驱动节点（需要 Gazebo 已启动）。

单独运行：
    ros2 launch nav_bot_patrol dynamic_obstacle.launch.py
也可以由 nav_bot_bringup/bringup.launch.py 自动启动（use_dynamic_obstacle:=true）。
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
            default_value=os.path.join(pkg, 'config', 'dynamic_obstacle.yaml'),
            description='动态障碍物参数文件'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='使用仿真时间'),
        Node(
            package='nav_bot_patrol',
            executable='dynamic_obstacle',
            name='dynamic_obstacle_driver',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}]),
    ])
