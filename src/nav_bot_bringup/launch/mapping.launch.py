#!/usr/bin/env python3
"""启动 slam_toolbox 做 2D 激光建图（mapping 模式）。

数据流：
    Gazebo -> /scan + /odom(TF odom->base_footprint)
           -> slam_toolbox（扫描匹配 + 位姿图优化）
           -> 发布 map->odom TF 和 /map（OccupancyGrid）
建图完成后保存地图：
    ros2 run nav2_map_server map_saver_cli -f ~/nav_ws/src/nav_bot_bringup/maps/my_map
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_bringup = get_package_share_directory('nav_bot_bringup')
    pkg_slam = get_package_share_directory('slam_toolbox')

    slam_params_file = LaunchConfiguration('slam_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # 直接用 slam_toolbox 官方 launch：它会自己处理生命周期（autostart）
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_slam, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': slam_params_file,
            'use_sim_time': use_sim_time,
        }.items())

    return LaunchDescription([
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(
                pkg_bringup, 'config', 'slam_toolbox_params.yaml'),
            description='slam_toolbox 参数文件'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true', description='使用仿真时间'),
        slam_launch,
    ])
