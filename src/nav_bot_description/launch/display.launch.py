#!/usr/bin/env python3
"""不启动 Gazebo，只用 RViz2 检查 URDF 模型是否“长得对”。

这是一个最常用的自检手段：先确认模型没错，再接仿真和导航，
可以把“模型问题”和“导航问题”彻底分开排查。

运行：
    ros2 launch nav_bot_description display.launch.py
    ros2 launch nav_bot_description display.launch.py use_sim:=true   # 带 Gazebo 插件标签
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('nav_bot_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')
    default_rviz = os.path.join(pkg_share, 'rviz', 'display.rviz')

    use_sim = LaunchConfiguration('use_sim')
    use_gui = LaunchConfiguration('use_joint_state_gui')
    rviz_config = LaunchConfiguration('rviz_config')

    # xacro 展开成 URDF 字符串，作为 robot_description 参数
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_sim:=', use_sim]),
        value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}])

    # 手动拖动关节的滑条（只看模型时很有用）
    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        condition=IfCondition(use_gui),
        output='screen')

    # 不装 GUI 时用普通版本兜底（比如远程 SSH 场景）
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        condition=UnlessCondition(use_gui),
        output='screen')

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim', default_value='false',
            description='是否展开 Gazebo 插件标签（只看模型保持 false）'),
        DeclareLaunchArgument(
            'use_joint_state_gui', default_value='true',
            description='是否用 joint_state_publisher_gui 手动拖关节'),
        DeclareLaunchArgument(
            'rviz_config', default_value=default_rviz,
            description='RViz2 配置文件路径'),
        robot_state_publisher,
        joint_state_publisher_gui,
        joint_state_publisher,
        rviz2,
    ])
