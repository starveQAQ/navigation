#!/usr/bin/env python3
"""启动 Gazebo Classic 仿真世界 + 生成 nav_bot 机器人。

这个 launch 只负责“把仿真环境和机器人立起来”：
  - gzserver：物理仿真 + 世界
  - gzclient：3D 界面（可用 gui:=false 关掉，省资源/无显示器时使用）
  - robot_state_publisher：把 URDF 里的固定关节发布成 /tf_static，轮子关节从 /joint_states 更新
  - spawn_entity：把 URDF 直接塞进 Gazebo（从 /robot_description 话题读，不需要中间文件）

导航相关（Nav2 / SLAM）在 nav_bot_bringup 包里启动，本文件不碰。

常用：
    ros2 launch nav_bot_gazebo gazebo.launch.py                # 带图形界面
    ros2 launch nav_bot_gazebo gazebo.launch.py gui:=false     # 无头模式（远程/WSL）
    ros2 launch nav_bot_gazebo gazebo.launch.py x:=1.0 y:=0.0  # 自定义出生点
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_gazebo = get_package_share_directory('nav_bot_gazebo')
    pkg_desc = get_package_share_directory('nav_bot_description')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    # ---------------- launch 参数 ----------------
    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    verbose = LaunchConfiguration('verbose')
    pause = LaunchConfiguration('pause')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')
    entity = LaunchConfiguration('entity')
    use_sim_time = LaunchConfiguration('use_sim_time')

    default_world = os.path.join(pkg_gazebo, 'worlds', 'nav_demo.world')
    xacro_file = os.path.join(pkg_desc, 'urdf', 'robot.urdf.xacro')

    # xacro 展开成 URDF 字符串（use_sim:=true -> 带上 Gazebo 插件与传感器）
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_sim:=true']),
        value_type=str)

    # ---------------- 1. Gazebo 服务端 ----------------
    # 注意（踩过的坑）：gazebo_ros 的 gzserver.launch.py 里也有一个叫 params_file 的
    # launch 参数。如果上层 bringup.launch.py 也声明了同名的 params_file，
    # 这个值会“泄漏”进 include，gzserver 会去加载 Nav2 的 yaml 然后崩溃（exit 255）：
    #     [ERROR] [gzserver-1]: process has died ...
    # 本项目的解决办法：把 Nav2 参数相关的 launch 参数统一命名为 nav2_params_file，
    # 从根上避开这个重名问题（详见 docs/09_Bug记录与排错.md 的 Bug #1）。
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')),
        launch_arguments={
            'world': world,
            'verbose': verbose,
            'pause': pause,
        }.items())

    # ---------------- 2. Gazebo 客户端（GUI） ----------------
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')),
        condition=IfCondition(gui))

    # ---------------- 3. 机器人状态发布 ----------------
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }])

    # ---------------- 4. 生成机器人 ----------------
    # 延迟 3 秒，等 gzserver 把 /spawn_entity 服务注册起来（spawn_entity.py 自己也会等，
    # 这里加一点余量，避免低配机器上偶发 "Service unavailable"）
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', entity,
            '-x', x, '-y', y, '-z', z, '-Y', yaw,
            '-timeout', '60.0',
        ],
        output='screen')

    spawn_after_delay = TimerAction(period=3.0, actions=[spawn_entity])

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value=default_world,
            description='Gazebo 世界文件路径'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='是否打开 gzclient 3D 界面（无显示器时设 false）'),
        DeclareLaunchArgument(
            'verbose', default_value='false',
            description='gzserver 是否输出详细日志'),
        DeclareLaunchArgument(
            'pause', default_value='false',
            description='是否以暂停状态启动仿真'),
        DeclareLaunchArgument(
            'x', default_value='0.0', description='机器人出生点 x（世界坐标，m）'),
        DeclareLaunchArgument(
            'y', default_value='-1.0', description='机器人出生点 y（世界坐标，m）'),
        DeclareLaunchArgument(
            'z', default_value='0.05', description='机器人出生点 z（略抬高防止穿地）'),
        DeclareLaunchArgument(
            'yaw', default_value='0.0', description='机器人出生朝向（弧度）'),
        DeclareLaunchArgument(
            'entity', default_value='nav_bot', description='Gazebo 中的模型名'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='使用 Gazebo 仿真时间（必须 true）'),
        gzserver,
        gzclient,
        robot_state_publisher,
        spawn_after_delay,
    ])
