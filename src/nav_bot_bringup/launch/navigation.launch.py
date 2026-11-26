#!/usr/bin/env python3
"""启动 Nav2 完整导航栈（AMCL 定位 + 全局/局部规划 + 行为树 + 恢复行为）。

为什么不用 nav2_bringup 官方 launch？
    官方 bringup 会把所有节点塞进一个 component_container（进程内组合），
    这样 ros2 node list 只能看到一个容器节点，不利于考核答辩时讲清
    “每个组件的职责”。本项目故意让每个 Nav2 服务器独立进程启动，节点图一目了然。

节点清单（也是答辩要能画出来的关系）：
    map_server  ──> /map ─┐
    amcl        ──> map->odom TF + /particlecloud
    planner_server      -> /plan（全局路径）
    controller_server   -> /cmd_vel_nav（局部控制量）
    velocity_smoother   -> /cmd_vel（限幅平滑后交给底盘）
    behavior_server     -> 恢复行为（spin/backup/wait...）
    bt_navigator        -> 调度上面所有服务器（动作：/navigate_to_pose）
    waypoint_follower   -> /follow_waypoints 动作
    smoother_server     -> 路径平滑服务
    lifecycle_manager_* -> 负责按顺序 configure/activate 上面这些 LifecycleNode

启动：
    ros2 launch nav_bot_bringup navigation.launch.py
（一般直接用它上一层的一键 bringup.launch.py，本文件负责“纯导航”部分）
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg_bringup = get_package_share_directory('nav_bot_bringup')
    pkg_bt = get_package_share_directory('nav2_bt_navigator')

    # ---------------- launch 参数 ----------------
    map_yaml_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('nav2_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    log_level = LaunchConfiguration('log_level')
    bt_xml = LaunchConfiguration('bt_xml')
    use_localization = LaunchConfiguration('use_localization')

    # 官方默认行为树（作为“未启用自定义行为树”时的取值）
    default_bt_xml = os.path.join(
        pkg_bt, 'behavior_trees', 'navigate_to_pose_w_replanning_and_recovery.xml')
    through_poses_bt_xml = os.path.join(
        pkg_bt, 'behavior_trees', 'navigate_through_poses_w_replanning_and_recovery.xml')

    # TF 话题统一使用相对名，方便以后加 namespace
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    # 把 use_sim_time / 地图路径替换进参数文件，生成一份临时 YAML
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            param_rewrites={
                'use_sim_time': use_sim_time,
                'yaml_filename': map_yaml_file,
            },
            convert_types=True),
        allow_substs=True)

    # bt_navigator 额外参数：指定行为树 XML 路径（默认官方，可切换成本项目自定义的）
    bt_params = {
        'default_nav_to_pose_bt_xml': bt_xml,
        'default_nav_through_poses_bt_xml': through_poses_bt_xml,
    }

    # ---------------- 定位部分 ----------------
    # use_localization:=false 时跳过 map_server + amcl，
    # 让 slam_toolbox 来发布 map->odom（mapping_nav 模式用）
    localization_nodes = GroupAction(
        condition=IfCondition(use_localization),
        actions=[
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings),
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                output='screen',
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                output='screen',
                arguments=['--ros-args', '--log-level', log_level],
                parameters=[{'use_sim_time': use_sim_time},
                            {'autostart': autostart},
                            {'node_names': ['map_server', 'amcl']}]),
        ])

    # ---------------- 规划/控制/行为部分 ----------------
    navigation_nodes = GroupAction(actions=[
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            # 控制器输出先给速度平滑器，所以重映射到 cmd_vel_nav
            remappings=remappings + [('cmd_vel', 'cmd_vel_nav')]),
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            output='screen',
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings + [('cmd_vel', 'cmd_vel_nav')]),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[configured_params, bt_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings),
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            output='screen',
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            # 输入来自 cmd_vel_nav，输出（cmd_vel_smoothed）改回 cmd_vel 给底盘
            remappings=remappings + [('cmd_vel', 'cmd_vel_nav'),
                                     ('cmd_vel_smoothed', 'cmd_vel')]),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            arguments=['--ros-args', '--log-level', log_level],
            parameters=[{'use_sim_time': use_sim_time},
                        {'autostart': autostart},
                        {'node_names': ['controller_server',
                                        'smoother_server',
                                        'planner_server',
                                        'behavior_server',
                                        'bt_navigator',
                                        'waypoint_follower',
                                        'velocity_smoother']}]),
    ])

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(pkg_bringup, 'maps', 'nav_demo_map.yaml'),
            description='先验地图 yaml 路径'),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=os.path.join(pkg_bringup, 'config', 'nav2_params.yaml'),
            description='Nav2 参数文件'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true', description='使用仿真时间'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='自动 configure/activate 所有导航节点'),
        DeclareLaunchArgument(
            'log_level', default_value='info', description='日志级别'),
        DeclareLaunchArgument(
            'bt_xml', default_value=default_bt_xml,
            description='navigate_to_pose 使用的行为树 XML（可换成自定义的）'),
        DeclareLaunchArgument(
            'use_localization', default_value='true',
            description='是否启动 map_server + amcl（mapping_nav 模式下设 false）'),
        localization_nodes,
        navigation_nodes,
    ])
