#!/usr/bin/env python3
"""一键启动整个导航作业（考核要求的“一键启动脚本”）。

一条命令拉起：
    Gazebo 世界 + nav_bot 机器人 + (SLAM 建图 | AMCL 定位 + Nav2 导航) + RViz

三种模式：
    # 1) 导航模式（默认）：加载先验地图，AMCL 定位，直接在 RViz 里点目标点
    ros2 launch nav_bot_bringup bringup.launch.py

    # 2) 建图模式：只启动 slam_toolbox，键盘遥控建图（考核标准流程）
    ros2 launch nav_bot_bringup bringup.launch.py mode:=mapping

    # 3) 建图+导航模式（进阶）：slam_toolbox 建图 + Nav2 边建边导航，
    #    可以配合 patrol:=true 让小车自动巡场，一圈下来地图就建好了
    ros2 launch nav_bot_bringup bringup.launch.py mode:=mapping_nav patrol:=true

常用开关：
    gui:=false                  无 3D 界面（省资源 / 无显示器）
    use_rviz:=false             不启动 RViz
    use_dynamic_obstacle:=false 关掉动态障碍物
    patrol:=true                自动开始多点巡检（进阶演示）
    use_custom_bt:=false        用回 Nav2 官方默认行为树
    x:=0.0 y:=-1.0 yaw:=0.0     自定义出生点（需与 amcl 的 initial_pose 一致）

为什么导航/建图部分要延迟几秒启动？
    Gazebo 起来、机器人 spawn 完、/clock 和 TF 链建立需要几秒。
    立刻启动 Nav2 的话，AMCL/代价地图可能在 TF 还不存在时激活，出现
    “要等很久才开始工作”甚至激活失败。mapping_nav 模式还额外要等
    slam_toolbox 先发布第一张 /map（全局代价地图的静态层要订阅它）。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('nav_bot_bringup')
    pkg_gazebo = get_package_share_directory('nav_bot_gazebo')
    pkg_patrol = get_package_share_directory('nav_bot_patrol')
    pkg_bt = get_package_share_directory('nav2_bt_navigator')

    # ---------------- launch 参数 ----------------
    mode = LaunchConfiguration('mode')
    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')
    map_yaml_file = LaunchConfiguration('map')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    slam_params_file = LaunchConfiguration('slam_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    use_dynamic_obstacle = LaunchConfiguration('use_dynamic_obstacle')
    patrol = LaunchConfiguration('patrol')
    use_custom_bt = LaunchConfiguration('use_custom_bt')
    autostart = LaunchConfiguration('autostart')

    # ---------------- 条件表达式 ----------------
    is_navigation = PythonExpression(["'", mode, "' == 'navigation'"])
    is_mapping = PythonExpression(["'", mode, "' == 'mapping'"])
    is_mapping_nav = PythonExpression(["'", mode, "' == 'mapping_nav'"])
    uses_slam = PythonExpression(
        ["'", mode, "' in ('mapping', 'mapping_nav')"])
    is_nav_like = PythonExpression(
        ["'", mode, "' in ('navigation', 'mapping_nav')"])

    # ---------------- 行为树路径 ----------------
    custom_bt_xml = os.path.join(
        pkg_bringup, 'behavior_trees', 'navigate_to_pose_custom.xml')
    default_bt_xml = os.path.join(
        pkg_bt, 'behavior_trees', 'navigate_to_pose_w_replanning_and_recovery.xml')
    selected_bt_xml = PythonExpression([
        "'", custom_bt_xml, "' if '", use_custom_bt,
        "' == 'true' else '", default_bt_xml, "'"])

    # ---------------- 1. 仿真环境 + 机器人 ----------------
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': world,
            'gui': gui,
            'x': x, 'y': y, 'yaw': yaw,
            'use_sim_time': use_sim_time,
        }.items())

    # ---------------- 2. SLAM 建图（mapping / mapping_nav） ----------------
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'mapping.launch.py')),
        launch_arguments={
            'slam_params_file': slam_params_file,
            'use_sim_time': use_sim_time,
        }.items())

    # ---------------- 3. 导航栈（AMCL + Nav2） ----------------
    navigation_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'navigation.launch.py')),
        launch_arguments={
            'map': map_yaml_file,
            'nav2_params_file': nav2_params_file,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'bt_xml': selected_bt_xml,
            'use_localization': 'true',
        }.items())

    # 建图模式下 Nav2 不启用 map_server/amcl，定位交给 slam_toolbox
    navigation_stack_without_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'navigation.launch.py')),
        launch_arguments={
            'map': map_yaml_file,
            'nav2_params_file': nav2_params_file,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'bt_xml': selected_bt_xml,
            'use_localization': 'false',
        }.items())

    # ---------------- 4. RViz2 ----------------
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz))

    # ---------------- 5. 动态障碍物 ----------------
    dynamic_obstacle_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_patrol, 'launch', 'dynamic_obstacle.launch.py')),
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'navigation' and '",
            use_dynamic_obstacle, "' == 'true'"])),
        launch_arguments={'use_sim_time': use_sim_time}.items())

    # ---------------- 6. 多点巡检 ----------------
    patrol_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_patrol, 'launch', 'patrol.launch.py')),
        condition=IfCondition(PythonExpression([
            "'", mode, "' in ('navigation', 'mapping_nav') and '",
            patrol, "' == 'true'"])),
        launch_arguments={'use_sim_time': use_sim_time}.items())

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='navigation',
            description='navigation=定位+导航；mapping=纯SLAM建图；'
                        'mapping_nav=SLAM建图+Nav2导航'),
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(pkg_gazebo, 'worlds', 'nav_demo.world'),
            description='Gazebo 世界文件'),
        DeclareLaunchArgument(
            'gui', default_value='true', description='是否打开 Gazebo 3D 界面'),
        DeclareLaunchArgument(
            'x', default_value='0.0', description='出生点 x'),
        DeclareLaunchArgument(
            'y', default_value='-1.0',
            description='出生点 y（需与 nav2_params.yaml 的 amcl initial_pose 一致）'),
        DeclareLaunchArgument(
            'yaw', default_value='0.0', description='出生朝向（弧度）'),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(pkg_bringup, 'maps', 'nav_demo_map.yaml'),
            description='导航模式加载的先验地图'),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=os.path.join(pkg_bringup, 'config', 'nav2_params.yaml'),
            description='Nav2 参数文件'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(
                pkg_bringup, 'config', 'slam_toolbox_params.yaml'),
            description='slam_toolbox 参数文件'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true', description='使用仿真时间'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true', description='是否启动 RViz2'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(pkg_bringup, 'rviz', 'nav2_view.rviz'),
            description='RViz2 配置'),
        DeclareLaunchArgument(
            'use_dynamic_obstacle', default_value='true',
            description='是否启动动态障碍物驱动（仅 navigation 模式生效）'),
        DeclareLaunchArgument(
            'patrol', default_value='false',
            description='是否自动开始多点巡检'),
        DeclareLaunchArgument(
            'use_custom_bt', default_value='true',
            description='是否使用项目自定义行为树（behavior_trees/）'),
        DeclareLaunchArgument(
            'autostart', default_value='true', description='自动激活导航节点'),

        # ---------------- 动作序列（注意启动顺序与延迟） ----------------
        # 1. 仿真立刻启动
        sim_launch,
        # 2. SLAM 在仿真起来 5 秒后启动
        TimerAction(period=5.0, actions=[slam_launch],
                    condition=IfCondition(uses_slam)),
        # 3. 导航模式：定位+导航栈，6 秒后启动
        TimerAction(period=6.0, actions=[navigation_stack],
                    condition=IfCondition(is_navigation)),
        # 4. 建图+导航模式：等 slam 先出图，12 秒后再启动 Nav2
        TimerAction(period=12.0,
                    actions=[navigation_stack_without_localization],
                    condition=IfCondition(is_mapping_nav)),
        # 5. RViz
        TimerAction(period=6.0, actions=[rviz_node]),
        # 6. 动态障碍物（晚一点，避免影响 AMCL 初始收敛）
        TimerAction(period=8.0, actions=[dynamic_obstacle_launch]),
        # 7. 巡检（等导航栈激活完）
        TimerAction(period=16.0, actions=[patrol_launch]),
    ])
