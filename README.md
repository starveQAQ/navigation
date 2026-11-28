# nav_bot —— ROS 2 Humble + Gazebo Classic 11 导航作业(完全由deepseekV4.1Flash完成)

> 本项目是「26 秋导航考核项目」的完整作业本体：差速小车建模 + Gazebo 仿真 + SLAM 建图 + Nav2 自主导航 + 多点巡检 + 动态避障。
> 一条命令启动：`ros2 launch nav_bot_bringup bringup.launch.py`

---

## 0. 快速开始（TL;DR）

```bash
# 1) 装依赖（Ubuntu 22.04 + ROS 2 Humble，详见 docs/01_环境搭建.md）
sudo apt install -y \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-gazebo-ros-pkgs ros-humble-xacro ros-humble-joint-state-publisher-gui \
  ros-humble-rviz2 ros-humble-teleop-twist-keyboard ros-humble-tf2-tools ros-humble-rqt-graph gazebo

# 2) 编译（仓库根目录就是 colcon 工作空间）
cd nav2_homework
colcon build --symlink-install
source install/setup.bash

# 3) 一键启动导航（Gazebo + 小车 + AMCL + Nav2 + RViz）
ros2 launch nav_bot_bringup bringup.launch.py
```

启动后在 RViz 里用 **Nav2 Goal**（或 2D Goal Pose）点一个目标点，小车就会全局规划 → 局部避障 → 自主到达。

| 想做什么 | 命令 |
| --- | --- |
| 导航（默认，加载先验地图） | `ros2 launch nav_bot_bringup bringup.launch.py` |
| SLAM 建图（键盘遥控） | `ros2 launch nav_bot_bringup bringup.launch.py mode:=mapping` |
| 建图+导航一体化（巡场自动建图） | `ros2 launch nav_bot_bringup bringup.launch.py mode:=mapping_nav patrol:=true` |
| 多点巡检（4 个房间循环） | `ros2 launch nav_bot_bringup bringup.launch.py patrol:=true` |
| 动态障碍物单独启动/停止 | `ros2 launch nav_bot_patrol dynamic_obstacle.launch.py` |
| 只看模型（不启动 Gazebo） | `ros2 launch nav_bot_description display.launch.py` |
| 无显示器 / 虚拟机省资源 | 任意命令加 `gui:=false use_rviz:=false` |

---

## 1. 环境依赖

| 项目 | 版本 / 说明 |
| --- | --- |
| 操作系统 | Ubuntu 22.04 LTS（**必须**，24.04 的 ROS 2 Jazzy 配的是新版 Gazebo，不兼容 Gazebo Classic 插件） |
| ROS 2 | Humble（`ros-humble-desktop` 或 `ros-base` + 下列包） |
| 仿真器 | Gazebo Classic 11（`gazebo` + `ros-humble-gazebo-ros-pkgs`） |
| 导航 | `ros-humble-navigation2`、`ros-humble-nav2-bringup`（Nav2 1.1.x） |
| 建图 | `ros-humble-slam-toolbox` |
| 其他 | `xacro`、`robot_state_publisher`、`rviz2`、`teleop_twist_keyboard`、`tf2_tools`、`rqt_graph` |

完整安装、换源、验证步骤见 **[docs/01_环境搭建.md](docs/01_环境搭建.md)**。

> 本仓库已在真实环境中验证：Ubuntu 22.04.5 + ROS 2 Humble + Gazebo Classic 11，VMware 虚拟机（8 核 / 8 GB，软件渲染）。虚拟机里建议加 `gui:=false` 跑无头仿真。

---

## 2. 工程结构（ROS 2 Package 命名规范）

```
nav2_homework/                     ← colcon 工作空间根目录（也是 git 仓库根目录）
├── README.md                      ← 本文档（技术工程文档）
├── .gitignore                     ← 忽略 build/ install/ log/ 等生成物
├── src/
│   ├── nav_bot_description/       ← 机器人描述包（ament_cmake）
│   │   ├── urdf/                  ← robot.urdf.xacro + 底盘/传感器/Gazebo 插件 xacro
│   │   ├── launch/display.launch.py
│   │   └── rviz/display.rviz
│   ├── nav_bot_gazebo/            ← 仿真包（ament_cmake）
│   │   ├── worlds/nav_demo.world  ← 12×12 m 四房间场景 + 静态/动态障碍物
│   │   └── launch/gazebo.launch.py
│   ├── nav_bot_bringup/           ← 导航总启动包（ament_cmake）
│   │   ├── launch/bringup.launch.py      ← 【一键启动入口】
│   │   ├── launch/navigation.launch.py   ← AMCL + Nav2 全部服务节点
│   │   ├── launch/mapping.launch.py      ← slam_toolbox
│   │   ├── config/nav2_params.yaml       ← Nav2 全量参数（考核重点）
│   │   ├── config/slam_toolbox_params.yaml
│   │   ├── behavior_trees/navigate_to_pose_custom.xml  ← 自定义行为树
│   │   ├── maps/nav_demo_map.pgm/yaml    ← 先验地图（由 world 生成）
│   │   ├── maps/slam_built_map.pgm/yaml  ← 真实 SLAM 建图结果（演示）
│   │   └── rviz/nav2_view.rviz
│   └── nav_bot_patrol/            ← 进阶功能包（ament_python）
│       ├── nav_bot_patrol/patrol_node.py       ← 多点巡检
│       ├── nav_bot_patrol/dynamic_obstacle.py  ← 动态障碍物驱动
│       ├── config/patrol_waypoints.yaml
│       └── config/dynamic_obstacle.yaml
├── docs/                          ← 详细讲解手册（9 章 + 答辩/复现/视频脚本）
├── tools/
│   ├── generate_map_from_world.py ← 从 world 生成先验地图（单一数据源）
│   └── check_project.py           ← 工程静态自检脚本
└── scripts/
    ├── install_deps.sh            ← 一键装依赖
    ├── check_env.sh               ← 环境自检
    └── save_map.sh                ← 一键保存 SLAM 地图
```

包依赖关系：

```
nav_bot_description  ──►  nav_bot_gazebo  ──►  nav_bot_bringup  ──►  nav_bot_patrol
   (URDF/插件)             (世界+仿真)          (Nav2/SLAM/RViz)      (巡检/动态障碍)
```

每个包内 `CMakeLists.txt` / `package.xml` / `setup.py` 的讲解见 **[docs/02_工程结构与工作空间.md](docs/02_工程结构与工作空间.md)**。

---

## 3. 系统架构

### 3.1 节点通信图（真实运行截图）

![rqt_graph 节点通信图](docs/assets/rqt_graph.png)

文字版数据流（答辩时可以直接照着讲）：

```
                        ┌──────────────────────────── Gazebo Classic ─────────────────────────────┐
   /cmd_vel ──────────► │ libgazebo_ros_diff_drive → 轮子电机 → /odom + TF(odom→base_footprint)  │
                        │ libgazebo_ros_ray_sensor → /scan                                      │
                        │ libgazebo_ros_imu_sensor → /imu                                       │
                        │ gazebo_ros_state → /gazebo/{get,set}_entity_state（动态障碍物用）      │
                        └───────────────────────────────────────────────────────────────────────┘
                                               │ /scan
                                               ▼
   ┌────────────┐  map→odom TF   ┌──────────────┐    /map    ┌──────────────┐
   │   AMCL     │◄──────────────►│  map_server  │───────────►│ global_costmap│
   └────────────┘                └──────────────┘            └──────┬───────┘
          ▲                                                        │
          │ /scan                                                  ▼
   ┌──────┴───────┐   ComputePathToPose action   ┌────────────────────┐
   │ bt_navigator │─────────────────────────────►│  planner_server    │ → /plan
   │ (行为树调度)  │─────────────────────────────►│ controller_server  │ → /cmd_vel_nav
   └──────────────┘   FollowPath action          └────────────────────┘
          ▲                                              │
          │ NavigateToPose action                        ▼
   ┌──────┴───────┐                             ┌──────────────────┐
   │  RViz / 巡检  │                             │ velocity_smoother│ → /cmd_vel
   └──────────────┘                             └──────────────────┘
```

完整组件职责、时序、代价地图三层结构见 **[docs/06_Nav2导航框架.md](docs/06_Nav2导航框架.md)**。

### 3.2 TF 树（`ros2 run tf2_tools view_frames` 真实截图）

![TF 树](docs/assets/tf_tree.png)

```
map                 ← AMCL 发布（map→odom，修正里程计漂移）
 └── odom           ← diff_drive 插件发布（里程计积分）
      └── base_footprint      ← 车体投影到地面的基准点（2D 导航用）
           └── base_link      ← 车体几何中心（robot_state_publisher，固定关节）
                ├── lidar_link         ← 2D 激光雷达，/scan 的 frame_id
                ├── imu_link           ← IMU，/imu 的 frame_id
                ├── left_wheel_link    ← 左驱动轮（continuous，/joint_states 驱动）
                ├── right_wheel_link   ← 右驱动轮
                ├── front_caster_link  ← 前万向轮（低摩擦球）
                └── rear_caster_link   ← 后万向轮
```

每一段 TF 由谁发布、单条命令怎么验证，见 **[docs/03_机器人建模_URDF与TF.md](docs/03_机器人建模_URDF与TF.md)**。

---

## 4. 一步步部署运行指南

### 4.1 编译

```bash
cd nav2_homework
colcon build --symlink-install
source install/setup.bash          # 每开新终端都要 source
```

### 4.2 第一步：只验证模型（不启动 Gazebo）

```bash
xacro src/nav_bot_description/urdf/robot.urdf.xacro use_sim:=true > /tmp/nav_bot.urdf
check_urdf /tmp/nav_bot.urdf        # 期望：Successfully Parsed XML
ros2 launch nav_bot_description display.launch.py   # RViz 里检查外观/关节
```

> 实测结果：8 个 link、7 个关节、4 个 Gazebo 插件（diff_drive / joint_state_publisher / ray_sensor / imu_sensor），`check_urdf` 通过。

### 4.3 第二步：启动仿真，确认传感器话题

```bash
ros2 launch nav_bot_gazebo gazebo.launch.py gui:=false
# 另开终端
ros2 topic list | grep -E "scan|odom|imu|joint_states|clock"
ros2 topic echo /scan --once --field header      # frame_id: lidar_link
ros2 topic hz /scan                              # ≈10 Hz
ros2 run tf2_ros tf2_echo odom base_footprint    # 里程计 TF 正常
```

### 4.4 第三步：跑导航（最常用）

```bash
ros2 launch nav_bot_bringup bringup.launch.py
```

- 等 `lifecycle_manager_localization` / `lifecycle_manager_navigation` 打印 “Managed nodes are active”。
- RViz 工具栏 **Nav2 Goal** → 点目标点 → 小车自主规划+避障。
- 检查状态：

```bash
ros2 lifecycle get /controller_server      # active [3]
ros2 param get /bt_navigator default_nav_to_pose_bt_xml   # 应指向自定义行为树
ros2 action list | grep navigate_to_pose
```

> 实测结果：一次导航到 (4.6,-4.2) → SUCCEEDED，Gazebo 真值 (4.53,-4.02)；到 (4.8,4.6)（穿越 1.4 m 门洞进右上房间）→ SUCCEEDED，真值 (4.77,4.47)。

### 4.5 第四步：SLAM 建图与保存地图

```bash
# 终端1：只启动 SLAM（不启动 Nav2）
ros2 launch nav_bot_bringup bringup.launch.py mode:=mapping
# 终端2：键盘遥控走一圈
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# 终端3：建完保存地图
ros2 run nav2_map_server map_saver_cli -f src/nav_bot_bringup/maps/my_map
```

建图技巧、干净地图的走法、地图 yaml 字段含义见 **[docs/05_SLAM建图.md](docs/05_SLAM建图.md)**。

> 实测结果：slam_toolbox 建图成功并保存出 237×237 的 `/tmp/slam_map_out.pgm`，已收录为 `src/nav_bot_bringup/maps/slam_built_map.pgm`（演示只走了一小圈，所以只覆盖部分场景）。RViz 中的 SLAM 效果见下图：

![SLAM 建图](docs/assets/rviz_slam.png)

### 4.6 第五步：进阶功能

```bash
# 多点巡检（走 4 个房间，自动循环）
ros2 launch nav_bot_bringup bringup.launch.py patrol:=true
# 或者单独启动巡检节点
ros2 launch nav_bot_patrol patrol.launch.py

# 动态障碍物（红色方块在 y=-3 的直线上往返，考验局部避障）
ros2 launch nav_bot_patrol dynamic_obstacle.launch.py
# 暂停/恢复动态障碍物
ros2 service call /dynamic_obstacle_driver/set_enabled std_srvs/srv/SetBool "{data: false}"
```

> 实测结果：动态障碍物坐标在 6 秒内从 x=3.965 变为 x=3.765，说明 `/gazebo/set_entity_state` 驱动生效；动态避障链路见 docs/08。

原理与参数见 **[docs/08_进阶功能.md](docs/08_进阶功能.md)**。

---

## 5. 参数与调参（考核重点）

Nav2 参数全部在 `src/nav_bot_bringup/config/nav2_params.yaml`，每个参数都有中文注释。**“现象 → 调哪个参数”速查表** 见 **[docs/07_参数详解与调参.md](docs/07_参数详解与调参.md)**，例如：

| 现象 | 先调什么 |
| --- | --- |
| 到点停不准 / 老是原地打转对齐 | `general_goal_checker.xy_goal_tolerance`、`yaw_goal_tolerance` |
| 局部规划器来回震荡 | DWB 的 `Oscillation` / `PathAlign.scale` / `max_vel_theta` |
| 贴墙走、蹭门框 | `inflation_layer.inflation_radius`、`cost_scaling_factor` |
| 穿门失败、规划不出路径 | `footprint`、`planner_server.GridBased.tolerance`、`allow_unknown` |
| AMCL 定位漂、重定位慢 | `min_particles/max_particles`、`update_min_d/a`、`laser_max_range` |
| 起步/停车太猛 | `velocity_smoother.max_accel/max_decel`、DWB `acc_lim_*` |

---

## 6. 学习记录与心得：典型 Bug 与排查过程

完整记录（含排查命令、日志原文、根因分析）见 **[docs/09_Bug记录与排错.md](docs/09_Bug记录与排错.md)**。下面是 3 个最有代表性的：

### Bug #1：`params_file` 参数名冲突，gzserver 启动即崩溃（exit 255）

- **现象**：`ros2 launch nav_bot_bringup bringup.launch.py` 后 Gazebo 进程立刻死亡：

  ```
  [ERROR] [gzserver-1]: process has died [pid 6311, exit code 255,
    cmd 'gzserver ... --ros-args --params-file .../nav2_params.yaml --']
  ```
- **定位**：看见 gzserver 命令行里竟然带着 Nav2 的参数文件，翻 `gazebo_ros` 的 `gzserver.launch.py` 发现它也有一个叫 `params_file` 的 launch 参数；ROS 2 launch 的配置是**扁平共享**的，上层 `bringup.launch.py` 声明同名参数后，值“泄漏”进了 include，gzserver 去解析 Nav2 的 yaml 直接崩。
- **解决**：把本项目的 Nav2 参数 launch 参数统一改名为 `nav2_params_file`，从根上避免重名。
- **收获**：launch 参数是全局键值，不是作用域变量；写多层 launch 时命名要带前缀。

### Bug #2：轮子转轴写错，车在 Gazebo 里几乎不动

- **现象**：`/cmd_vel` 发 0.3 m/s，`/joint_states` 里轮速 ±3 rad/s，但 Gazebo 真值位姿 4 秒只挪了 6.5 cm；所有导航目标都失败（控制器只输出原地转）。RViz/URDF 外观却完全正常。
- **定位**：读 URDF 源码 → 轮子关节写成 `rpy="+90°" + <axis xyz="0 1 0"/>`。URDF 里 `<axis>` 是**关节（子 link）坐标系**下的方向，被 rpy 旋转后，`(0,1,0)` 实际映射到父坐标系的 **z 轴（竖直方向）**——轮子变成了“转盘”，只能打滑不能滚动。
- **解决**：改成 `rpy="-90°" + <axis xyz="0 0 1"/>`，此时子坐标系 z 轴 = 父坐标系 +y，正好是轮子转轴。改完后同一命令前进 2.35 m。
- **收获**：URDF 的 origin/rpy/axis 三者是耦合的；改完模型一定要先做“能不能动”的最小验证，再调导航参数。

### Bug #3：编码器里程计严重漂移，AMCL 被带偏

- **现象**：仿真里折腾 5 分钟后，Gazebo 真值 (0.07,-0.62)，`/odom` 却是 (4.66,-6.82)，AMCL 估计 (1.78,-2.11)；DWB 报
  `None of the points of the global plan were in the local costmap`。
- **定位**：用 `/gazebo/get_entity_state` 拿世界真值做三方对比（真值 vs /odom vs /amcl_pose），一眼看出 odom 自身崩了。原因是 Gazebo 差速插件是“直接设置轮关节速度”，卡墙/原地反复转时轮子空转，编码器把空转也积分进去。
- **解决**：仿真演示把插件参数 `odometry_source` 从 `0`（编码器）改为 `1`（世界真值），odom 变成精确值，AMCL 稳定、导航一次通过。真实机器人必须用编码器，这正是需要 AMCL/SLAM 校正的原因。
- **收获**：排查定位问题第一步永远是“拿真值对账”，别在 AMCL 参数里瞎调。

另外还有 DDS/共享内存导致节点偶发发现失败（清理 `/dev/shm/fastrtps_*`、必要时用 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`）、`gazebo_ros_state` 服务命名空间与节点调用不一致导致动态障碍物不动等，均记录在 docs/09。

---

## 7. 验收自检清单

| 考核点 | 本项目对应实现 | 自检方法 |
| --- | --- | --- |
| URDF/Xacro 结构合理 | `src/nav_bot_description/urdf/`，参数化 + 宏复用惯量 | `check_urdf` 通过，RViz 模型正常 |
| TF 树无断链 | map→odom→base_footprint→base_link→传感器 | `tf2_tools view_frames`（见 3.2 截图） |
| 传感器挂载准确 | lidar(360°/10Hz/0.1~8m) + IMU，frame 与插件一致 | `ros2 topic echo /scan --field header` |
| Gazebo 物理合理 | 惯量公式化、摩擦/万向轮、1000Hz 物理步长 | 车能直行/原地转（见 Bug #2 修正） |
| SLAM 地图整洁 | slam_toolbox 参数调优 + 先验地图生成工具 | `mode:=mapping` 建图，`map_saver_cli` 保存 |
| Nav2 一键启动 | `bringup.launch.py` 一条命令拉起全套 | `ros2 node list` / lifecycle 全 active |
| 全局/局部规划通畅 | NavFn + DWB，3 个跨房间目标实测到达 | RViz 看 /plan、/local_plan |
| AMCL 定位稳定 | `set_initial_pose` 与出生点一致、激光参数对齐 | `/amcl_pose` 与真值对比 |
| Git 规范 | `.gitignore` 排除 build/install/log，分模块提交 | `git log --oneline` |
| 文档复现零门槛 | README + docs/ 9 章 + scripts/ | 按 4.1~4.6 走一遍 |
| 进阶加分 | 多点巡检、动态避障、自定义行为树、全向底盘方案 | docs/08 |

---

## 8. 文档目录

| 文档 | 内容 |
| --- | --- |
| [01_环境搭建](docs/01_环境搭建.md) | 从零装 Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic，换源、验证、虚拟机/WSL2 |
| [02_工程结构与工作空间](docs/02_工程结构与工作空间.md) | colcon 工作空间、4 个包职责、CMakeLists/package.xml 逐行讲解 |
| [03_机器人建模_URDF与TF](docs/03_机器人建模_URDF与TF.md) | URDF 基础、逐文件讲解、轮轴推导、Gazebo 插件、TF 树 |
| [04_Gazebo仿真环境](docs/04_Gazebo仿真环境.md) | 12×12 场景布局、SDF 结构、桥接插件、启动时序、真值调试 |
| [05_SLAM建图](docs/05_SLAM建图.md) | SLAM 原理、slam_toolbox 参数、建图流程、地图保存、先验地图生成 |
| [06_Nav2导航框架](docs/06_Nav2导航框架.md) | 组件职责图、导航时序、两张代价地图、AMCL、生命周期、行为树 |
| [07_参数详解与调参](docs/07_参数详解与调参.md) | 现象→参数速查、速度/DWB/代价地图/AMCL 全参数、调参工作流 |
| [08_进阶功能](docs/08_进阶功能.md) | 多点巡检、动态避障、自定义行为树、全向底盘适配方案 |
| [09_Bug记录与排错](docs/09_Bug记录与排错.md) | 6 个真实 Bug 的完整排查过程 + 通用排错命令速查 |
| [10_复现操作清单与演示视频脚本](docs/10_复现操作清单与演示视频脚本.md) | 从零复现的逐步清单、3~5 分钟演示视频分镜与旁白 |
| [11_答辩问答](docs/11_答辩问答.md) | 导航概念、参数、组件、框架关系的高频问题及答案 |

---

## 9. 已知限制（如实说明）

1. 演示环境是虚拟机 + 软件渲染，Gazebo/RViz 帧率较低，导航速度参数取 0.35 m/s 以保证稳定；真机可放宽。
2. 左上房间门洞（1.4 m）较窄，实测偶尔需要恢复行为重试 1~2 次才能进去（`docs/07` 有调参方向）；其余目标一次通过。
3. 仿真里程计使用世界真值（`odometry_source=1`）；切回编码器（`0`）时需接受里程计漂移，属于真实机器人场景，见 Bug #3。
4. 未启用相机/深度传感器，局部避障只用 2D 激光；全向底盘只给出改造清单（docs/08），未实现。
5. 演示视频需自己录制，分镜脚本见 docs/10。
