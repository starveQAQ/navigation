# 09 · 典型 Bug 记录与排错手册

本章记录本项目开发过程中真实遇到、并最终定位解决的 6 个 Bug。
每个 Bug 都按 **现象 → 定位过程（用了什么命令、看到什么）→ 根因 → 解决 → 经验** 组织，
这些就是答辩时"工程解决能力 + 排错思路"的素材。

---

## Bug #1 · `params_file` 参数名冲突，gzserver 启动即崩溃（exit 255）

### 现象

执行一键启动：

```bash
ros2 launch nav_bot_bringup bringup.launch.py gui:=false use_rviz:=false
```

Gazebo 进程刚起来就死，Nav2 节点全部停在 `unconfigured`，TF 里只有 `odom→base_footprint`，
没有 `map` 帧（RViz 报 `Fixed Frame [map] does not exist`）。

日志（`grep ERROR`）：

```text
[ERROR] [gzserver-1]: process has died [pid 6311, exit code 255, cmd
 'gzserver /…/nav_demo.world -slibgazebo_ros_init.so -slibgazebo_ros_factory.so
  --ros-args --params-file /…/nav_bot_bringup/config/nav2_params.yaml --'].
[ERROR] [lifecycle_manager_navigation]: Failed to change state for node: controller_server
```

### 定位过程

1. 关键线索就在报错的命令行里：gzserver 居然带着 `--params-file …/nav2_params.yaml`，
   而我们从来没有给 gzserver 传过参数文件。
2. 打开 `gazebo_ros` 自带的 `gzserver.launch.py`：

   ```bash
   cat /opt/ros/humble/share/gazebo_ros/launch/gzserver.launch.py | grep -n params_file
   ```

   发现它自己也声明了一个 `params_file` 参数（默认空字符串），非空时会拼成
   `--ros-args --params-file <file> --` 传给 gzserver。
3. 推理链路：ROS 2 launch 的配置是**一个扁平共享的字典**（LaunchContext）。
   `bringup.launch.py` 里 `DeclareLaunchArgument('params_file', ...)` 之后，
   被 `IncludeLaunchDescription` 引入的 `gzserver.launch.py` 声明同名参数时
   **不会覆盖已有值**，于是 Nav2 的参数文件"泄漏"进了 gzserver。
4. gzserver 的 ROS 节点拿到 Nav2 参数（其中大量节点名段、参数类型不匹配）后直接崩溃。

### 根因

launch 参数名全局共享，多层 include 重名导致参数串味（不是 RMW、不是 Gazebo 本身的问题）。

### 解决

把本项目的 Nav2 参数 launch 参数统一改名，从根上避免重名：

```python
# bringup.launch.py / navigation.launch.py
'nav2_params_file'   # 原来是 'params_file'
```

同时 `nav_bot_gazebo/launch/gazebo.launch.py` 里加了注释，提醒后续维护者不要再用 `params_file` 这个名字。

### 经验

- 写多层 launch 时，自定义参数最好带前缀（`nav2_`、`slam_`、`mybot_`）。
- 另一种解法是用 `GroupAction(scoped=True, forwarding=False)` 隔离作用域，但改名更简单直接。
- **看报错里的完整命令行**永远比猜参数有效。

---

## Bug #2 · 轮子转轴写错，车在 Gazebo 里"原地打滑"几乎不动

### 现象

- 发速度命令：

  ```bash
  ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.25}}"
  ```

  4 秒后 Gazebo 真值只挪了 **6.5 cm**（期望约 1 m）。
- `/joint_states` 里轮子转速却是 `[-3.0, +3.0] rad/s`（说明"轮子在转，但车不走"）。
- 所有导航目标都失败：控制器只输出纯旋转，`/cmd_vel` 里 `linear.x = 0`，`angular.z` 一直顶到最大。
- 在 RViz 里看 URDF 外观完全正常，`check_urdf` 也通过——非常迷惑。

### 定位过程

1. 先排除控制器：直接 `ros2 topic pub` 发 `/cmd_vel`，车依然不动 → 问题在模型/物理层，不在 Nav2。
2. 用 Gazebo 真值服务对比：

   ```bash
   ros2 service call /gazebo/get_entity_state gazebo_msgs/srv/GetEntityState \
     "{name: 'nav_bot', reference_frame: 'world'}"
   ```

   发现"轮子转、车身不动"，是典型的**轮子空转打滑**。
3. 回去读 `chassis.xacro` 里轮子关节：

   ```xml
   <origin xyz="0 ±0.18 -0.07" rpy="1.5708 0 0"/>   <!-- 绕 x 轴 +90° -->
   <axis xyz="0 1 0"/>
   ```

4. 推一下坐标变换：URDF 的 `<axis>` 是在**关节坐标系（即子 link 坐标系）**里定义的，
   而子坐标系已经被 origin 的 rpy 旋转过。绕 x 轴 +90° 时：

   ```
   R_x(+90°) · (0,1,0) = (0,0,1)      ← 子坐标系的 y 轴映射到父坐标系的 z 轴（竖直！）
   R_x(+90°) · (0,0,1) = (0,-1,0)     ← cylinder 几何体的轴向变成父坐标系 -y（外观"看着对"）
   ```

   所以**外观是对的、转轴是竖的**：轮子像转盘一样绕竖直轴转，当然推不动车。

### 根因

URDF 中 `<axis>` 与关节点 `rpy` 的坐标系耦合关系搞错。

### 解决

```xml
<!-- 正确写法：rpy 绕 x 轴 -90°，子坐标系 z 轴 = 父坐标系 +y（轮轴），axis 取子坐标系的 z 轴 -->
<origin xyz="${wheel_offset_x} ${y_offset} ${wheel_radius - base_link_z}" rpy="${-PI / 2.0} 0 0"/>
<axis xyz="0 0 1"/>
```

改完立刻验证：

| 命令 | 改之前 | 改之后 |
| --- | --- | --- |
| 前进 0.3 m/s × 3 s | 位移 0.065 m（打滑） | 位移 **2.35 m** ✓ |
| 原地 0.8 rad/s × 2 s | 姿态几乎不变 | 转过约 180° ✓ |

### 经验

- 建完模型先做"能动性"最小测试（直行/原地转），**再**谈建图和导航；
- `check_urdf` 只校验 XML 结构，不校验物理合理性；
- 视觉看起来对 ≠ 运动学正确，URDF 里 rpy/axis/origin 是耦合的。

---

## Bug #3 · 编码器里程计严重漂移，AMCL 被带偏导致 DWB 报 "None of the points…"

### 现象

跑了几分钟导航后：

- Gazebo 真值：`(0.073, -0.624)`
- `/odom` 里程计：`(4.66, -6.82)` ❗️
- `/amcl_pose` 定位：`(1.78, -2.11)`（也偏了 2 m 多）
- 控制器刷屏报错：

  ```text
  [controller_server] [ERROR] [GoalDistCritic]: None of the points of the global plan
      were in the local costmap.
  [controller_server] [ERROR] [controller_server]: Failed to make progress
  ```

### 定位过程

1. **三方对账**（关键动作）：同时打印"Gazebo 真值 / odom / amcl"：

   ```bash
   ros2 service call /gazebo/get_entity_state gazebo_msgs/srv/GetEntityState \
     "{name: 'nav_bot', reference_frame: 'world'}"
   ros2 topic echo /odom      --once --field pose.pose.position
   ros2 topic echo /amcl_pose --once --field pose.pose.position
   ```

   真值和 odom 差 7 m+，而 AMCL 介于两者之间 → 说明**里程计自己崩了**，AMCL 只是跟着受罪。
2. 读 `gazebo_ros_diff_drive` 源码确认：启用编码器里程计时，插件按轮子角速度积分位姿；
   而该插件是"直接给轮关节设速度"的，车被墙挡住时轮子照样空转 → 空转也被积分进去。
3. 复现验证：把 `odometry_source` 从 `0` 改 `1`（直接用世界真值当里程计）后，
   `/odom` 与真值完全一致，DWB 报错立刻消失。

### 根因

仿真中"轮子空转"被编码器积分成位移；这是真实机器人也会遇到的问题（打滑/顶墙），
但在仿真里被放大，AMCL 的粒子滤波跟不上这种大跳变。

### 解决

- 仿真演示：`gazebo.xacro` 中 `<odometry_source>1</odometry_source>`（世界真值）。
- 真实机器人：只能用 `0`，靠 AMCL/SLAM 校正，并合理设置 `update_min_d / update_min_a`。

### 经验

- 定位出问题，第一步永远是拿**真值**对账，不要一上来就调 AMCL 参数。
- 记住这条报错的含义：`None of the points of the global plan were in the local costmap`
  ≈ "局部代价地图和全局路径不在同一个位姿假设里" ≈ TF / 里程计 / 定位问题。

---

## Bug #4 · `gazebo_ros_state` 服务命名空间不一致，动态障碍物纹丝不动

### 现象

`dynamic_obstacle` 节点正常运行、没有报错，但世界里的红色方块一动不动。

### 定位过程

```bash
ros2 service list | grep entity_state
# 输出：/get_entity_state  /set_entity_state      ← 没有 /gazebo 前缀！
ros2 run … dynamic_obstacle  # 节点里调用的却是 /gazebo/set_entity_state
```

节点里用的是 `create_client(SetEntityState, '/gazebo/set_entity_state')`，
而 world 里插件没写 `<ros><namespace>`，服务落在根命名空间。**服务名对不上 → 调用静默失败**
（`call_async` 不抛异常，看起来"没报错"）。

### 解决

在 world 的插件里显式声明命名空间：

```xml
<plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
  <ros>
    <namespace>/gazebo</namespace>
  </ros>
</plugin>
```

验证：

```bash
ros2 service list | grep entity_state       # /gazebo/get_entity_state  /gazebo/set_entity_state
# 隔 6 秒读两次坐标，x 应该变化
ros2 service call /gazebo/get_entity_state gazebo_msgs/srv/GetEntityState \
  "{name: 'dynamic_obstacle', reference_frame: 'world'}"
```

实测：x 从 3.965 → 3.765（在动），动态避障链路打通。

### 经验

- 节点"没报错"不等于"功能正常"，要验证**副作用**（模型坐标有没有变）。
- 用 `ros2 service list` / `ros2 topic list` 核对**全限定名**，相对名会随命名空间变化。

---

## Bug #5 · 虚拟机里 DDS 偶发发现失败（节点找不到、lifecycle 卡住、RViz 连不上）

### 现象

- 启动后 `ros2 lifecycle get /controller_server` 报 `Node not found` 或 `context is invalid`；
- `lifecycle_manager_navigation: Failed to change state for node: controller_server.
  Exception: change_state service is not available!`；
- RViz 报 `Fixed Frame [map] does not exist`；
- 偶尔出现：

  ```text
  [RTPS_TRANSPORT_SHM Error] Failed init_port fastrtps_port7413: open_and_lock_file failed
  ```

### 定位过程

1. 同样的命令，有时全部 9 个节点 `active`，有时只查到 5 个 → 不是配置问题，是**通信/发现层不稳定**。
2. 检查 `/dev/shm`：

   ```bash
   df -h /dev/shm ; ls /dev/shm | head
   ```

   看到大量 `fastrtps_*` 残留文件（上次异常退出遗留的锁文件）。
3. 结合现象判断：Fast DDS 的共享内存段/端口锁残留 → 新进程加入域时失败。

### 解决（按代价从低到高）

```bash
# 1) 彻底杀干净 + 清理共享内存锁
pkill -9 -f gzserver; pkill -9 -f gzclient; pkill -9 -f "ros2 launch"
sudo rm -rf /dev/shm/fastrtps_* /dev/shm/sem.fastrtps*

# 2) 换成 UDP 传输、只走本机（虚拟机/单机调试最稳）
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_LOCALHOST_ONLY=1

# 3) 仍然不行就重启虚拟机（残留进程/端口彻底释放）
```

另外注意：`ros2 lifecycle get` 这类**一次性 CLI 命令**在慢虚拟机上偶尔会误报，
只要 `ros2 node list`、`ros2 action list` 能看到节点、导航能跑通，就不必纠结 CLI 的偶发失败。

### 经验

- 虚拟机/WSL 里 ROS 2 的"玄学问题"，十有八九是 DDS 发现或 `/dev/shm` 残留；
- 排查顺序：`ros2 node list` → `ros2 lifecycle get` → RViz 的 Global Status → TF 树。

---

## Bug #6 · 初始位姿与出生点不一致，导航一启动就乱走

### 现象

导航启动后 AMCL 粒子云散在全图，车朝着错误方向走，或者一开始就疯狂旋转。

### 根因

两处"初始位姿"必须一致：

1. Gazebo 生成小车的位置：`bringup.launch.py` 的 `x / y / yaw`（默认 `0.0 / -1.0 / 0.0`）；
2. AMCL 的初始位姿：`nav2_params.yaml` 里

   ```yaml
   amcl:
     ros__parameters:
       set_initial_pose: true
       initial_pose: {x: 0.0, y: -1.0, z: 0.0, yaw: 0.0}
   ```

改了一处忘了另一处，就会出现"地图坐标里车在 A，实际车在 B"。

### 解决

- 两处一起改；文档里都标注了"必须一致"。
- 不带 `set_initial_pose` 时，也可以启动后在 RViz 用 **2D Pose Estimate** 手动给初值。

### 经验

改出生点后，用 `ros2 topic echo /amcl_pose` 和 `/gazebo/get_entity_state` 对一下，确认都在预期位置。

---

## 附：通用排错命令速查

```bash
# ---- 进程与节点 ----
ros2 node list                              # 节点在不在
ros2 node info /controller_server           # 节点订阅/发布哪些话题
ros2 lifecycle get /controller_server       # Nav2 节点状态：active 才算正常

# ---- 话题与动作 ----
ros2 topic list | sort
ros2 topic hz /scan                         # 雷达是否 10 Hz
ros2 topic echo /plan  --once | head        # 全局路径有没有
ros2 action list | grep navigate            # 动作服务器在不在

# ---- TF ----
ros2 run tf2_ros tf2_echo map base_footprint    # 最常查的一条链路
ros2 run tf2_tools view_frames                  # 生成 TF 树 PDF
ros2 run tf2_ros tf2_monitor map odom           # 看频率/延迟

# ---- 定位对账（本项目最有效的一招）----
ros2 service call /gazebo/get_entity_state gazebo_msgs/srv/GetEntityState \
  "{name: 'nav_bot', reference_frame: 'world'}"
ros2 topic echo /odom      --once --field pose.pose.position
ros2 topic echo /amcl_pose --once --field pose.pose.position

# ---- 参数 ----
ros2 param list /controller_server
ros2 param get /bt_navigator default_nav_to_pose_bt_xml
ros2 param get /amcl initial_pose.x

# ---- 日志 ----
ros2 launch … > /tmp/run.log 2>&1 &        # 启动时就把日志留档
grep -iE "\[ERROR\]|died|exception" /tmp/run.log | head -20
```
