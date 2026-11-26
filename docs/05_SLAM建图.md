# 05 SLAM 建图

> 一句话简介：用 slam_toolbox 让小车“边走路边画地图”，把激光雷达 `/scan` 和里程计 `odom→base_footprint` 拼成一张 2D 占用栅格地图，最后保存成 `.pgm` + `.yaml` 交给 Nav2 的 `map_server` 使用。

本章对应 `nav2_homework` 里的这些文件，读文档时建议对照源码：

| 文件 | 作用 |
| --- | --- |
| [bringup.launch.py](../src/nav_bot_bringup/launch/bringup.launch.py) | 一键启动入口，`mode:=mapping` 时走建图分支 |
| [mapping.launch.py](../src/nav_bot_bringup/launch/mapping.launch.py) | 只启动 slam_toolbox（引用官方 `online_async_launch.py`） |
| [slam_toolbox_params.yaml](../src/nav_bot_bringup/config/slam_toolbox_params.yaml) | 本章要逐条讲的 slam_toolbox 参数 |
| [nav_demo.world](../src/nav_bot_gazebo/worlds/nav_demo.world) | 被建图的仿真场景（12 m × 12 m、四个房间、1.4 m 门洞） |
| [generate_map_from_world.py](../tools/generate_map_from_world.py) | 从 world 文件直接生成“真值地图”的离线工具 |
| [nav_demo_map.yaml](../src/nav_bot_bringup/maps/nav_demo_map.yaml) | 仓库自带的先验地图（由上面的工具生成） |

---

## 1. SLAM 是什么：边走路边画地图

### 1.1 一个生活化的比喻

想象你被蒙上眼睛，放进一个陌生的房间，要求你：

1. 在纸上画出这个房间的平面图；
2. 同时还要随时知道自己现在站在平面图的哪个位置。

你只有两种感觉：

- **脚下走了多远、转了多少度**——这就是里程计（odometry）。缺点：走得越久误差越大，跑十分钟可能已经“以为”自己在墙里了。
- **伸手摸到墙有多远**——这就是激光雷达（LiDAR）扫描。缺点：它只知道“离最近的墙多远”，不知道自己在哪。

单独用任何一个都不够，但两者**互相纠正**：

> 用里程计猜一个大概位置 → 拿当前激光扫描和已经画好的地图比对（扫描匹配）→ 修正位置 → 再把新的墙壁补到地图上。

这个“**定位**（Localization）+ **建图**（Mapping）同时进行”的过程，就叫 **SLAM**（Simultaneous Localization and Mapping，即时定位与地图构建）。

一句话记住：

> **SLAM = 一边猜自己在哪，一边把看到的东西画到图上，两者互相验证。**

### 1.2 2D 激光 SLAM 的输入和输出

本项目做的是 **2D 激光 SLAM**：只关心水平面（x、y、朝向 yaw）和这一圈激光看到的东西，不考虑 3D。

```mermaid
flowchart LR
    subgraph SENSORS["传感器与里程计（Gazebo 仿真）"]
        LIDAR["2D 激光雷达 lidar_link<br/>360 线 / 10 Hz / 0.10~8.0 m"]
        DIFF["差速驱动插件<br/>odometry_source=1（世界真值）"]
    end

    SCAN["/scan<br/>sensor_msgs/LaserScan"]
    ODOM["/odom + TF odom→base_footprint"]
    SLAM["slam_toolbox<br/>（async_slam_toolbox_node）"]

    MAPTF["TF map→odom"]
    MAP["/map<br/>nav_msgs/OccupancyGrid"]
    META["/map_metadata"]
    TF["完整 TF 链<br/>map→odom→base_footprint"]
    USE["RViz2 查看 / map_saver_cli 保存"]

    LIDAR --> SCAN --> SLAM
    DIFF --> ODOM --> SLAM
    SLAM --> MAPTF --> TF
    SLAM --> MAP
    SLAM --> META
    MAP --> USE
    ODOM --> TF
```

对照上图和项目代码，可以把 SLAM 的输入/输出写成三句话：

- **输入 1：`/scan`**（`sensor_msgs/LaserScan`）
  由 Gazebo 里的激光雷达插件发布，`frame_id` 是 `lidar_link`。参数见 [gazebo.xacro](../src/nav_bot_description/urdf/gazebo.xacro)：360 条光束、10 Hz、量程 0.10~8.0 m、带高斯噪声（标准差 0.01 m）。
- **输入 2：TF `odom → base_footprint`**
  由 Gazebo 差速驱动插件发布（30 Hz）。它告诉 SLAM：“从开机到现在，车大约走了多远、转了多少”。
- **输出 1：TF `map → odom`**
  这是 SLAM 算出来的“修正量”。里程计会漂，但 `map → odom` 可以随时被修正，于是最终 `map → base_footprint = (map→odom) × (odom→base_footprint)` 就始终对得上地图。
- **输出 2：`/map`**（`nav_msgs/OccupancyGrid`）
  一张二维占用栅格图：每个格子记录“这里是障碍 / 空闲 / 未知”，以及地图的分辨率、原点。RViz 里看到的那张灰白黑地图就是它；`map_saver_cli` 保存的也是它。

### 1.3 为什么输出的是 `map→odom`，而不是直接给 `map→base_footprint`？

这是 ROS 2 导航里非常经典、答辩也常问的一点，和 REP-105 坐标系约定有关：

```mermaid
flowchart LR
    MAPF["map<br/>（全局、不漂移）"] -->|"SLAM / AMCL 发布<br/>（会修正）"| ODOMF["odom<br/>（连续、短期准确）"]
    ODOMF -->|"差速插件发布<br/>（30 Hz，会累积误差）"| BASE["base_footprint<br/>（车体在地面的投影）"]
    BASE -->|"robot_state_publisher<br/>固定关节"| BL["base_link"]
    BL --> LIDARF["lidar_link"]
    BL --> IMUF["imu_link"]
    BL --> WHL["left_wheel_link / right_wheel_link"]
```

- `odom → base_footprint` 必须是**连续、平滑**的，不能跳变；但它会慢慢漂。
- `map → odom` 允许**偶尔跳一下**（比如回环闭合、重定位），把累积误差一次性抹平。
- 这样上层做局部控制（DWB）时用的是平滑的 `odom`，做全局规划时用的是不漂的 `map`，两全其美。

所以你在 RViz 里把 Fixed Frame 设成 `map` 时，看到的车的位置 = `map→base_footprint`，是两条 TF 串起来的。

---

## 2. 本项目的建图数据流（slam_toolbox 在线异步）

### 2.1 启动的是哪个节点

`mapping.launch.py` 并没有自己写节点，而是直接 include slam_toolbox 官方的 `online_async_launch.py`，并传入两个 launch 参数：

```bash
ros2 launch nav_bot_bringup mapping.launch.py \
  slam_params_file:=<你的路径>/slam_toolbox_params.yaml \
  use_sim_time:=true
```

官方 launch 里启动的节点是：

| 项目 | 值 |
| --- | --- |
| 可执行文件 | `async_slam_toolbox_node`（包 `slam_toolbox`） |
| 节点名 | `/slam_toolbox` |
| 参数文件 | 由 `slam_params_file` 指定 |
| 节点类型 | 普通 `rclcpp::Node`（不是 Nav2 那种 lifecycle node），官方 launch 只启动这一个节点，没有额外的 lifecycle_manager，启动后即开始处理激光 |

> 注意区分：`async_slam_toolbox_node` 是“在线异步”版本；另一份 `online_sync_launch.py` 是“在线同步”版本。异步版把激光放进队列由后台线程处理，**机器人跑快了也不会丢帧**，所以本项目用它。

### 2.2 一次建图的数据流（按时间顺序）

1. **雷达出数据**：Gazebo 雷达插件以 10 Hz 发布 `/scan`，`frame_id: lidar_link`。
2. **里程计出数据**：差速插件以 30 Hz 发布 `/odom`，同时广播 TF `odom → base_footprint`。
3. **slam_toolbox 收数据**：把 `/scan` 和 `odom → base_footprint` 一起做 TF 查询，得到“这帧扫描发生时，车在 odom 里的位姿”。
4. **判断要不要插入新帧**：如果走的距离 > `minimum_travel_distance`（0.4 m）或转的角度 > `minimum_travel_heading`（0.35 rad），才把这一帧当作新的“节点”加入位姿图。走得太少就插帧，节点会爆炸，地图也容易重影。
5. **扫描匹配**：拿新一帧激光和附近已有的“子图（submap）”做相关性匹配，修正里程计带来的位姿误差。
6. **位姿图优化**：把“节点 + 节点之间的约束（里程计约束、扫描匹配约束、回环约束）”交给 Ceres 求解器优化，让整张图尽量一致。
7. **发布 `map→odom`**：按 `transform_publish_period`（0.02 s，即 50 Hz）持续发布 TF `map → odom`。
8. **发布 `/map`**：按 `map_update_interval`（2.0 s）把当前位姿图“栅格化”成 `nav_msgs/OccupancyGrid` 发到 `/map`，同时发 `/map_metadata`。
9. **RViz 显示 / map_saver 保存**：RViz 订阅 `/map` 显示；`map_saver_cli` 也订阅 `/map` 把它落盘成 `.pgm` + `.yaml`。

> 小提示：`/map` 是周期性发布的（默认 2 秒一次），所以刚走动时地图看起来会“一顿一顿地更新”，这是正常的，不是卡住。

### 2.3 “在线异步”到底是什么意思

- **在线（online）**：边跑边建图，不是先录包再离线处理。
- **异步（async）**：收到 `/scan` 只往队列里一塞就返回，后台线程慢慢算。哪怕计算暂时跟不上，也不会阻塞订阅回调、不会丢激光；而同步版会“处理完这一帧才收下一帧”，机器慢的时候会越积越多。

对本项目来说，仿真里 CPU 通常够用，异步版主要的好处是**稳**。

### 2.4 建出来的地图长什么样

`/map` 的每个格子是 `int8`：

| 值 | 含义 | RViz 里的颜色 |
| --- | --- | --- |
| `100` | 障碍（occupied） | 黑 |
| `0` | 空闲（free） | 白 |
| `-1` | 未知（unknown） | 灰 |

保存成图片后对应灰度 `0 / 254 / 205`，详见第 5 章。

---

## 3. 关键参数逐个讲（`slam_toolbox_params.yaml`）

下面所有参数名、取值都来自 [slam_toolbox_params.yaml](../src/nav_bot_bringup/config/slam_toolbox_params.yaml)，可以一边读文档一边改、改完重启建图验证。

> 调参心法：**先保证地图“对”，再追求地图“好看”**。重影、歪斜属于“不对”；墙边毛刺属于“不好看”。

### 3.1 地图分辨率与刷新节奏

| 参数（本项目取值） | 作用 | 调大会怎样 | 调小会怎样 |
| --- | --- | --- | --- |
| `resolution: 0.05` | 地图分辨率，单位 **m/格**。0.05 表示一个格子 5 cm。 | 格子变粗（0.1 m/格）：文件小、规划快，但 5 cm 的薄墙/桌腿可能整条消失，窄门洞变“窄”。 | 格子变细（0.02 m/格）：细节多，但内存/CPU 线性上升，雷达噪声更容易形成麻点，且要求更准的标定。 |
| `map_update_interval: 2.0` | 多久把位姿图重新栅格化并发布一次 `/map`，单位秒。 | 地图刷新更慢：RViz 里看起来“卡顿”，`map_saver` 可能存到旧图；省 CPU。 | 刷新更快：可视化更实时；太小时每帧都重画整张图，CPU 占用明显上升。 |
| `transform_publish_period: 0.02` | `map→odom` TF 的发布周期，单位秒（0.02 = 50 Hz）。 | 发布变稀（如 0.1）：TF 更新不及时，局部代价地图/控制器容易报 TF 超时、外推（extrapolation）错误。 | 发布更密：更平滑，但浪费 CPU/带宽；`0` 表示**完全不发** `map→odom`（地图和车就接不上了）。 |

### 3.2 什么时候插入新的一帧（决定地图密度）

| 参数（本项目取值） | 作用 | 调大会怎样 | 调小会怎样 |
| --- | --- | --- | --- |
| `minimum_travel_distance: 0.4` | 至少走 0.4 m 才把新扫描当新节点。 | 节点更少：建图快、不容易重影；但更新慢、拐角细节少。 | 节点更多（如 0.1）：细节多，但扫描匹配的误差更容易累积成**双层墙/重影**，CPU 也更高。**这是“地图重影”最常见的元凶之一。** |
| `minimum_travel_heading: 0.35` | 至少转 0.35 rad（约 20°）才算一次新观测。 | 转弯时插帧少：省资源，但原地转向时地图可能“跟不上”。 | 转一点就插帧：转弯处容易抖、重影、CPU 升高。 |
| `minimum_time_interval: 0.3` | 两帧之间最短时间间隔（秒），起限流作用。 | 处理更少：省 CPU，地图更新更迟钝。 | 处理更频繁：响应快，但 CPU 占用升高（低配虚拟机容易卡）。 |
| `throttle_scans: 1` | 抽帧：每 N 帧只处理 1 帧（1 = 全处理；同步建图里用得多，本项目用的是异步模式，一般保持 1）。 | 如 2：省一半算力，但信息丢失、匹配更容易失败。 | 无意义（最小就是 1）。 |
| `scan_buffer_size: 10` | 参与匹配/回环的扫描缓冲数量。 | 缓冲更多：匹配更稳、回环更容易找到；内存和计算增加。 | 缓冲更少：反应快，但匹配更容易“只见局部”，回环难闭合。 |

### 3.3 扫描匹配（决定地图“正不正”）

| 参数（本项目取值） | 作用 | 变大/开启 | 变小/关闭 |
| --- | --- | --- | --- |
| `use_scan_matching: true` | 是否用激光匹配来修正里程计位姿。**建图必需**。 | 开启：地图与物理世界对齐，是建好图的前提。 | 关闭：只能用里程计硬拼，走几米就会歪、重影。除非做对照实验，否则不要关。 |
| `use_scan_barycenter: true` | 扫描匹配时用“扫描重心”而不是原始扫描位姿。 | 开启：对稀疏/噪声扫描更稳。 | 关闭：更贴近原始数据，但个别情况下更容易抖。 |
| `correlation_search_space_dimension: 0.5` | 扫描匹配的搜索窗口大小（米）。 | 窗口大（1.0）：容忍更大误差，更容易匹配上；但计算变慢，也更容易匹配到错误位置。 | 窗口小（0.2）：算得快，但稍微走快一点就匹配失败，地图立刻歪。**重影时可以适当加大到 0.8 试试。** |
| `correlation_search_space_resolution: 0.01` | 搜索窗口的角分辨率/线性步长（米）。 | 步长粗：快，但精度低。 | 步长细：准，但算得慢。 |
| `correlation_search_space_smear_deviation: 0.1` | 相关性响应的“涂抹”程度，让匹配对角度误差更宽容。 | 更大：更宽容（不易失败），但定位精度下降。 | 更小：更“锐利”，精度高但脆弱。 |
| `distance_variance_penalty: 0.5` | 匹配结果偏离里程计越远，惩罚越大。 | 更信任里程计，地图不容易被拉歪，但纠正漂移的能力下降。 | 更信任激光，修正力度大，但激光有噪声时容易被带偏。 |
| `angle_variance_penalty: 1.0` | 同上，针对角度。 | 更信任里程计角度。 | 更信任激光角度，转弯时修正更积极。 |
| `link_match_minimum_response_fine: 0.1` / `link_scan_maximum_distance: 1.5` | 两帧之间“细匹配”的最低响应阈值 / 允许的最大距离。 | 阈值高：只接受非常确定的匹配，建图稳但容易被拒。 | 阈值低：更容易接受匹配，但可能接受错误匹配。 |

### 3.4 回环检测（决定地图“直不直”）

| 参数（本项目取值） | 作用 | 变大/开启 | 变小/关闭 |
| --- | --- | --- | --- |
| `do_loop_closing: true` | 是否开启回环检测：走回走过的地方时，把起点和终点“焊”在一起，消除累积误差。 | 开启：绕一圈回来，地图会被拉直；是建整洁地图的关键。 | 关闭：走越大圈，首尾错位越明显（典型表现：墙错开半米）。 |
| `loop_search_maximum_distance: 3.0` | 只有距离当前帧 3 m 内的历史扫描才考虑做回环。 | 搜索范围大（6~8 m）：更容易闭合；但可能“认错门”（对称走廊尤其危险），把地图拉歪。 | 范围小：安全，但可能永远找不到回环。 |
| `loop_search_space_dimension: 8.0` | 回环匹配的搜索窗口（米）。 | 窗口大：容忍更大漂移；计算慢、误闭环风险高。 | 窗口小：快，但累积误差太大时就闭不上了。 |
| `loop_search_space_resolution: 0.05` / `..._smear_deviation: 0.03` | 回环搜索的分辨率 / 涂抹程度。 | 分辨率大：快而粗。 | 分辨率小：准而慢。 |
| `loop_match_minimum_chain_size: 10` | 至少连续 10 帧都匹配得上，才认定回环。 | 要求更严：几乎不会误闭环，但小场景可能闭不上。 | 要求松：容易闭环，也更容易误闭环（地图突然“扭”一下）。 |
| `loop_match_minimum_response_coarse: 0.35` / `..._fine: 0.45` | 粗/细两阶段匹配的最低响应阈值。 | 阈值高：只接受高质量回环，安全但可能漏。 | 阈值低：容易闭环，可能误闭环。 |

### 3.5 激光范围与栅格化

| 参数（本项目取值） | 作用 | 变大会怎样 | 变小会怎样 |
| --- | --- | --- | --- |
| `max_laser_range: 8.0` | 参与建图的最大激光距离。本项目雷达量程正好是 **8.0 m**，所以填 8.0。 | 大于真实量程（如 10）：传感器最多也只给到 8.0 m，配置再大没有额外信息；若驱动在超量程时返回 `inf`/异常值，反而可能引入毛刺。 | 小于真实量程（如 5.0）：远处墙壁被丢弃，地图“缺墙”、房间不封闭，导航时全局规划可能从缺口穿墙。 |
| `min_laser_range: 0.10` | 参与建图的最小距离，与雷达最小量程 0.10 m 一致。 | 设太大（如 0.5）：车周围出现“盲环”，贴墙走时地图会有空洞。 | 设太小：可能把车体自身/地面反光当成障碍，车周围出现一圈脏点。 |
| `occupancy_threshold: 0.1` | 一个格子被“命中光束”占“穿过光束”的比例超过多少算障碍。 | 阈值高：更保守，矮障碍/噪点不容易画成墙。 | 阈值低：更敏感，噪点也容易变成障碍点。 |
| `min_pass_through: 2` | 至少 2 条光束穿过格子才认为该格是空闲。 | 更大：去噪更强，但细小障碍（桌腿）容易丢。 | 更小：更敏感，噪点更多。 |

### 3.6 坐标系、求解器与其他

| 参数（本项目取值） | 说明 |
| --- | --- |
| `odom_frame: odom` / `map_frame: map` / `base_frame: base_footprint` | 三个坐标系必须和 URDF、Gazebo 插件、Nav2 完全一致，否则 TF 查询直接失败。 |
| `scan_topic: /scan` | 激光话题，必须和雷达插件重映射出来的名字一致。 |
| `mode: mapping` | `mapping` = 建图；`localization` = 在已有位姿图上做定位（本项目定位用 AMCL，不用这个模式）。 |
| `solver_plugin: solver_plugins::CeresSolver` | 位姿图优化的后端求解器，默认即可。`ceres_linear_solver`、`ceres_preconditioner`、`ceres_trust_strategy` 等保持默认。 |
| `use_map_saver: true` | 启动 slam_toolbox 自带的保存服务 `/slam_toolbox/save_map`（本章仍推荐用 `map_saver_cli`，见第 5 章）。 |
| `enable_interactive_mode: true` | 允许在 RViz 里手动拖动位姿图节点（调试用）。答辩演示时不要乱动。 |
| `restamp_tf: false` | TF 时间戳是否用当前时间重打。仿真里保持 false。 |
| `transform_timeout: 0.3` / `tf_buffer_duration: 30.0` | TF 查询超时、TF 缓存时长（秒）。低配机器卡顿时可适当加大 `transform_timeout`。 |
| `debug_logging: false` | 调试日志开关，排错时可临时改 true。 |
| `stack_size_to_use: 40000000` | 保存/序列化大位姿图时用的线程栈大小，默认即可。 |

---

## 4. 操作流程：从零建一张地图

> 以下命令以 Ubuntu + ROS 2 Humble 为例，工作空间根目录用 `~/nav_ws` 代指（即包含 `src/`、`install/` 的那一层，请换成你的真实路径）。

### 4.0 前置检查

```bash
# 1) 确认已编译并 source 过工作空间
cd ~/nav_ws
colcon build --symlink-install
source install/setup.bash

# 2) 确认有没有这些包
ros2 pkg list | grep -E 'slam_toolbox|nav2_map_server|teleop_twist_keyboard|nav_bot_bringup'
```

如果 `teleop_twist_keyboard` 不存在：

```bash
sudo apt install ros-humble-teleop-twist-keyboard
```

### 4.1 启动建图模式

**终端 A**：

```bash
source ~/nav_ws/install/setup.bash
ros2 launch nav_bot_bringup bringup.launch.py mode:=mapping
```

这一条命令实际发生了：

| 时间 | 动作 |
| --- | --- |
| 立刻 | 启动 Gazebo（`nav_demo.world`）+ `robot_state_publisher` |
| 第 3 秒 | `spawn_entity.py` 把 `nav_bot` 放进 Gazebo 出生点 `(0.0, -1.0)`，朝向 `yaw=0` |
| 第 5 秒 | 启动 slam_toolbox（`/slam_toolbox`） |
| 第 6 秒 | 启动 RViz2 |

> 建图模式下**不会**启动 Nav2、`map_server`、`amcl`，也**不会**启动动态障碍物驱动（`dynamic_obstacle_driver` 只在 `mode:=navigation` 且 `use_dynamic_obstacle:=true` 时启动）。所以此时车没有任何避障能力，全靠你手动遥控。

启动后另开终端，确认关键东西都在：

```bash
ros2 node list | grep -E 'slam_toolbox|rviz2'
ros2 topic hz /scan                 # 应约 10 Hz
ros2 topic echo /map --once         # 能打印出一帧 OccupancyGrid
ros2 run tf2_ros tf2_echo map odom  # 能看到 map→odom 在持续变化
```

RViz 里把 **Fixed Frame** 设为 `map`，添加：

- `Map` 显示，Topic 选 `/map`；
- `LaserScan` 显示，Topic 选 `/scan`；
- `TF` 显示（可选，但排错很有用）。

> 【截图占位 05-1】RViz 中 `/map` 与 `/scan` 叠加的建图初始画面（答辩时补图）。

### 4.2 键盘遥控

**终端 B**：

```bash
source ~/nav_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

节点默认向 `/cmd_vel` 发 `geometry_msgs/msg/Twist`，Gazebo 的差速插件正好订阅 `/cmd_vel`，所以不需要任何 remap。

常用按键（不同版本按键类似，以终端打印的提示为准）：

| 按键 | 作用 |
| --- | --- |
| `i` | 前进 |
| `,` | 后退 |
| `j` / `l` | 左转 / 右转 |
| `k` | 立刻停车 |
| `u` / `o` | 左前 / 右前 |
| `m` / `.` | 左后 / 右后 |
| `q` / `z` | 整体最大速度 +10% / -10% |
| `w` / `x` | 只调最大线速度 |
| `e` / `c` | 只调最大角速度 |

建图时建议把最大线速度压到 **0.15~0.25 m/s**、角速度压到 **0.5 rad/s 左右**（用 `q/z`、`e/c` 调），并且**让终端 B 保持焦点**，否则按了没反应。

单独验证遥控链路：

```bash
ros2 topic echo /cmd_vel      # 按 i 时应该有 linear.x 输出
ros2 topic echo /odom         # 车动起来后 odom 位姿应变化
```

### 4.3 怎么走才能建出干净的地图

先看一眼场景（来自 [nav_demo.world](../src/nav_bot_gazebo/worlds/nav_demo.world) 的注释）：

- 12 m × 12 m 外墙，内部四个房间（左下、左上、右上）和一条中央走廊；
- 每个房间通过 **1.4 m 宽门洞**进出；
- 中央走廊有个半径 0.3 m 的圆柱障碍 `obstacle_pillar` 在 `(0.6, 3.6)`；
- 若干箱子/柜子；
- 右下开放区 `(2.6, -3.0)` 附近有个 `dynamic_obstacle` 模型——建图模式下没有驱动它，它是**静止**的，但会被雷达扫到。

推荐路线（逆时针一圈，最后回到起点闭合回环）：

1. 从出生点 `(0, -1)` 沿下方走廊向东走到右下方开放区，绕一圈；
2. 回到 `x≈2.8`，穿过 `y=0` 上的 1.4 m 门洞进入**右上房间**，绕半隔断墙走一圈；
3. 原路出来，沿中央走廊向西到 `x≈-1.5`，再向北，从 `(-2.8, 3)` 的门洞进入**左上房间**；
4. 出来沿 `x≈-1.5` 向南，从 `(-2.8, 0)` 的门洞进入**左下房间**；
5. 最后回到出生点 `(0, -1)`，让回环闭合。

> 路线不是死规定，关键是“**每个房间都进去、每个门洞都经过、最后回到起点**”。

具体驾驶技巧：

- **慢**：直行 0.15~0.25 m/s；过门洞再慢一点。速度一快，扫描匹配就容易失败，地图立刻歪。
- **转弯要“停-转-停”**：不要一边直行一边大角度转。先 `k` 停，再 `j/l` 慢慢转，转完停 1~2 秒让 slam 处理完再走。
- **贴右/居中**：走廊里尽量走中间，离墙 0.6~1.2 m，让 8 m 雷达充分看到两侧墙。
- **让雷达看到“拐角”**：进门前先让雷达扫到门框两侧，地图上的门洞才会闭合得干净。
- **原地旋转别太久**：SLAM 更依赖“位移”来判断运动，原地转圈对扫描匹配不友好；转一下就带点前进。
- **不要用车撞墙**：碰撞虽然不一定破坏里程计（本项目 `odometry_source=1` 用的是 Gazebo 世界真值），但会让雷达视野剧烈变化、匹配失败。
- **别在 `dynamic_obstacle` 附近反复停留**：虽然它静止，但如果你想和仓库自带的先验地图严格一致，那个位置在 SLAM 图里会多一个小方块（先验地图生成时会跳过名字以 `dynamic_` 开头的模型，见第 6 章）。
- **观察 RViz**：地图墙线应该是“一条细黑线”。一旦看到墙变成两条平行的黑线（重影）、或者门洞位置明显扭曲，**马上停下重新启动建图**，不要带上错误的地图继续走。

> 【截图占位 05-2】一圈走完后的完整地图（要求墙线单层、门洞清晰、无重影，答辩时补图）。

### 4.4 什么时候算“建完”

- 四个房间、走廊、所有门洞都在 RViz 里显示出来了；
- 墙线是**单层**的，没有明显错位；
- 最后回到了起点附近，地图首尾没有错开；
- 车所在的整个区域从“灰色未知”变成了“白色空闲”。

满足以上条件后，**保持建图程序不要关**（slam_toolbox 还在发布 `/map`），直接进入第 5 章保存地图。

---

## 5. 保存地图

### 5.1 用 `map_saver_cli` 保存

**终端 C**（此时终端 A 的建图程序必须还在运行）：

```bash
source ~/nav_ws/install/setup.bash
cd ~/nav_ws/src/nav_bot_bringup/maps
ros2 run nav2_map_server map_saver_cli -f nav_demo_map_slam
```

- `-f` 后面是**输出文件前缀**（不含扩展名），会生成 `nav_demo_map_slam.pgm` 和 `nav_demo_map_slam.yaml` 两个文件。
- 不写 `-f` 时默认保存到当前目录，文件名自动用 `map_<时间戳>`。
- 建议**另起一个名字**（如 `nav_demo_map_slam`），不要直接覆盖仓库自带的 `nav_demo_map` 真值地图，方便对比。

`map_saver_cli` 的完整参数：

```bash
ros2 run nav2_map_server map_saver_cli -h
```

| 参数 | 含义 | 默认 |
| --- | --- | --- |
| `-f <mapname>` | 输出文件前缀 | 自动用 `map_<时间戳>` |
| `-t <map_topic>` | 从哪个话题取地图 | `map`（即 `/map`） |
| `--occ <阈值>` | 障碍判定阈值（占用概率） | `0.65` |
| `--free <阈值>` | 空闲判定阈值（占用概率） | `0.25` |
| `--mode trinary/scale/raw` | 保存模式 | `trinary` |
| `--fmt pgm/png/bmp` | 图片格式 | `pgm` |
| `--ros-args ...` | ROS 2 重映射等参数，必须放最后 | — |

例：想换个阈值再存一份：

```bash
ros2 run nav2_map_server map_saver_cli -f nav_demo_map_slam_0196 --free 0.196 --occ 0.65
```

> 如果卡住不动，通常是 `/map` 没发布（slam_toolbox 没启动/已退出），或者 `use_sim_time` 不一致。可先 `ros2 topic echo /map --once` 确认。

### 5.2 生成的两个文件分别是什么

| 文件 | 内容 |
| --- | --- |
| `*.pgm` | 占用栅格图片：二进制灰度图，一格一个像素。 |
| `*.yaml` | 地图元数据：图片名、分辨率、原点、阈值、模式。`map_server` 靠它正确加载图片。 |

本仓库自带地图的 yaml（[nav_demo_map.yaml](../src/nav_bot_bringup/maps/nav_demo_map.yaml)）长这样：

```yaml
image: nav_demo_map.pgm
resolution: 0.05
origin: [-7.000, -7.000, 0.000]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
mode: trinary
```

### 5.3 yaml 每个字段的含义

| 字段 | 含义 | 本项目的值怎么来的 |
| --- | --- | --- |
| `image` | 图片文件名。相对路径是**相对 yaml 文件所在目录**解析的。 | 生成器和 `map_saver_cli` 都只写文件名，所以 pgm/yaml 必须放在同一目录。 |
| `resolution` | 分辨率，**米/像素**。0.05 = 每格 5 cm。 | 建图参数 `resolution: 0.05`；生成器 `--resolution 0.05`。 |
| `origin` | 地图**左下角像素**在 `map` 坐标系里的位置 `[x, y, yaw]`（米/弧度）。 | 生成器 `--bounds -7 7 -7 7`，所以左下角是 `(-7, -7)`，yaw 0。`map_saver_cli` 会写 SLAM 地图自己的原点（通常是 0 附近）。 |
| `negate` | 是否反色。`0` = 黑是障碍、白是空闲；`1` = 反过来。 | 两种生成方式都是 `0`。 |
| `occupied_thresh` | 占用概率大于该值的格子判为**障碍**（`100`）。 | 默认 `0.65`。 |
| `free_thresh` | 占用概率小于该值的格子判为**空闲**（`0`）。 | 自带地图是 `0.196`（原因见 5.5）；`map_saver_cli` 默认 `0.25`。 |
| `mode` | `trinary` = 三值（障碍/空闲/未知）；`scale` = 灰度保留连续代价（需透明通道，一般 png）；`raw` = 原样灰度。 | 都建议用 `trinary`，与 Nav2 代价地图最契合。 |

`map_server` 加载图片时的换算公式（`negate: 0` 时）：

```text
shade = 灰度值 / 255                 # 0=黑, 1=白
occ   = 1 - shade                    # 占用概率：越黑越接近 1
if occ > occupied_thresh  -> 100     # 障碍
elif occ < free_thresh    -> 0       # 空闲
else                      -> -1      # 未知
```

### 5.4 pgm 里 0 / 254 / 205 分别是什么

`map_saver_cli` 用 `trinary` 模式保存时，像素灰度是固定的三个值：

| 灰度 | 含义 | 换算成的占用概率 `occ = 1 - 灰度/255` |
| --- | --- | --- |
| `0`（纯黑） | 障碍 | `1.000` |
| `254`（接近纯白） | 空闲 | `0.004` |
| `205`（灰色） | 未知 | `≈ 0.196` |

`.pgm` 是 PGM 的 P5（二进制）格式，文件头类似：

```text
P5
280 280
255
<然后紧跟 280×280 个字节的像素数据>
```

本仓库自带的地图是 **280 × 280** 格：`14 m / 0.05 = 280`（世界是 12 m × 12 m，但地图范围取 ±7 m，多留了 1 m 边距）。

> 图像坐标的行 0 在**最上面**，对应世界坐标的最大 y；`map_server` 读入时会翻转到 ROS 的“行 0 在下方”约定。自己写脚本读写地图时一定要注意这个翻转。

### 5.5 阈值小知识：为什么自带地图用 `free_thresh: 0.196`？

这是很容易踩的一个细节：

- 未知格保存成灰度 `205`，它的占用概率约等于 `1 - 205/255 = 0.19608`；
- 如果 `free_thresh = 0.196`，判定条件是 `occ < 0.196`，而 `0.19608 < 0.196` **不成立**，所以 `205` 保持为**未知** ✅；
- 如果 `free_thresh = 0.25`（`map_saver_cli` 的默认值），`0.19608 < 0.25` **成立**，所以 `205` 会被判成**空闲**——重新加载后未知区域就“消失”了 ❌。

未知变空闲的后果：全局代价地图里 `track_unknown_space: true` 本来会把未知单独处理，`planner_server` 的 `allow_unknown: true` 才允许“谨慎穿过未知”；一旦未知被当成空闲，规划器就会理直气壮地穿墙/穿未建图区域。

所以：

- 仓库自带的真值地图故意用 `free_thresh: 0.196`；
- 如果你用 `map_saver_cli` 保存后希望保留未知区域，可以加 `--free 0.196`，或者保存后手动把 yaml 里的 `free_thresh` 改小一点再重新加载。

> 建图覆盖很完整、地图里几乎没有未知区域时，这个差异不明显；但只要地图有“边缘没扫到”的灰色区域，就值得注意。

### 5.6 验证保存的地图能加载

用刚保存的地图跑一次导航模式（先关掉建图的终端 A，避免话题冲突）：

```bash
ros2 launch nav_bot_bringup bringup.launch.py \
  map:=$HOME/nav_ws/src/nav_bot_bringup/maps/nav_demo_map_slam.yaml
```

然后在 RViz 里看 `Map` 显示是否和你建图时看到的一致；车是否出现在地图上正确的位置（出生点 `(0, -1)`）。

> 注意：导航模式的初始位姿来自 [nav2_params.yaml](../src/nav_bot_bringup/config/nav2_params.yaml) 里的 `amcl.initial_pose`（`x: 0.0, y: -1.0, yaw: 0.0`）。只要你建图时也是从默认出生点开始的，这个初始位姿就对得上；如果换了出生点，记得同时改 `initial_pose` 和 launch 的 `x/y/yaw`。

---

## 6. 本项目自带的先验地图是怎么来的

### 6.1 为什么需要“真值地图”

作业要求“先 SLAM 建图，再用 AMCL + Nav2 导航”。但如果每次演示都要手推车建一遍图，太慢，而且容易受操作影响（地图好不好看取决于你走得好不好）。

所以仓库额外提供了一份**和仿真世界完全一致**的先验地图：

- 让第一次跑导航就能直接成功，排除“图没建好”这个变量；
- 方便和真实 SLAM 的结果对比（考核点：地图整洁、无重影）；
- 体现“单一数据源”思想：**墙和障碍物只在 `.world` 文件里写一次**，地图由脚本解析 `world` 生成；改场景后重新跑脚本，地图永远和世界一致。

生成脚本就是 [tools/generate_map_from_world.py](../tools/generate_map_from_world.py)，输出仓库里的 `nav_demo_map.pgm` + `nav_demo_map.yaml`。

### 6.2 原理（五步）

```mermaid
flowchart TB
    W["nav_demo.world<br/>（SDF 文本）"] --> P["① 解析 XML<br/>遍历 model / collision / pose"]
    P --> G["② 取水平投影几何<br/>box → 矩形<br/>cylinder → 24 边形"]
    G --> R["③ 栅格化<br/>4× 超采样画多边形<br/>再 4×4 取最小降采样"]
    R --> F["④ 从出生点洪水填充<br/>能到达的格子 = 空闲(254)<br/>其他保持未知(205)"]
    F --> O["⑤ 写出 nav_demo_map.pgm + .yaml<br/>并打印 ASCII 预览/统计"]
```

1. **解析 world**：用 Python 的 `xml.etree.ElementTree` 遍历所有 `<model>`，跳过名字以 `dynamic_` 开头的模型（它们是会动的动态障碍物，不属于静态先验地图），再遍历每个模型下的 `<collision>`。
2. **提取二维轮廓**：只取碰撞几何（`<collision>`），因为渲染用的 `<visual>` 和碰撞体通常重复：
   - `box`：用 `size` 的 x、y 得到矩形四角；
   - `cylinder`：用半径生成一个 **24 边形**近似圆；
   - 读取模型的 `<pose>`（x, y, z, roll, pitch, yaw），只用 x、y、yaw 把轮廓旋转平移到世界坐标（z 方向丢弃——2D 雷达只关心水平投影）。
3. **栅格化**：地图范围由 `--bounds` 决定（默认 `-7 7 -7 7`），`--resolution 0.05` → 280 × 280 格。先画在 **4 倍超采样画布**（1120 × 1120）上让墙边更“硬”，再按 4 × 4 块**取最小值**降采样（块里只要有一个障碍像素，这一格就算障碍），于是墙线不会出现锯齿状半透明边。
4. **洪水填充标空闲**：从出生点 `--spawn 0.0 -1.0` 出发，在“非障碍”格子上做 4 连通洪水填充。**能走到**的格子标为空闲 `254`，走不到的保持未知 `205`。这正好模拟“在房间里走一圈建图”的效果——**墙外自然保持未知（灰色）**。
5. **写出文件**：保存灰度 PGM，并生成 yaml：`origin` 取 `--bounds` 的左下角 `[xmin, ymin, 0]`，`resolution` 用命令行参数，`occupied_thresh: 0.65`、`free_thresh: 0.196`、`mode: trinary`、`negate: 0`。最后在终端打印一张 ASCII 俯视图和 `free / occupied / unknown` 的格子统计，方便肉眼检查。

> 注意：脚本最后写 yaml 时调用 `write_map()`，`image:` 字段只写文件名（不含路径）；`origin` 用的是 `--bounds` 的 `xmin/ymin`，所以**改 bounds 就要同步检查地图能不能和世界对齐**。

### 6.3 命令行用法

在**仓库根目录**执行（Windows 下如果拿到 Linux/WSL 里跑，命令相同）：

```bash
python3 tools/generate_map_from_world.py \
  --world src/nav_bot_gazebo/worlds/nav_demo.world \
  --out   src/nav_bot_bringup/maps/nav_demo_map \
  --bounds -7 7 -7 7 --resolution 0.05 --spawn 0.0 -1.0
```

| 参数 | 含义 | 默认 |
| --- | --- | --- |
| `--world` | 输入 `.world` 文件路径（必填） | — |
| `--out` | 输出前缀（不含扩展名，必填） | — |
| `--bounds XMIN XMAX YMIN YMAX` | 地图覆盖的世界坐标范围 | `-7 7 -7 7` |
| `--resolution` | 分辨率（m/格） | `0.05` |
| `--spawn X Y` | 机器人出生点，也是洪水填充起点 | `0.0 -1.0` |

依赖：`numpy` 和 `Pillow`。ROS 2 环境一般自带（`python3-numpy`、`python3-pil`）；如果报 `ModuleNotFoundError`：

```bash
sudo apt install python3-numpy python3-pil
```

### 6.4 运行输出怎么读

脚本会依次打印：

1. 从 world 解析到的静态模型列表（`wall_left`、`obstacle_pillar`、……），括号里是该模型的几何体个数；
2. 一张 ASCII 俯视图（`#` 障碍、`.` 空闲、空白 未知），用来快速检查“房间布局对不对”；
3. 输出文件路径和尺寸（本仓库是 `280x280`）；
4. 统计 `free=... occupied=... unknown=...`。

如果报：

- `出生点 (x, y) 不在地图范围内` → 检查 `--spawn` 与 `--bounds`；
- `出生点 (x, y) 落在障碍物里` → 出生点撞到墙/障碍，换一个坐标（同时要保证和 launch 的 `x/y`、AMCL 的 `initial_pose` 一致）。

### 6.5 SLAM 建出的图和“真值地图”有什么不同

| 对比项 | 真值地图（脚本生成） | SLAM 地图（你开小车建的） |
| --- | --- | --- |
| 墙线 | 绝对笔直、单层 | 有激光噪声和匹配误差，可能略毛糙/轻微双层 |
| `dynamic_obstacle` | 被脚本跳过，不会出现 | 建图模式下它静止，**会被扫进地图**（右下 `(2.6, -3.0)` 附近一个小方块） |
| 未扫描区域 | 墙外保持未知（灰） | 你没走到的地方保持未知（灰） |
| 原点 | 固定 `[-7, -7, 0]` | 由 slam_toolbox 自己决定，通常接近 `0` |
| 用途 | 直接跑导航、做对照基准 | 证明你真的会建图（考核对象） |

> 答辩时可以这么说：“仓库里的先验地图是用 `tools/generate_map_from_world.py` 从同一个 world 文件生成的，保证和 Gazebo 场景严格一致；而 SLAM 建出的地图会包含激光噪声和动态障碍物的痕迹，两者对比可以直观看出建图质量。”

---

## 7. 常见坑：地图重影 / 歪斜 / 麻点

> 这一节按“现象 → 原因 → 解决”组织，答辩被问“地图为什么不干净”时可以直接照着回答。

### 7.1 现象：地图重影（同一面墙变成两层/双线）

| 原因 | 为什么会这样 | 解决办法 |
| --- | --- | --- |
| **走太快** | 两帧激光之间位移/转角太大，扫描匹配的搜索窗口（`correlation_search_space_dimension: 0.5`）覆盖不到真实位移，匹配失败，只能按里程计硬拼 → 误差累积。 | 降速到 0.15~0.25 m/s；实在要快就加大匹配搜索窗口，但优先降速。 |
| **转弯太快 / 边转边走** | 差速车转弯时轮子打滑，里程计角度误差大；激光又因为运动畸变对不上。 | “停-转-停”：先停车，慢转，停 1~2 秒再走。 |
| **`minimum_travel_distance` / `minimum_travel_heading` 太小** | 走一点点就插一帧，帧数暴增，每帧的微小误差不断累积；扫描匹配也更容易在局部“迷路”。 | 用 0.3~0.5 m、0.3~0.5 rad；本项目是 `0.4` / `0.35`，一般不用改小。 |
| **雷达噪声 / 动态障碍物** | 激光噪声、反光地面、会动的人/物被反复画到不同位置。 | 保持 `max_laser_range` 等于真实量程 8.0；`min_pass_through`、`occupancy_threshold` 保持默认；建图时清场，别在有动态障碍物的地方反复走。 |
| **回环没闭合** | 走了一大圈却没回到起点附近，最后的误差没机会被“拉直”。 | 路线一定要**闭环**，最后回到出生点；必要时检查 `do_loop_closing: true`、`loop_search_maximum_distance: 3.0` 是否太小。 |
| **角度初始化不对** | 如果 `odom→base` 的初始朝向和真实朝向不一致（比如改出生点 yaw 却没同步），一开始地图就是歪的，越走越歪。 | 出生点 `yaw` 默认 0，全项目保持一致（`bringup.launch.py` 的 `yaw:=0.0`、`amcl.initial_pose.yaw: 0.0`）；改一个就同步改其余。 |
| **TF / 仿真时间问题** | `use_sim_time` 不一致、TF 时间戳乱，导致查询到错误的位姿。 | 所有节点 `use_sim_time:=true`；用 `ros2 run tf2_ros tf2_echo map odom` 检查 TF 是否连续。 |
| **轮子打滑 / 撞墙** | 打滑让里程计失真，撞墙让雷达视野骤变。 | 慢速起步；不要用车顶墙；本项目 `odometry_source=1`（世界真值）能减少打滑影响，但真实机器人上必须靠 SLAM 纠正。 |

**重影最有效的处理顺序**：先降速 → 再确认回环闭合 → 再考虑把 `correlation_search_space_dimension` 从 0.5 加到 0.8、`minimum_travel_distance` 从 0.4 加到 0.5。

> 【截图占位 05-3】重影示例：一面墙被画成两条平行黑线（排错前后对比图，答辩时补图）。

### 7.2 现象：整张地图歪斜 / 与实际场景对不上

- **原因 1：初始朝向错了**。最常见：改了 Gazebo 出生点 `yaw`，但没改 AMCL 的 `initial_pose.yaw`（导航时对不上），或者建图时车一开始就顶着墙、雷达只看到一侧。
- **原因 2：扫描匹配连续失败**。走太快或场地特征太少（长直走廊），匹配失败后地图就一直跟着里程计漂。
- **原因 3：回环检测“认错门”**。场地四个房间长得像，`loop_match_minimum_response_coarse: 0.35` 偏松时可能把错误的门当成回环，地图会被突然拉扭一下。
- **解决**：重新从出生点建图；放慢速度；让每个房间门口的激光特征都扫清楚；必要时把 `loop_match_minimum_response_coarse` 调高（0.4~0.5）降低误闭环，或临时把 `do_loop_closing` 关掉看看是不是回环导致的；最后用真值地图 + AMCL 做最终导航，不拿歪掉的小车建图导航。

### 7.3 现象：地图边缘一圈毛刺 / 墙外出现散点

- `max_laser_range` 与真实量程不一致：填得比 8.0 大没有额外信息，还可能把超量程的异常返回当成障碍；填得比 8.0 小会丢掉远处墙。本项目雷达量程 8.0 m，参数就填 `8.0`。
- `min_laser_range` 太小：车体自身、地面反光被画成障碍点。本项目 `0.10` 与雷达最小量程一致。
- `occupancy_threshold`、`min_pass_through` 太小：噪点更容易被画成障碍。适当增大可以抑制毛刺。
- 玻璃/反光墙在仿真里不存在，但真机上会漏检——这是真机迁移时的常见问题。

### 7.4 现象：RViz 里地图不更新 / 根本看不到

- **Fixed Frame 不是 `map`**：右下角固定坐标系选错，地图不在视野里。
- **`/map` 的 QoS**：地图是 transient local（持久化）话题，RViz 里没加对话题就看不到；确认 Map 显示的 Topic 是 `/map`。
- **`map_update_interval: 2.0`**：本来就不是每帧更新，等 2 秒看一次属正常。
- **slam_toolbox 没起来**：`ros2 node list | grep slam`、看终端 A 是否有报错（多半是 TF 还不在或 `scan_topic` 名字不对）。
- **仿真暂停**：Gazebo 左侧 `pause` 没取消，`/clock` 不走，什么都不会更新。

### 7.5 现象：保存地图失败 / 保存后加载异常

- `map_saver_cli` 卡住：`/map` 没有发布（建图程序已退出）；或建图还在启动、`/map` 还没出第一帧。先 `ros2 topic echo /map --once` 确认。
- 保存到没有写权限的目录：`-f` 用绝对路径，或 `cd` 到有权限的目录。
- 加载后地图尺寸/位置不对：检查 yaml 的 `resolution`、`origin` 是否被手改坏；`image` 路径是否相对 yaml 正确。
- 加载后地图是黑白反的：`negate` 被改动（应为 0）。
- 加载后未知区域变空闲：见 5.5 的阈值问题。

### 7.6 现象：建图时键盘遥控没反应

- 终端 B 没 focus（按了没反应）——点一下终端再按；
- `teleop_twist_keyboard` 没装 → `sudo apt install ros-humble-teleop-twist-keyboard`；
- 遥操发的是 `/cmd_vel`，如果被 remap 到别的话题，Gazebo 差速插件收不到；默认不要加 remap；
- Gazebo 处于暂停状态，或仿真时间不走；
- 车速键被调到 0 附近（按 `q` 加回来）。

---

## 8. 验证命令清单（建图流程自查）

```bash
# 1) 节点是否都在
ros2 node list | grep -E 'slam_toolbox|rviz2|robot_state_publisher'

# 2) 关键话题是否存在、频率是否正常
ros2 topic list -t | grep -E '/scan|/odom|/map|/cmd_vel|/tf'
ros2 topic hz /scan              # 约 10 Hz
ros2 topic hz /odom              # 约 30 Hz（差速插件 update_rate）

# 3) 地图与 TF
ros2 topic echo /map --once
ros2 topic echo /map_metadata --once
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_footprint

# 4) 参数是否真的加载了
ros2 param list /slam_toolbox
ros2 param get /slam_toolbox resolution
ros2 param get /slam_toolbox minimum_travel_distance
ros2 param get /slam_toolbox do_loop_closing
ros2 param get /slam_toolbox max_laser_range

# 5) 保存后再检查文件
ls -lh ~/nav_ws/src/nav_bot_bringup/maps/
head -20 ~/nav_ws/src/nav_bot_bringup/maps/nav_demo_map_slam.yaml
```

| 想确认的事 | 命令 |
| --- | --- |
| 建图节点名 | `ros2 node list` → `/slam_toolbox` |
| 激光帧率 | `ros2 topic hz /scan` |
| 地图有没有在更新 | 连续两次 `ros2 topic echo /map --once` 比较 `header.stamp` |
| `map→odom` 是否在发布 | `ros2 run tf2_ros tf2_echo map odom` |
| 参数是否生效 | `ros2 param get /slam_toolbox <参数名>` |
| 保存的文件是否完整 | 看 `.pgm` 大小是否为 `280×280 + 15` 字节（78415 字节：280×280 像素 + 15 字节 PGM 文件头） |

---

## 9. 本章小结（答辩速记）

- **SLAM 输入**：`/scan` + TF `odom→base_footprint`；**输出**：TF `map→odom` + `/map`。
- **为什么是 map→odom**：让 `odom→base` 保持连续平滑，把会跳变的修正留在 `map→odom` 上（REP-105）。
- **slam_toolbox 在线异步**：激光进队列、后台做扫描匹配 + 位姿图优化 + 回环检测，按 `map_update_interval` 发 `/map`，按 `transform_publish_period` 发 TF。
- **建图质量三要素**：慢（走慢、转慢）、闭环（回到起点）、参数别乱调（`minimum_travel_distance: 0.4`、`minimum_travel_heading: 0.35`、`use_scan_matching: true`、`do_loop_closing: true`）。
- **保存**：`map_saver_cli -f <前缀>` 生成 `.pgm` + `.yaml`；`resolution`/`origin`/`occupied_thresh`/`free_thresh`/`negate`/`mode` 六个字段必须理解。
- **先验地图**：`tools/generate_map_from_world.py` 解析 world 的碰撞几何 → 栅格化 → 出生点洪水填充 → 输出 PGM/YAML，和 Gazebo 场景严格一致。
- **重影排查顺序**：降速 → 回环闭合 → 增大扫描匹配窗口 → 检查 TF/`use_sim_time` → 重新建图。

---

## 附：本项目实测 SLAM 建图结果

下面是在虚拟机里用 `mode:=mapping` + 程序化发送 `/cmd_vel` 走了一小圈后的 RViz 截图（绿色/白色为已知空闲，
黑色为占用，灰色为未知）：

![实测 SLAM 建图](assets/rviz_slam.png)

建图完成后用 `map_saver_cli` 保存，产物已收录进仓库：

- `src/nav_bot_bringup/maps/slam_built_map.pgm`（237×237，resolution 0.05）
- `src/nav_bot_bringup/maps/slam_built_map.yaml`（origin `[-5.92, -5.93, 0.0]`，由实际保存结果写入）

> 这是"只走了一小圈"的部分地图，用于证明 SLAM 链路可用；完整地图请按本章的遥控建图流程走遍全场。
