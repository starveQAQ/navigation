# 04 Gazebo 仿真环境

> 一句话简介：本章拆解 `nav_demo.world` 这个 12×12 m 的多房间场景、SDF 文件结构、`gazebo.launch.py` 的启动流程，以及两个最容易卡住人的坑——`params_file` 参数泄漏和无头/真值调试。

---

## 0. 本章要解决的问题

机器人模型（`03_机器人建模_URDF与TF.md`）只是“车本身”。要让车在一个“有墙、有门、有障碍物”的世界里跑起来，还需要：

1. 一个**世界文件**（`.world`，SDF 格式）描述场景与物理参数；
2. 一组**世界级 ROS 桥接插件**，让 Gazebo 和 ROS 2 能互相看见（`/clock`、生成模型、查询/改写模型状态）；
3. 一个**启动流程**，把 Gazebo 服务端、客户端、机器人状态发布、机器人生成按顺序拉起来；
4. 一套**调试手段**，尤其是“真值位姿”对比，用来定位“到底是定位错了还是车根本没动”。

本章对应的代码：

| 文件 | 作用 |
| --- | --- |
| `src/nav_bot_gazebo/worlds/nav_demo.world` | 场景：物理参数、光、地面、墙体、静态/动态障碍物、ROS 桥接插件 |
| `src/nav_bot_gazebo/launch/gazebo.launch.py` | 启动 Gazebo + 机器人（只负责仿真层，不碰 Nav2） |
| `src/nav_bot_bringup/launch/bringup.launch.py` | 上层一键启动（仿真 + SLAM/AMCL + Nav2 + RViz），本章只在 §3.7 和 §4 提到 |
| `tools/generate_map_from_world.py` | 从世界文件生成“真值地图”，保证地图与场景严格一致 |

> 运行环境：ROS 2 Humble + Gazebo Classic 11。以下命令默认在仓库/工作空间根目录执行，并已 `source /opt/ros/humble/setup.bash`、`source install/setup.bash`。

---

## 1. `nav_demo.world` 场景总览

### 1.1 场地与外墙：12 × 12 m

- **名义尺寸 12 m × 12 m**：四面外墙的**中心线**分别在 `x = ±6`、`y = ±6`；
- 墙厚 **0.2 m**、墙高 **1.0 m**（`<pose>` 的 z 写 0.5，长方体高 1.0，所以从 z=0 到 z=1.0，正好立在地面上）；
- 因此场地外轮廓是 12.2 × 12.2 m，**机器人可活动区域**是墙内侧面围出的：

```text
x ∈ [-5.9, 5.9]，y ∈ [-5.9, 5.9]    （约 11.8 × 11.8 m 的净空间）
```

外墙的四个 model：

| model | pose (x, y, z) | box size (x, y, z) | 位置 |
| --- | --- | --- | --- |
| `wall_left` | (-6, 0, 0.5) | 0.2 × 12.0 × 1.0 | 左外墙（x = -6） |
| `wall_right` | (6, 0, 0.5) | 0.2 × 12.0 × 1.0 | 右外墙（x = +6） |
| `wall_bottom` | (0, -6, 0.5) | 12.0 × 0.2 × 1.0 | 下外墙（y = -6） |
| `wall_top` | (0, 6, 0.5) | 12.0 × 0.2 × 1.0 | 上外墙（y = +6） |

所有墙都是 `<static>true</static>` 的静态模型，只参与碰撞和渲染，不参与动力学。

### 1.2 房间、门洞与走廊（精确坐标）

隔断墙一共 7 段，围出 **3 个带门洞的封闭房间 + 1 个右下开放区域**：

| model | pose (x, y, z) | box size (x, y, z) | 覆盖范围 |
| --- | --- | --- | --- |
| `wall_room_bl_vertical` | (-2, -3, 0.5) | 0.2 × 6.0 × 1.0 | x ∈ [-2.1, -1.9]，y ∈ [-6, 0] |
| `wall_room_bl_horizontal` | (-4.75, 0, 0.5) | 2.5 × 0.2 × 1.0 | x ∈ [-6, -3.5]，y ∈ [-0.1, 0.1] |
| `wall_room_tl_vertical` | (-2, 4.5, 0.5) | 0.2 × 3.0 × 1.0 | x ∈ [-2.1, -1.9]，y ∈ [3, 6] |
| `wall_room_tl_horizontal` | (-4.75, 3, 0.5) | 2.5 × 0.2 × 1.0 | x ∈ [-6, -3.5]，y ∈ [2.9, 3.1] |
| `wall_room_tr_vertical` | (2, 3, 0.5) | 0.2 × 6.0 × 1.0 | x ∈ [1.9, 2.1]，y ∈ [0, 6] |
| `wall_room_tr_horizontal` | (4.75, 0, 0.5) | 2.5 × 0.2 × 1.0 | x ∈ [3.5, 6]，y ∈ [-0.1, 0.1] |
| `wall_room_tr_divider` | (3.5, 4.5, 0.5) | 0.2 × 2.0 × 1.0 | x ∈ [3.4, 3.6]，y ∈ [3.5, 5.5]（右上房间内的半隔断） |

**三个 1.4 m 门洞**（都是“墙边到墙边”的净宽）：

| 门 | 所在墙 | 缺口范围 | 净宽 |
| --- | --- | --- | --- |
| 左下房间门 | `wall_room_bl_horizontal`（y = 0） | x ∈ [-3.5, -2.1] | 1.4 m |
| 左上房间门 | `wall_room_tl_horizontal`（y = 3） | x ∈ [-3.5, -2.1] | 1.4 m |
| 右上房间门 | `wall_room_tr_horizontal`（y = 0） | x ∈ [2.1, 3.5] | 1.4 m |

注意 `x = -2` 这条竖线并不是一整堵墙：它只在 `y ∈ [-6, 0]` 和 `y ∈ [3, 6]` 有墙；`y ∈ [0, 3]` 之间是一个 **3 m 宽的开口**，把“左中门厅”和中央走廊连通。所以左下、左上两个房间的门是“开在横向墙上的”，而它们右侧的连通是“竖向整段敞开”。

各区域的净空范围（便于规划时对照坐标）：

| 区域 | 范围 | 说明 |
| --- | --- | --- |
| 左下房间 L | x ∈ [-5.9, -2.1]，y ∈ [-5.9, -0.1] | 约 3.8 × 5.8 m，门在 y = 0 的北侧 |
| 左上房间 U | x ∈ [-5.9, -2.1]，y ∈ [3.1, 5.9] | 约 3.8 × 2.8 m，门在 y = 3 的南侧 |
| 右上房间 T | x ∈ [2.1, 5.9]，y ∈ [0.1, 5.9] | 约 3.8 × 5.8 m，门在 y = 0 的南侧；内部被半隔断切成两块，右侧那块要从隔断下方（y < 3.5）绕进去（隔断顶端到外墙只剩约 0.4 m，车过不去） |
| 右下开放区域 R | x ∈ [-1.9, 5.9]，y ∈ [-5.9, -0.1] | 没有门，和中央走廊连成一片 |
| 中央走廊/门厅 E | 走廊约 x ∈ [-1.9, 1.9]；左侧门厅 x ∈ [-5.9, -2.1]，y ∈ [0.1, 2.9] | 左中门厅通过 x = -2 的开口与走廊连通，同时连接左下、左上两个门 |

> 世界文件头部的注释把场景概括为“四个房间”，那是按功能区的说法；严格按墙体数，是 **3 个带门洞的封闭房间 + 1 个右下开放区域**。答辩时两种说法都行，但建议讲清楚这个区别。

### 1.3 俯视图（ASCII 示意图）

下图按墙体 `pose`/`size` 绘制，**不是严格比例尺**（横向约 5 字符/米、纵向约 2 行/米，视觉上接近方形），坐标以 §1.2 的表格为准。

```text
y=+6 |#############################################################|
     |#                   #                   #       #           #|
     |#       b4          #                   #       #           #|
     |#         U         #                   #       # T         #|
     |#                   #                   #       #           #|
     |#                   #            o      #       #           #|
y=+3 |#############d d d d#                   #                   #|
     |#                                       #                   #|
     |#                                       #            b2     #|
     |#                             E         #                   #|
     |#                                       #                   #|
     |#                                       #                   #|
y= 0 |#############d d d d#                   #d d d d#############|
     |#                   #                                       #|
     |#                   #         S                             #|
     |#         L         #                             R         #|
     |#                   #                                       #|
     |#                   #                                       #|
y=-3 |#        b1         #                      D                #|
     |#                   #                                       #|
     |#                   #                                       #|
     |#                   #                     b3                #|
     |#                   #                                       #|
     |#                   #                                       #|
y=-6 |#############################################################|
      +-------------------------------------------------------------+
        -6   -5   -4   -3   -2   -1   0    1    2    3    4    5    6
```

图例：

| 符号 | 含义 |
| --- | --- |
| `#` | 墙体（高 1.0 m，厚 0.2 m） |
| `d` | 1.4 m 门洞（不是模型，是墙的缺口） |
| `o` | 圆柱障碍 `obstacle_pillar`（r = 0.3 m，高 1.0 m，位置 0.6, 3.6） |
| `b1`~`b4` | 静态箱子（`obstacle_box_bl` / `obstacle_box_tr` / `obstacle_box_br` / `obstacle_box_tl`） |
| `D` | 动态障碍物 `dynamic_obstacle` 的起点（2.6, -3.0），沿 x 移动到 5.2 |
| `S` | 小车出生点 (0, -1)，朝 +x（yaw = 0） |
| `L / U / T / R / E` | 左下房间 / 左上房间 / 右上房间 / 右下开放区域 / 中央走廊与门厅 |

### 1.4 静态障碍物

| model | 形状 / 尺寸 | pose (x, y, z) | 摆放说明 |
| --- | --- | --- | --- |
| `obstacle_pillar` | cylinder，r = 0.3 m，高 1.0 m | (0.6, 3.6, 0.5) | 中央走廊北段，逼全局规划“绕柱” |
| `obstacle_box_bl` | box 0.5 × 0.5 × 0.6 m | (-4.2, -2.8, 0.3) | 左下房间内部 |
| `obstacle_box_tl` | box 0.5 × 0.5 × 0.6 m | (-4.5, 4.8, 0.3) | 左上房间内部 |
| `obstacle_box_tr` | box 0.6 × 0.4 × 0.8 m | (4.6, 2.0, 0.4) | 右上房间内部（半隔断下方） |
| `obstacle_box_br` | box 0.6 × 0.6 × 0.6 m | (2.5, -5.0, 0.3) | 右下开放区域 |

所有静态障碍物都写了 `<static>true</static>`。它们都有一个统一的“摆放技巧”：**`<pose>` 的 z 写成物体高度的一半**，这样物体底面正好落在 z = 0 的地面上：

```text
0.6 m 高的箱子   → z = 0.3
0.8 m 高的柜子   → z = 0.4
1.0 m 高的圆柱   → z = 0.5
1.0 m 高的墙     → z = 0.5
```

### 1.5 动态障碍物与它的“轨道”

```xml
<model name="dynamic_obstacle">
  <static>false</static>                        <!-- 动态：会参与物理、会被服务搬运 -->
  <pose>2.6 -3.0 0.3 0 0 0</pose>
  <link name="link">
    <inertial> mass=15.0, 惯量 0.45/0.45/0.80 </inertial>
    <collision> box 0.4 0.4 0.6 </collision>
    <visual>     box 0.4 0.4 0.6（红色） </visual>
  </link>
</model>
```

- 它**不是静态体**，有质量（15 kg）和惯量，会受重力、会被车撞；
- 但它不是靠轮子/电机运动，而是由 `nav_bot_patrol` 包里的 `dynamic_obstacle` 节点通过 **`/gazebo/set_entity_state` 服务**每 20 Hz 直接改写位姿，在 `y = -3.0` 这条线上沿 x 在 `[2.6, 5.2]` 之间往返（速度 0.35 m/s，见 `config/dynamic_obstacle.yaml`）；
- 因为它的名字以 `dynamic_` 开头，`tools/generate_map_from_world.py` 生成先验地图时会**跳过**它（它不是静态环境的一部分）；
- 世界文件里的初始 pose 恰好是往返线段的起点 (2.6, -3.0, 0.3)。

> 说明：它的惯性参数是手写近似值（按 15 kg、0.4×0.4×0.6 的箱子公式算应为 0.65/0.65/0.40 kg·m² 左右）。因为它主要靠服务直接改位姿，动力学细节对演示影响很小，这里不追求精确——如果以后要让它被车撞得“像真的”，可以按 `common.xacro` 的公式重算。

### 1.6 场景与地图的联动（单一数据源）

仓库里先验地图的生成方式是**从世界文件反推**，不是手画的：

```bash
# 在仓库根目录执行（命令与 tools/generate_map_from_world.py 的文档一致）
python3 tools/generate_map_from_world.py \
  --world src/nav_bot_gazebo/worlds/nav_demo.world \
  --out   src/nav_bot_bringup/maps/nav_demo_map \
  --bounds -7 7 -7 7 --resolution 0.05 --spawn 0.0 -1.0
```

输出：

| 文件 | 内容 |
| --- | --- |
| `nav_demo_map.pgm` | 280 × 280 的灰度占用栅格（`--bounds -7 7 -7 7`、`--resolution 0.05` → 14 m / 0.05 m/格 = 280 格） |
| `nav_demo_map.yaml` | `resolution: 0.05`、`origin: [-7.000, -7.000, 0.000]`、`mode: trinary` 等地图元信息 |

灰度约定（和 ROS `map_server` 的 trinary 模式一致）：

```text
0   = 障碍（墙体、静态障碍）
254 = 空闲（从出生点洪水填充能走到的区域）
205 = 未知（墙外、没填充到的区域，RViz 里显示成灰色）
```

脚本的实际行为（读代码得到，写报告时注意别写错）：

1. 遍历 `.world` 里所有 `<model>`，读它的 `<pose>`；
2. 只取 `<collision>` 里的几何体（`<visual>` 是给渲染的，和碰撞体重复）；
3. **box 只取 x/y 尺寸**画矩形，**cylinder 用 24 边形近似**（并忽略高度，因为 2D 雷达只看水平投影）；
4. **跳过名字以 `dynamic_` 开头的模型**，其余全部当成静态障碍；
5. 从出生点 `(0, -1)` 做 4 连通洪水填充，能走到的格子标为“空闲”，其余保持“未知”；
6. 墙体在 PGM 里会被栅格化成粗线，所以地图上的墙看起来比 0.2 m 厚一些（这是栅格分辨率和超采样策略导致的，属于正常现象）。

> 小提醒：世界文件注释说“会解析所有 `<static>true</static>` 的模型”，而脚本实际是按 **模型名前缀 `dynamic_`** 过滤的。本项目里两者结果一致；如果你以后加了不叫 `dynamic_*` 的可移动模型，记得同步改脚本，或者反过来按 `<static>` 过滤。

**为什么地图坐标和世界坐标能直接对上？**
地图 `origin` 是 `[-7, -7, 0]`，分辨率 0.05，PGM 第 (0,0) 像素对应世界坐标 (-7, -7)，所以 `map` 坐标系和 Gazebo 的 `world` 坐标系是**完全重合**的（没有旋转、没有偏移）。这是后面能用“Gazebo 真值位姿”直接对比“AMCL 估计位姿”的关键前提。

---

## 2. SDF 结构讲解

### 2.1 世界文件的骨架

```xml
<?xml version="1.0"?>
<sdf version="1.6">
  <world name="nav_demo">

    <physics ...>   </physics>     <!-- 物理引擎：步长、实时因子、ODE 求解器 -->
    <scene>         </scene>       <!-- 环境光、背景色、阴影 -->
    <include><uri>model://sun</uri></include>            <!-- 太阳光 -->
    <include><uri>model://ground_plane</uri></include>   <!-- 地面 -->

    <plugin ... />                  <!-- 世界级 ROS 桥接插件 -->
    <model name="wall_..."> ... </model>   <!-- 墙 -->
    <model name="obstacle_..."> ... </model> <!-- 障碍物 -->
    <model name="dynamic_obstacle"> ... </model>

  </world>
</sdf>
```

- `version="1.6"` 是**本世界文件声明的 SDFormat 版本**（Gazebo Classic 11 完全支持 1.6，这也是那个年代最常用的版本）；世界文件里用哪个版本，就要按那个版本的语法写；
- `<world name="nav_demo">` 是世界名，Gazebo 里显示的世界名就是它；`nav_bot_gazebo` 的 launch 会把这个文件作为 gzserver 的启动参数。

### 2.2 `<pose>` 的 6 个数字与 `<static>`

SDF 里 `<pose>` 的完整形式是：

```xml
<pose>x y z roll pitch yaw</pose>
```

| 分量 | 单位 | 含义 |
| --- | --- | --- |
| x, y, z | m | 平移 |
| roll | rad | 绕 x 轴旋转 |
| pitch | rad | 绕 y 轴旋转 |
| yaw | rad | 绕 z 轴旋转（平面朝左转，从上看逆时针为正） |

旋转组合方式与 URDF 一致：`R = Rz(yaw) · Ry(pitch) · Rx(roll)`。

`<pose>` 写在不同元素上，参考系也不同：

| 写在哪 | 相对于谁 |
| --- | --- |
| `<model><pose>` | **世界坐标系**（本项目的墙、障碍物都是直接给世界坐标） |
| `<link><pose>` | 模型的坐标系（本项目 link 都省略 pose，即和模型原点重合） |
| `<collision><pose>` / `<visual><pose>` | 所在 link 的坐标系（本项目省略，即几何中心在 link 原点） |

`<static>` 的含义：

| 取值 | 含义 | 适用 |
| --- | --- | --- |
| `<static>true</static>` | 静态模型：质量视为无穷大，**永远不动**，不参与动力学积分；可以完全不写 `<inertial>` | 墙、柱子、箱子、柜子 |
| `<static>false</static>`（默认） | 动态模型：参与重力、碰撞、摩擦，需要质量/惯量 | `dynamic_obstacle`（被服务搬运的障碍物） |

### 2.3 `<physics>`：物理引擎参数

```xml
<physics name="default_physics" default="true" type="ode">
  <max_step_size>0.001</max_step_size>
  <real_time_factor>1.0</real_time_factor>
  <real_time_update_rate>1000</real_time_update_rate>
  <ode>
    <solver>
      <type>quick</type>
      <iters>50</iters>
      <sor>1.3</sor>
    </solver>
  </ode>
</physics>
```

| 参数 | 含义 | 本项目值 | 怎么理解 |
| --- | --- | --- | --- |
| `type="ode"` | 物理引擎类型 | ODE | Gazebo Classic 的默认选择，适合这种简单刚体场景 |
| `max_step_size` | **一个物理步的时间长度**（仿真秒） | 0.001 s（1 ms） | 越小越精确、越稳，但越吃 CPU；0.001 是常用推荐值 |
| `real_time_update_rate` | 每**真实秒**希望执行的物理步数 | 1000 | 与步长配合：1000 × 0.001 = 1.0 仿真秒/真实秒 |
| `real_time_factor` | 目标实时因子（仿真时间 / 真实时间） | 1.0 | 1.0 = 希望实时。机器算不过来时实际值会低于 1，表现为“仿真变慢”，但物理步长不变，结果仍稳定 |
| `solver.type` | ODE 求解器类型 | `quick` | 迭代式快速求解器 |
| `solver.iters` | 迭代次数 | 50 | 越大越精确、越慢 |
| `solver.sor` | 逐次超松弛系数 | 1.3 | 影响迭代收敛速度，一般不用改 |

**一个容易混淆的点**：这里的 1000 Hz 是**物理积分频率**，不是传感器频率。雷达 10 Hz、IMU 100 Hz、差速插件 30 Hz 是各自在物理世界更新回调里**按自己的 update_rate 节流后发布**的，互不影响。

### 2.4 `<scene>`、太阳光与地面

```xml
<scene>
  <ambient>0.6 0.6 0.6 1</ambient>        <!-- 环境光（RGBA） -->
  <background>0.75 0.80 0.90 1</background> <!-- 背景色/天空色 -->
  <shadows>true</shadows>                  <!-- 是否开阴影 -->
</scene>

<include><uri>model://sun</uri></include>            <!-- 方向光 -->
<include><uri>model://ground_plane</uri></include>   <!-- 无限大平面，z=0 -->
```

- `scene` 决定 gzclient 里的观感（不参与物理）；
- `model://sun` 和 `model://ground_plane` 是 Gazebo 自带模型库里的模型，通过 `GAZEBO_MODEL_PATH` 找到（apt 安装 gazebo11 后默认就有）。如果 gzserver 报 “Unable to find model://sun”，检查 `GAZEBO_MODEL_PATH` 或有没有装 `gazebo11-common`；
- `ground_plane` 提供一个无限大的、摩擦系数默认的平地，高度 z = 0。所有墙体、障碍物的底面都是按“落在 z=0”摆放的，所以不会出现悬空/陷地。

### 2.5 `<collision>`、`<visual>`、`<material>`

```xml
<model name="obstacle_box_bl">
  <static>true</static>
  <pose>-4.2 -2.8 0.3 0 0 0</pose>
  <link name="link">
    <collision name="collision">
      <geometry><box><size>0.5 0.5 0.6</size></box></geometry>
    </collision>
    <visual name="visual">
      <geometry><box><size>0.5 0.5 0.6</size></box></geometry>
      <material>
        <ambient>0.45 0.30 0.18 1</ambient>
        <diffuse>0.55 0.38 0.22 1</diffuse>
      </material>
    </visual>
  </link>
</model>
```

| 元素 | 作用 | 注意 |
| --- | --- | --- |
| `<collision>` | 物理碰撞体：激光打上去会反射、车撞上去会被挡住 | 物理引擎只看 collision，不看 visual |
| `<visual>` | 渲染外形：gzclient 里看到的样子 | 和 collision 不一致时会出现“看着撞不到、实际被挡”或反之 |
| `<material>` | 渲染颜色：`ambient`（环境光下的颜色）+ `diffuse`（漫反射颜色），RGBA | 只影响外观，不影响物理 |

本项目的 collision 和 visual 用的是**同一个几何体**，所以不存在“长得一样但撞不上”的问题。墙体/障碍物都只有简单的 box/cylinder，物理计算很轻。

> 注意区分 **URDF 的 `<material name="body_blue">`**（RViz 用，颜色写在 `robot.urdf.xacro` 里）和 **SDF 的 `<material><ambient><diffuse>`**（Gazebo 渲染用）。世界文件里的模型只有 SDF 材质。

### 2.6 动态模型为什么必须写 `<inertial>`

`dynamic_obstacle` 是 `<static>false</static>`，所以它必须有质量/惯量，否则物理引擎会按默认值兜底，重力、碰撞反应都会不对。它写了：

```xml
<inertial>
  <mass>15.0</mass>
  <inertia>
    <ixx>0.45</ixx><ixy>0</ixy><ixz>0</ixz>
    <iyy>0.45</iyy><iyz>0</iyz>
    <izz>0.80</izz>
  </inertia>
</inertial>
```

这和 URDF 里 `<inertial>` 的物理意义完全相同（见 `03_机器人建模_URDF与TF.md` §1.5）。区别只是 SDF 写成 `<inertia>` 子元素的标量形式，而不是 URDF 的属性形式；并且 SDF 的 `<inertial>` 没有 `<origin>` 时默认质心在 link 原点。

> 再强调一次：**静态模型可以不写惯量，动态模型必须写**。本项目除了 `dynamic_obstacle` 以外的模型全是 static。

### 2.7 三个 ROS 桥接插件

世界末尾有三个 `<plugin>`：

```xml
<!-- 发布 /clock（仿真时间），所有 use_sim_time=true 的节点依赖它 -->
<plugin name="gazebo_ros_init" filename="libgazebo_ros_init.so"/>
<!-- 提供 /spawn_entity、/delete_entity 服务，用来生成/删除模型 -->
<plugin name="gazebo_ros_factory" filename="libgazebo_ros_factory.so"/>
<!-- 提供 /gazebo/get_entity_state、/gazebo/set_entity_state 服务 -->
<plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so"/>
```

它们的职责：

| 插件 | 职责 | 提供的接口 |
| --- | --- | --- |
| `libgazebo_ros_init.so` | 在 gzserver 里初始化 ROS 2 节点；发布 `/clock`；另外提供仿真重置/暂停服务 | `/clock`；`/reset_simulation`、`/reset_world`、`/pause_physics`、`/unpause_physics`（版本不同可能略有差异，用 `ros2 service list` 看实际名字） |
| `libgazebo_ros_factory.so` | 运行时往世界里插模型/删模型 | `/spawn_entity`（`gazebo_msgs/srv/SpawnEntity`）、`/delete_entity`、`/get_model_list` |
| `libgazebo_ros_state.so` | 查询/改写世界里任意实体的位姿与速度 | `/gazebo/get_entity_state`（`gazebo_msgs/srv/GetEntityState`）、`/gazebo/set_entity_state`（`gazebo_msgs/srv/SetEntityState`），以及 `model_states` / `link_states` 话题（服务命名空间见下方 ⚠②） |

这三个插件是“Gazebo 世界”和“ROS 2 系统”之间的桥：

```text
gazebo_ros_init    → 让 gzserver 里的 ROS 节点能起来、让所有节点有 /clock 可用
gazebo_ros_factory → 让 gazebo.launch.py 里的 spawn_entity.py 能把车“生成”进世界
gazebo_ros_state   → 让调试脚本能读真值位姿、让动态障碍物节点能搬运障碍物
```

#### ⚠ 代码现状提醒（两点，建议负责人确认/统一）

**① 插件类型：`<world><plugin>` 只加载 WorldPlugin。**
Gazebo Classic 把插件分成 `SystemPlugin` / `WorldPlugin` / `ModelPlugin` / `SensorPlugin` 等几类，写在 `<world>` 下的 `<plugin>` 只能按 **WorldPlugin** 加载。Humble 版 `gazebo_ros` 源码里：

| 插件 | 注册宏 | 能否从 world 加载 |
| --- | --- | --- |
| `gazebo_ros_init` | `GZ_REGISTER_SYSTEM_PLUGIN` | ❌ 不能（类型不匹配；启动日志可能出现 `attempting to load a plugin, but detected an incorrect plugin type` 一类报错，或被静默跳过） |
| `gazebo_ros_factory` | `GZ_REGISTER_SYSTEM_PLUGIN` | ❌ 不能 |
| `gazebo_ros_state` | `GZ_REGISTER_WORLD_PLUGIN` | ✅ 能，写在 world 里是正确的 |

那为什么本项目还能正常用 `/clock` 和 `/spawn_entity`？因为 `gazebo.launch.py` include 的 `gzserver.launch.py` **默认就会用 `-s` 加载这三个系统插件**（`init` / `factory` / `force_system` 三个 launch 参数默认都是 `true`）：

```text
gzserver nav_demo.world -s libgazebo_ros_init.so -s libgazebo_ros_factory.so -s libgazebo_ros_force_system.so
```

所以实际分工是：

- `/clock`、`/spawn_entity` 来自 **`gzserver.launch.py` 的 `-s` 加载**（world 里那两条声明没有生效）；
- `/gazebo/get_entity_state`、`/gazebo/set_entity_state` 来自 **world 里的 `gazebo_ros_state`**（这条是真正的 WorldPlugin，加载成功）。

如果想让世界文件更干净，可以把 world 里的 `gazebo_ros_init` 和 `gazebo_ros_factory` 两条删掉（功能不受影响），只保留 `gazebo_ros_state`；或者在 launch 里显式管理 `-s` 加载。**不要反过来**只保留 world 里的 init/factory——它们本来就不会被加载。

**② 服务命名空间：项目约定用 `/gazebo/...`，但默认会是根命名空间。**
`gazebo_ros_state` 插件创建服务时用的是**相对名**：

```cpp
create_service<GetEntityState>("get_entity_state", ...);
create_service<SetEntityState>("set_entity_state", ...);
```

而 world 里这段 `<plugin>` 没有写 ROS 命名空间，插件节点默认在根命名空间 `/` 下，所以按源码推断，真实服务名会是 **`/get_entity_state`、`/set_entity_state`**，而不是 `/gazebo/get_entity_state`、`/gazebo/set_entity_state`。

但项目里的 `nav_bot_patrol/dynamic_obstacle.py` 是按 `/gazebo/set_entity_state` 调用的；世界注释里也写的是 `/gazebo/...`。

两个改法二选一：

```xml
<!-- 改法 A：给插件加命名空间，让服务变成 /gazebo/get_entity_state 等 -->
<plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
  <ros>
    <namespace>/gazebo</namespace>
  </ros>
</plugin>
```

```python
# 改法 B：把 dynamic_obstacle.py（以及文档命令）里的服务名改成 /set_entity_state
self.client = self.create_client(SetEntityState, '/set_entity_state')
```

怎么确认实际名字：

```bash
ros2 service list | grep entity_state
```

本章 §5 的命令默认按 `/gazebo/...` 写；如果运行时 `ros2 service list` 显示的是根命名空间的名字，把命令里的 `/gazebo/` 前缀去掉即可（§5.2 也有提示）。在这一点统一之前，如果发现“动态障碍物不动、`ros2 service list` 里只有 `/set_entity_state`”，就属于这个命名不一致问题，而不是插件没加载。

---

## 3. 启动流程：`gazebo.launch.py`

### 3.1 它到底拉起了什么

```text
ros2 launch nav_bot_gazebo gazebo.launch.py
│
├─ [立即] Include gazebo_ros/gzserver.launch.py
│        └─ ExecuteProcess: gzserver <world> [-s libgazebo_ros_init.so ...]
│              ├─ 加载 nav_demo.world（physics / sun / ground_plane / 墙体 / 障碍物）
│              ├─ -s 加载的 init 插件发布 /clock
│              ├─ -s 加载的 factory 插件提供 /spawn_entity
│              └─ world 里的 state 插件提供 /gazebo/get|set_entity_state
│
├─ [立即, gui:=true] Include gazebo_ros/gzclient.launch.py
│        └─ ExecuteProcess: gzclient（3D 界面，连接 gzserver；gui:=false 时不启动）
│
├─ [立即] Node: robot_state_publisher
│        └─ 参数 robot_description = xacro 展开 robot.urdf.xacro（use_sim:=true）
│             把它发布成 /robot_description（transient local，晚到的订阅者也能收到）
│
└─ [3 秒后] TimerAction → Node: gazebo_ros/spawn_entity.py
         ├─ 订阅 /robot_description 拿到 URDF 字符串
         ├─ 等 /spawn_entity 服务可用（-timeout 60.0）
         ├─ 调 /spawn_entity（entity=nav_bot，位置 x y z，朝向 -Y yaw）
         └─ Gazebo 内部：URDF → SDF，生成 nav_bot 模型
               ├─ 差速插件开始订阅 /cmd_vel、发布 /odom 和 odom→base_footprint TF
               ├─ 关节状态插件开始发布 /joint_states
               ├─ 雷达开始发布 /scan
               └─ IMU 开始发布 /imu
```

### 3.2 gzserver 与 gzclient 的关系

| 进程 | 作用 | 是否必需 |
| --- | --- | --- |
| `gzserver` | 物理仿真 + 世界 + 世界级插件，**真正“算”的地方** | 必需 |
| `gzclient` | 3D 渲染界面，通过 Gazebo 自己的 transport 连接 gzserver，**不负责仿真** | 可选（`gui:=false` 时不开） |

- 两者不是父子进程，gzclient 只是“观察者”；关掉 gzclient 不影响物理、传感器、ROS 话题；
- 没有显示器 / 远程 SSH / WSL 场景下用 `gui:=false` 省资源（见 §5.1）；
- 也可以先启动无头仿真，之后再单独开一个 `gzclient` 连上去看（需要在有 `DISPLAY` 的环境）。

`gazebo.launch.py` 里 include gzserver 的写法是：

```python
gzserver = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')),
    launch_arguments={
        'world': world,        # 世界文件路径（默认 nav_demo.world）
        'verbose': verbose,    # gzserver 是否输出详细日志
        'pause': pause,        # 是否以暂停状态启动
    }.items())
```

而 `gzserver.launch.py` 内部会自动追加 `-s libgazebo_ros_init.so`、`-s libgazebo_ros_factory.so`（因为它的 `init`/`factory` 参数默认是 `true`）——这是 §2.7 里讲过的。

### 3.3 `robot_state_publisher` 与 xacro 展开

```python
robot_description = ParameterValue(
    Command(['xacro ', xacro_file, ' use_sim:=true']),
    value_type=str)

robot_state_publisher = Node(
    package='robot_state_publisher',
    executable='robot_state_publisher',
    name='robot_state_publisher',
    parameters=[{
        'robot_description': robot_description,
        'use_sim_time': use_sim_time,
    }])
```

- `xacro` 在启动时展开成**纯 URDF 字符串**，作为 `robot_description` 参数；
- `robot_state_publisher` 把它发布到 `/robot_description` 话题（QoS 是 transient local，所以晚启动的 `spawn_entity.py` 也能收到）；
- 同时它负责发布 TF：固定关节发 `/tf_static`，可动关节等 `/joint_states` 来了再发 `/tf`；
- `use_sim_time: true` 必须开：TF 的时间戳来自 Gazebo 仿真时间，不开会对不上（报 extrapolation 错误）。

> 这里 `use_sim:=true` 是写死的：`gazebo.launch.py` 只用于仿真，机器人一定带 Gazebo 插件。纯 RViz 展示请用 `display.launch.py`（默认 `use_sim:=false`）。

### 3.4 `spawn_entity.py`：把 URDF“塞”进 Gazebo

```python
spawn_entity = Node(
    package='gazebo_ros',
    executable='spawn_entity.py',
    arguments=[
        '-topic', 'robot_description',
        '-entity', entity,
        '-x', x, '-y', y, '-z', z, '-Y', yaw,
        '-timeout', '60.0',
    ])
spawn_after_delay = TimerAction(period=3.0, actions=[spawn_entity])
```

参数含义：

| 参数 | 含义 |
| --- | --- |
| `-topic robot_description` | 不从文件、不直接传 URDF 字符串，而是**订阅 `/robot_description` 话题**读 URDF（这是最常见的用法，配合 `robot_state_publisher` 正好） |
| `-entity <名字>` | 生成后的模型名，默认 `nav_bot`；后面 `/gazebo/get_entity_state` 就按这个名字查 |
| `-x -y -z` | 出生点世界坐标（默认 0.0、-1.0、0.05；z 抬高 5 cm 防止刚生成就穿地） |
| `-Y` | **大写 Y = yaw**（弧度）；小写 `-y` 是 y 坐标，别混。还有 `-P`/`-R` 对应 pitch/roll，本项目不用 |
| `-timeout 60.0` | 等 `/spawn_entity` 服务的最长时间（秒） |

`spawn_entity.py` 的完整流程：

```text
订阅 /robot_description  →  等 /spawn_entity 服务
→ 用 URDF 字符串调用 /spawn_entity（参数里带 x/y/z/yaw）
→ Gazebo 用 URDF→SDF 转换器生成模型，并把 URDF 里的 <gazebo> 插件挂上去
→ 成功打印：Successfully spawned entity [nav_bot]
→ 进程退出（所以 spawn 之后 ros2 node list 里看不到它）
```

默认出生点 `(0, -1, 0.05, yaw=0)` 正好是场景里的 `S` 点，也和 `nav2_params.yaml` 里 AMCL 的 `initial_pose: x=0.0, y=-1.0, yaw=0.0` 一致——**两处必须一致**，否则 AMCL 一开始就认为自己不在出生点。

### 3.5 为什么延迟 3 秒

```python
spawn_after_delay = TimerAction(period=3.0, actions=[spawn_entity])
```

延迟 3 秒是**显式的启动余量**，不是硬性协议：

1. **给 gzserver 留加载时间**：加载 `nav_demo.world`、初始化物理引擎、加载 `sun`/`ground_plane`/所有墙体、创建世界插件，这些都要时间；低配机器或第一次启动时更慢。`spawn_entity.py` 自己虽然会等 `/spawn_entity` 服务（`-timeout 60.0`），但把重量级初始化错开一点，启动更稳；
2. **保证 `/spawn_entity` 服务已经注册**：这个服务由 `libgazebo_ros_factory.so` 在 gzserver 里创建；gzserver 没起来，服务就不存在。`spawn_entity.py` 内部会等（最多 `-timeout` 秒），3 秒余量让“等”变成小概率事件；
3. **保证 `/robot_description` 已经发布**：`spawn_entity.py` 通过 `-topic robot_description` 读 URDF，如果话题上还没有数据，它会打印 `Waiting for entity xml on robot_description` 一直等；`robot_state_publisher` 用 transient local 发布，晚订阅也能收到，但早点发出来可以让 spawn 立刻进行，不必空转等待。

所以实际行为是：**`spawn_entity.py` 自己有完整的等待逻辑（等 XML、等服务），3 秒 TimerAction 只是给慢机器和世界加载留的额外余量**。如果机器很慢，可以调大；如果很快，可以调小。
判断标准是：**spawn 那行命令是否稳定成功、Gazebo 里是否稳定出现 nav_bot**。如果偶尔出现 `Service /spawn_entity unavailable` 或 `Entity [nav_bot] already exists`，优先把延迟调大、并检查上一次运行是否残留了 gzserver。

> 之后的等待都在上层 `bringup.launch.py` 里：SLAM 延迟 5 秒、导航栈延迟 6 秒、动态障碍物 8 秒、`mapping_nav` 模式的 Nav2 延迟 12 秒、巡检 16 秒（详见 §3.7）。3 秒 spawn 必须在这些之前完成。

### 3.6 启动后自检：应该看到什么

启动（带界面）：

```bash
ros2 launch nav_bot_gazebo gazebo.launch.py
```

另开一个终端，逐项确认：

```bash
# 1) 节点（名字来自插件/节点的 name 属性，具体以实际为准）
ros2 node list
#   一般能看到：
#   /gazebo                 （gazebo_ros_init 与 factory 共用的 ROS 节点）
#   /gazebo_ros_state       （world 里的 state 插件）
#   /robot_state_publisher
#   /diff_drive_controller  /joint_state_publisher  /lidar_controller  /imu_plugin
#   （后四个是 URDF 里 <plugin name="..."> 对应的 Gazebo 插件节点）
#   spawn_entity 节点生成完模型就退出了，所以看不到它

# 2) 话题
ros2 topic list
#   应有 /clock /cmd_vel /odom /joint_states /scan /imu /tf /tf_static /robot_description

# 3) 仿真时间在走
ros2 topic echo /clock --once         # rosgraph_msgs/msg/Clock，clock 字段在增长
ros2 topic hz /clock                  # 大约 10 Hz（gazebo_ros_init 默认发布频率）

# 4) 传感器
ros2 topic hz /scan                   # 约 10 Hz
ros2 topic echo /scan --once          # 看 frame_id 是否为 lidar_link
ros2 topic hz /imu                    # 约 100 Hz
ros2 topic echo /joint_states --once  # left/right 两个轮子关节

# 5) 服务和真值接口
ros2 service list | grep -E 'spawn_entity|entity_state|get_model_list'
ros2 service call /gazebo/get_entity_state gazebo_msgs/srv/GetEntityState \
  "{name: 'nav_bot', reference_frame: 'world'}"

# 6) 里程计 + TF
ros2 topic echo /odom --once
ros2 run tf2_ros tf2_echo odom base_footprint
```

如果 `/scan`、`/joint_states` 没有，说明机器人没 spawn 成功或插件没加载——先看启动终端里 gzserver/spawn_entity 的日志。

### 3.7 上层 `bringup.launch.py` 的时间编排

`bringup.launch.py` 在 `gazebo.launch.py` 之上又加了几层延迟（从仿真启动那一刻算）：

| 时间 | 动作 | 为什么 |
| --- | --- | --- |
| 0 s | `gazebo.launch.py`（内含 3 s 后 spawn 机器人） | 先立仿真环境 |
| 5 s | slam_toolbox（仅建图/建图导航模式） | 等 `/clock`、TF、`/scan` 稳定 |
| 6 s | Nav2（AMCL + 规划/控制等）+ RViz | 等机器人 spawn 并落地、TF 链建立、AMCL 初始位姿生效 |
| 8 s | 动态障碍物驱动节点 | 晚一点，避免影响 AMCL 初始收敛 |
| 12 s | `mapping_nav` 模式的 Nav2 | 要等 slam_toolbox 先发布第一张 `/map`（全局代价地图静态层要订阅） |
| 16 s | 巡检节点（`patrol:=true`） | 等导航栈完全激活 |

所以“为什么延迟 3 秒”和“为什么导航延迟 6 秒”是同一个道理：**分布式系统里没有全局时钟，只能靠时间余量和“等服务可用/等话题出现”的代码逻辑来保证顺序**。

---

## 4. 【重点坑】`params_file` 泄漏：launch 参数没有作用域

这个坑在 `gazebo.launch.py` 的注释里记录了（项目 Bug #1），现象非常容易让人误判为“Gazebo 坏了”。这里把它讲透。

### 4.1 现象

某次改动后，一键启动：

```bash
ros2 launch nav_bot_bringup bringup.launch.py
```

结果 gzserver 刚启动就死了，终端里出现类似（pid/时间因机器而异，这里只是示意格式）：

```text
[ERROR] [gzserver-1]: process has died [pid 12345, exit code 255,
         cmd 'gzserver .../nav_demo.world -s libgazebo_ros_init.so
              -s libgazebo_ros_factory.so -s libgazebo_ros_force_system.so
              --ros-args --params-file .../nav2_params.yaml --'].
```

关键线索在最后：**gzserver 的命令行里多出了 `--ros-args --params-file .../nav2_params.yaml`**。
Nav2 的参数文件被塞给了 gzserver，gzserver 在启动阶段退出（exit code 255）。

### 4.2 机制：launch 参数是一个“全局扁平字典”

ROS 2 launch 里，`DeclareLaunchArgument`、`SetLaunchConfiguration`、命令行 `foo:=bar` 最终都写进**同一个** `LaunchContext.launch_configurations` 字典：

```text
LaunchContext
└── launch_configurations = {
       'world': '...',
       'gui': 'true',
       'params_file': '.../nav2_params.yaml',   ← 谁都能看到
       ...
    }
```

这个字典有两个关键行为：

1. **include 不会新建作用域**。`IncludeLaunchDescription` 只是把被包含文件的 launch 描述拿到**同一个 context** 里执行；`launch_arguments` 的作用是：为你显式列出的每个 key 生成一个 `SetLaunchConfiguration`，**没列出的 key 不动**，继续用共享字典里现有的值。
2. **子文件的 `DeclareLaunchArgument` 只设默认值，不会覆盖已存在的值**。它的逻辑大致是：

```python
if name not in context.launch_configurations:
    context.launch_configurations[name] = default_value
```

（源码里就是这么写的：已存在就跳过默认值。）

把两条连起来，就得到了“泄漏”：

```text
上层 bringup.launch.py：
   DeclareLaunchArgument('params_file', default_value='.../nav2_params.yaml')
   → 字典里写入 params_file = nav2 路径

include gazebo.launch.py（没有传 params_file）
   include gzserver.launch.py（没有传 params_file）
        gzserver.launch.py 里：DeclareLaunchArgument('params_file', default_value='')
        → 字典里已经有 params_file 了，默认值 '' 被跳过
        → LaunchConfiguration('params_file') 解析成 .../nav2_params.yaml
        → gzserver 命令行被拼上 --ros-args --params-file .../nav2_params.yaml
```

**不是 gzserver 主动去“找” Nav2 参数，而是上层同名参数“漏”进了 include 的共享字典。** 在 ROS 1 时代不存在这个问题（ROS 1 的 `<include>` 参数是独立作用域的），所以从 ROS 1 转过来的同学很容易中招。

### 4.3 为什么 gzserver 会去加载 Nav2 的 yaml

本项目所用的 Humble 版 `gazebo_ros`（3.7.x）的 `gzserver.launch.py` 里有一个 `params_file` 参数，默认空字符串；**非空**时它会把这些参数拼到 gzserver 命令行上：

```text
--ros-args --params-file <params_file> --
```

它的用途是给 gzserver 进程里的 ROS 节点（`gazebo_ros_init` 等）传参数（例如 `/clock` 的发布频率）。而 `libgazebo_ros_init.so` 的 `Load(argc, argv)` 里会调用 `rclcpp::init(argc, argv)`——也就是说 gzserver 确实会解析这些 ROS 参数。

> 更早的 `gazebo_ros` 3.6.x 的 `gzserver.launch.py` 还没有这个 `params_file` 参数，所以这个坑只会在较新的 Humble 版本上出现——这也是为什么“同样的 launch 在别人机器上没事”这种问题特别难查。

Nav2 的 yaml 是按 `amcl:`、`planner_server:` 等 **Nav2 节点名**组织的，不是为 gzserver 里的 ROS 节点准备的。gzserver 在启动阶段加载/解析失败，直接退出（exit 255）。具体内部报错随版本会有差异，但**判据是固定的：终端里 `process has died` 那行 cmd 里出现了 `--params-file .../nav2_params.yaml`**。

### 4.4 本项目的修复：把参数改名成 `nav2_params_file`

修复非常直接：**从根上避免同名**。

- `bringup.launch.py`：
  ```python
  nav2_params_file = LaunchConfiguration('nav2_params_file')
  ...
  DeclareLaunchArgument(
      'nav2_params_file',
      default_value=os.path.join(pkg_bringup, 'config', 'nav2_params.yaml'),
      description='Nav2 参数文件')
  ```
- `navigation.launch.py`：同样用 `nav2_params_file` 接收，再交给 `RewrittenYaml`；
- include `navigation.launch.py` 时显式传：
  ```python
  launch_arguments={'map': ..., 'nav2_params_file': nav2_params_file, ...}.items()
  ```
- slam_toolbox 的参数也用了一个**语义明确**的名字 `slam_params_file`，并且 `mapping.launch.py` 显式传给 slam_toolbox 的 `online_async_launch.py`。

改名后，gzserver 的 `params_file` 永远保持为空，问题消失。

> 注意：`slam_params_file` 和 slam_toolbox 自己的 launch 参数同名是**故意的**——两边语义一致、而且显式传参，这种“同名”是正确的；危险的是“上层有、下层也有、但语义不同、又没有显式传参”的那种同名。

### 4.5 通用解法与排查清单

**三种解法（按推荐程度排序）：**

1. **命名前缀 + 显式传参（本项目采用）**
   上层参数按领域命名：`nav2_params_file`、`slam_params_file`、`world`、`gui`……
   include 时把要传的参数**显式列在 `launch_arguments` 里**，意图清楚、不依赖默认值。
2. **include 时显式覆盖**：如果不想改名，可以在 include 的时候把 `params_file` 显式传成空字符串：
   ```python
   launch_arguments={'world': world, 'params_file': ''}.items()
   ```
   缺点是：要在每一层 include 都记得传，容易漏。
3. **`GroupAction` 作用域隔离（重型方案）**：
   ```python
   from launch.actions import GroupAction
   sim = GroupAction(
       scoped=True,
       forwarding=False,          # 关键：不把父层配置带进组内
       launch_configurations={'world': world},  # 组内需要的配置重新给
       actions=[gazebo_include])
   ```
   说明：
   - `scoped=True, forwarding=True`（默认）只是“组内的修改不外泄”，**父层配置还是会带进来**，所以对“上层同名参数漏进来”**无效**；
   - 要清空继承必须 `forwarding=False`，但这样一来组内所有上层配置都没了，得把需要的值重新放进 `launch_configurations`；
   - 一般只用于确实需要隔离的模块，不要全项目到处用。

**排查步骤：**

```bash
# 1) 看崩溃行里 gzserver 的完整 cmd（有没有 --params-file / 值是什么）
ros2 launch nav_bot_bringup bringup.launch.py 2>&1 | grep -A 2 'process has died'

# 2) 绕开上层，单独启动仿真层，确认 Gazebo 本身没问题
ros2 launch nav_bot_gazebo gazebo.launch.py

# 3) 看顶层声明了哪些 launch 参数（以及默认值）
ros2 launch nav_bot_bringup bringup.launch.py --show-args

# 4) 搜索所有 launch 里同名的参数声明，人工比对语义
grep -rn "DeclareLaunchArgument(" src/nav_bot_*/launch/ | grep -o "'[a-z_]*'" | sort | uniq -c | sort -rn
```

在启动日志里找 `cmd 'gzserver ...'` 是最快的：**看到不该出现的参数，就是泄漏**。

### 4.6 同类风险清单

| 参数名 | 风险 | 本项目处理 |
| --- | --- | --- |
| `params_file` | gzserver 与 Nav2/其它 include 共用 | ✅ 改名为 `nav2_params_file` |
| `slam_params_file` | slam_toolbox 自己的参数 | ✅ 语义一致且显式传参，安全 |
| `use_sim_time` | 几乎每个 launch 都有 | ✅ 语义相同，且各层显式传参，安全 |
| `world` | gzserver、上层 bringup 都声明 | ✅ 上层显式传给 `gazebo.launch.py`，安全 |
| `gui` | `gazebo.launch.py` 与上层同名 | ✅ 显式传参，安全 |
| `x` / `y` / `yaw` | `gazebo.launch.py` 与上层同名 | ✅ 显式传参，安全 |
| `namespace` | Nav2 官方 launch 常用 | ⚠️ 以后加 namespace 时要显式传，别依赖默认 |
| `map` | Nav2 的 map_server 与上层 | ✅ 显式传参，安全 |

原则：**在顶层 launch 里用泛化名字（`params_file`、`config`、`namespace`）就要格外小心；同名要么显式传，要么改名。**

---

## 5. 无头运行与真值调试

### 5.1 无头运行 `gui:=false`

```bash
ros2 launch nav_bot_gazebo gazebo.launch.py gui:=false
# 或者在上层一键启动里关界面
ros2 launch nav_bot_bringup bringup.launch.py gui:=false
```

`gui:=false` 的效果：

- **不启动 `gzclient`**（3D 界面）；
- **gzserver 照常运行**：物理、传感器、插件、话题、TF 全都不受影响；
- 省 CPU/GPU，适合 WSL、远程 SSH、无显示器、CI 跑测试、只想看数据不看画面的场景。

注意事项：

- 没有 gzclient 就**看不到世界画面**，但不影响 RViz：RViz 订阅的是 ROS 话题（`/scan`、`/map`、TF），一样能看机器人和地图；
- 想看画面可以之后在**有 `DISPLAY` 的终端**里单独执行 `gzclient`（连接同一个 gzserver）；
- `verbose:=true` 可以打开 gzserver 的详细日志，排查加载世界/插件问题很有用：

```bash
ros2 launch nav_bot_gazebo gazebo.launch.py gui:=false verbose:=true
```

### 5.2 用 `/gazebo/get_entity_state` 对比真值位姿（排查定位问题的利器）

**为什么需要真值？**
导航出问题时，常见的“车不走/走歪/定位漂”其实是三个不同层面的问题：

1. Gazebo 里的车没动（插件/关节问题）；
2. 车动了，但里程计/AMCL 认为的位姿是错的（定位问题）；
3. 位姿对了，但规划/控制不听话（Nav2 参数问题）。

Gazebo 能直接告诉你第 1、2 层的“标准答案”：**模型在世界坐标系里的真实位姿**。

**查小车真值：**

```bash
ros2 service call /gazebo/get_entity_state gazebo_msgs/srv/GetEntityState \
  "{name: 'nav_bot', reference_frame: 'world'}"
```

返回的 `state` 里主要看：

| 字段 | 含义 |
| --- | --- |
| `state.pose.position` | 模型原点在世界坐标系下的位置（x, y, z） |
| `state.pose.orientation` | 模型姿态（四元数） |
| `state.twist` | 线速度/角速度 |
| `state.reference_frame` | 参考系（这里传的是 `world`） |
| `success` | 服务是否成功 |

注意：返回的是**模型原点**的位姿。URDF 里的 fixed 关节在生成 SDF 时会被合并，模型原点一般对应 `base_footprint`（贴地点），所以 **z 接近 0，而不是车体中心的 0.13 m**；比较位置误差时主要看 x/y。

**查动态障碍物真值（观察动态障碍物有没有在动）：**

```bash
ros2 service call /gazebo/get_entity_state gazebo_msgs/srv/GetEntityState \
  "{name: 'dynamic_obstacle', reference_frame: 'world'}"
```

多调用几次，应该看到 `position.x` 在 `2.6 ~ 5.2` 之间来回、`position.y ≈ -3.0`、`position.z ≈ 0.3`。

> 如果提示服务不存在，先 `ros2 service list | grep entity_state` 确认真实服务名——可能是 `/get_entity_state`（见 §2.7 的命名空间提醒），把命令里的 `/gazebo/` 去掉即可。

### 5.3 对比 AMCL 估计位姿，量化定位误差

**导航模式**下（`bringup.launch.py` 默认模式），可以同时拿到三份位姿：

```bash
# ① 真值（世界坐标系）
ros2 service call /gazebo/get_entity_state gazebo_msgs/srv/GetEntityState \
  "{name: 'nav_bot', reference_frame: 'world'}"

# ② AMCL 估计（map 坐标系），消息里直接有 pose 和协方差
ros2 topic echo /amcl_pose --once

# ③ AMCL 发布的 map→base_footprint TF（tf2_echo 会同时打印四元数和 RPY）
ros2 run tf2_ros tf2_echo map base_footprint

# ④ 里程计位姿（odom 坐标系）
ros2 run tf2_ros tf2_echo odom base_footprint
```

因为本项目的先验地图和世界坐标完全对齐（§1.6）、并且默认 `odometry_source=1`（差速插件说明见 `03_机器人建模_URDF与TF.md` §4.3），所以：

```text
map ↔ world：地图 origin = (-7, -7)、分辨率 0.05，使 map 坐标与 world 坐标重合
odom ↔ world：odometry_source=1 时插件把模型的“世界位姿”直接当里程计，
               所以 odom→base_footprint 的平移就是世界坐标
map→base_footprint：AMCL 融合后的估计位姿
```

定位误差就是：

```text
误差 ≈ | map→base_footprint 的 (x, y)  −  真值的 (x, y) |
```

**判定思路：**

| 现象 | 结论 | 下一步 |
| --- | --- | --- |
| 真值和 odom 基本一致，但和 map 差很多 | 里程计没问题，**AMCL 定位有问题** | 检查初始位姿（是否和出生点一致）、`/scan` 的 frame、地图是否有重影、`laser_max_range` 等 |
| 真值和 odom 本身就差很多（且 `odometry_source=1`） | **Gazebo/插件层有问题**（比如轮子轴向、joint 名） | 回到 `03_机器人建模_URDF与TF.md` §3 的自检 |
| 误差随时间单调增大 | 定位在漂（scan matching 没跟上/环境特征不足） | 看 AMCL 粒子云、检查地图质量 |
| 误差是一个固定偏移 | **初始位姿不对**（AMCL 以为车在别处） | 核对 `initial_pose` 与 `gazebo.launch.py` 的出生点 |
| 误差突然跳变 | 定位重定位/粒子发散 | 看 AMCL 日志、手动给 2D Pose Estimate |

更直观的方式：在 RViz 里同时显示 `map`、`/scan`、`ParticleCloud`（AMCL 粒子云）和机器人模型，看激光和地图墙是否贴合。

> 具体误差应控制在多少，视地图质量、行驶距离而定；本仿真使用“真值地图 + 真值里程计”时通常应保持在分米级以内。**具体实测数值请负责人补充**，本文不编造。

### 5.4 `/gazebo/set_entity_state`：改位姿的两种玩法

**玩法 A：直接手动搬动态障碍物**（先暂停动态驱动，否则 20 Hz 会覆盖你的操作）

```bash
# 暂停动态障碍物节点（它提供了自己的调试服务；节点名是 dynamic_obstacle_driver）
# 如果提示服务不存在，先 ros2 service list | grep set_enabled 看实际名字
ros2 service call /dynamic_obstacle_driver/set_enabled std_srvs/srv/SetBool "{data: false}"

# 把障碍物搬到指定位置
ros2 service call /gazebo/set_entity_state gazebo_msgs/srv/SetEntityState \
  "{state: {name: 'dynamic_obstacle',
            pose: {position: {x: 3.5, y: -3.0, z: 0.3},
                   orientation: {w: 1.0}},
            reference_frame: 'world'}}"

# 恢复运动
ros2 service call /dynamic_obstacle_driver/set_enabled std_srvs/srv/SetBool "{data: true}"
```

**玩法 B：把小车“瞬移”到某处做定位实验**

```bash
ros2 service call /gazebo/set_entity_state gazebo_msgs/srv/SetEntityState \
  "{state: {name: 'nav_bot',
            pose: {position: {x: 0.0, y: 1.0, z: 0.1},
                   orientation: {w: 1.0}},
            reference_frame: 'world'}}"
```

注意：

- 因为 `odometry_source=1`，瞬移后 `/odom` 会**直接跳变**（世界真值跟着变），AMCL 会经历一次“意外修正”；
- 瞬移后 AMCL 的估计可能暂时失配，可以在 RViz 里重新点 `2D Pose Estimate`，或者重启导航部分；
- 这个玩法常用于测试“AMCL 在初始位姿错误时能不能拉回来”。

### 5.5 其他常用调试命令

```bash
# 仿真时间与频率
ros2 topic echo /clock --once
ros2 topic hz /clock

# 传感器
ros2 topic hz /scan
ros2 topic echo /scan --once | head -n 20
ros2 topic hz /imu

# 底盘
ros2 topic hz /odom
ros2 topic echo /odom --once
ros2 topic echo /joint_states --once

# 进程与节点
ros2 node list
ros2 topic list
ros2 service list | grep -E 'spawn_entity|delete_entity|entity_state|get_model_list|reset_simulation|pause_physics'

# TF
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_monitor base_footprint map

# 给车一个前进速度（测试底盘能否动）
ros2 topic pub -r 10 -t 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}}"
```

---

## 6. 本章小结与参数速查

### 6.1 场景关键数字

| 项目 | 值 |
| --- | --- |
| 场地名义尺寸 | 12 × 12 m（外墙中心线 ±6 m） |
| 墙厚 / 墙高 | 0.2 m / 1.0 m |
| 净活动区域 | 约 11.8 × 11.8 m（x, y ∈ [-5.9, 5.9]） |
| 门洞净宽 | 3 个，都是 1.4 m |
| 房间 | 左下 L、左上 U、右上 T（各带门洞）+ 右下开放区域 R |
| 静态障碍物 | 1 个圆柱（r=0.3 m）+ 4 个箱子 |
| 动态障碍物 | 0.4×0.4×0.6 m、15 kg，y=-3.0，x 在 [2.6, 5.2] 往返，0.35 m/s |
| 出生点 | (0, -1)，yaw = 0；对应 AMCL `initial_pose` |
| 地图 | 280×280、0.05 m/格、origin = [-7, -7, 0]（map ≈ world） |

### 6.2 物理参数

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `max_step_size` | 0.001 s | 物理步长 |
| `real_time_update_rate` | 1000 | 目标每秒步数 |
| `real_time_factor` | 1.0 | 目标实时因子 |
| ODE 求解器 | quick / iters 50 / sor 1.3 | 简单场景足够 |

### 6.3 启动参数

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `world` | `nav_demo.world` | 世界文件 |
| `gui` | true | 是否启动 gzclient |
| `verbose` | false | gzserver 详细日志 |
| `pause` | false | 以暂停状态启动 |
| `x` / `y` / `z` | 0.0 / -1.0 / 0.05 | 出生点（略抬高防穿地） |
| `yaw` | 0.0 | 出生朝向（rad） |
| `entity` | `nav_bot` | Gazebo 中的模型名 |
| `use_sim_time` | true | 用仿真时间 |

### 6.4 世界级插件与服务

| 插件 | 加载方式 | 提供 |
| --- | --- | --- |
| `gazebo_ros_init` | `gzserver -s`（world 里声明类型不匹配） | `/clock`、reset/pause 服务 |
| `gazebo_ros_factory` | `gzserver -s`（world 里声明类型不匹配） | `/spawn_entity`、`/delete_entity`、`/get_model_list` |
| `gazebo_ros_state` | **world 里正确加载** | `/gazebo/get_entity_state`、`/gazebo/set_entity_state`（命名空间见 §2.7） |

### 6.5 三个“一句话答辩”

- **12×12 场景是怎么设计的？** —— 四面外墙围出场地，内部用隔断墙分出三个带 1.4 m 门洞的房间和一块开放区，中间放圆柱、房间放箱子，逼全局规划器“穿门 + 绕柱”，再用一个可被服务搬运的动态障碍物演示动态避障。
- **`gazebo.launch.py` 做了什么？** —— 用 `gzserver` 加载世界（世界级插件提供 `/clock`、生成/状态服务），按 `gui` 决定是否开 `gzclient`，启动 `robot_state_publisher` 发布 URDF 和 TF，3 秒后用 `spawn_entity.py` 从 `/robot_description` 读 URDF 并把机器人生成到世界。
- **`params_file` 那个坑是什么？** —— ROS 2 launch 的配置是全局扁平的，include 不隔离作用域；如果上层和 `gzserver.launch.py` 都声明了 `params_file`，上层的 Nav2 参数路径会漏进 gzserver 的命令行，导致 gzserver 带着 Nav2 yaml 启动并崩溃（exit 255）。本项目把上层参数改名为 `nav2_params_file` 规避。

---

## 7. 实测记录

> 以下内容需要实际运行后截图或录屏，本文不编造结果：

- [ ] gzclient 中 `nav_demo.world` 的完整俯视/斜视角截图，标注房间和障碍物；
- [ ] 无头模式（`gui:=false`）+ RViz 的对比截图（证明无头不影响话题/TF）；
- [ ] `ros2 service call /gazebo/get_entity_state ...` 的实际返回截图（含真值 x/y/z）；
- [ ] Gazebo 真值 vs AMCL `/amcl_pose` vs `tf2_echo map base_footprint` 的对比截图/表格（定位误差实测数值）；
- [ ] 动态障碍物往返运动的录屏（以及 `/gazebo/get_entity_state` 连点两次的 x 变化）；
- [ ] `params_file` 泄漏时的真实崩溃终端日志截图（含完整 gzserver cmd 行）；
- [ ] 修复后 `nav2_params_file` 正常启动的日志截图。

### 7.1 实测验证结果（本项目环境：Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11，VMware 虚拟机）

| 项目 | 实测结果 |
| --- | --- |
| Gazebo 启动 | `gzserver` 正常运行，`/clock` 有数据（虚拟机上约 10 Hz） |
| 机器人生成 | `spawn_entity.py` 输出 `Successfully spawned entity [nav_bot]` |
| 激光雷达 | `/scan` 10 Hz，`frame_id: lidar_link`，量程 0.1~8 m |
| 里程计 | `/odom` 与 `/gazebo/get_entity_state` 真值一致（`odometry_source=1` 时） |
| 能动性测试 | `/cmd_vel` 发 0.3 m/s，3 秒前进约 2.35 m ✓ |
| 动态障碍物 | `/gazebo/set_entity_state` 驱动，6 秒内 x 从 3.965 → 3.765 ✓ |

> 注意：world 里的 `libgazebo_ros_init.so` / `libgazebo_ros_factory.so` 在 Humble 中是 SystemPlugin，
> 通过 `<world><plugin>` 加载无效，`/clock`、`/spawn_entity` 实际由 `gzserver.launch.py` 的
> `-s` 参数加载；本项目 world 只保留真正生效的 `gazebo_ros_state`（并显式设置 `/gazebo` 命名空间）。
