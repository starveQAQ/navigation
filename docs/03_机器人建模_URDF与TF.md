# 03 机器人建模：URDF 与 TF

> 一句话简介：本章把 `nav_bot` 的建模代码逐文件拆开——讲清每个 link/joint 的作用、轮子关节那个“轴向被 rpy 转飞”的经典坑、Gazebo 插件的参数含义，以及整台车最终长成的一棵 TF 树。

---

## 0. 先建全局印象

本章讲的是“机器人自己”这一块：**形状、质量、关节、传感器、TF 树**。
仿真环境（世界文件、启动流程）在 `04_Gazebo仿真环境.md` 里讲，两者配合起来才是一台能在 Gazebo 里跑的车。

### 0.1 文件分工

所有文件都在 `src/nav_bot_description/` 下：

| 文件 | 作用 |
| --- | --- |
| `urdf/robot.urdf.xacro` | **总装入口**：声明参数（尺寸/质量/颜色）、`include` 其它文件、用 `use_sim` 开关决定是否加载 Gazebo 插件 |
| `urdf/common.xacro` | 可复用的**惯量计算宏**（长方体 / 圆柱 / 球） |
| `urdf/chassis.xacro` | 车体骨架：`base_footprint`、`base_link`、两个驱动轮、前后万向轮 |
| `urdf/sensors.xacro` | 传感器安装位置：`lidar_link`、`imu_link` |
| `urdf/gazebo.xacro` | 只在仿真时展开的 Gazebo 配置：摩擦系数、差速驱动插件、关节状态插件、雷达、IMU |
| `launch/display.launch.py` | 不启动 Gazebo，只用 RViz 检查模型 |
| `rviz/display.rviz` | `display.launch.py` 用的 RViz 配置（Fixed Frame 是 `base_footprint`） |

包含关系（箭头表示 `xacro:include`）：

```text
robot.urdf.xacro            ← 总装入口（尺寸参数都在这里）
├── common.xacro            ← 惯量宏
├── chassis.xacro           ← base_footprint / base_link / 轮子 / 万向轮
├── sensors.xacro           ← lidar_link / imu_link
└── gazebo.xacro            ← 仅当 use_sim=true 时 include
```

### 0.2 两条贯穿全章的约定

1. **坐标系遵循 REP-103**：`x` 朝前、`y` 朝左、`z` 朝上，单位是米、弧度。
2. **单一数据源**：车体、轮子、雷达的尺寸只在 `robot.urdf.xacro` 的 `<xacro:property>` 里写一次，其它文件全部引用变量。改尺寸只改一处，派生坐标和惯量会自动跟着变。

> 前提：以下命令都假设你已经在 Ubuntu（ROS 2 Humble + Gazebo Classic 11）里把仓库 `nav2_homework` 当作 colcon 工作空间根目录，且执行过 `source /opt/ros/humble/setup.bash` 和 `source install/setup.bash`。

---

## 1. URDF 基础概念扫盲

URDF（Unified Robot Description Format）本质是一个 XML：**用一棵树描述机器人**。
树上的节点叫 link，边叫 joint。除此之外它几乎什么都不管——不管传感器怎么工作、不管控制器怎么接，那些都是插件的事。

### 1.1 link：一个刚体（或一个纯坐标系）

一个 link 可以带四种信息，但都不是必须的：

| 标签 | 给谁用 | 不写的后果 |
| --- | --- | --- |
| `<visual>` | RViz / Gazebo 的**渲染** | RViz 里看不见这个零件 |
| `<collision>` | 物理引擎的**碰撞体** | Gazebo 里机器人会穿墙、轮子不接地 |
| `<inertial>` | 物理引擎的**质量与惯量** | Gazebo 会用默认值兜底（常见是 1 kg + 单位惯量），行为完全不对 |
| link 自身 | TF 里的一个**坐标系** | 每个 link 名就是一个 TF frame 名，被插件和导航栈按名字引用 |

`<visual>` 和 `<collision>` 里可以再写 `<origin>`（几何体相对 link 坐标系的位置/旋转）、`<geometry>`（`box` / `cylinder` / `sphere` / `mesh`）和 `<material>`（只有 visual 才用）。

> 本项目的 `base_footprint` 就是一个“什么都没有”的 link：没有几何体、没有惯量，只贡献一个坐标系。这是标准做法，不是写漏了。

### 1.2 joint：把两个 link 连起来

```xml
<joint name="xxx_joint" type="fixed|continuous|revolute|prismatic|...">
  <parent link="父 link"/>
  <child link="子 link"/>
  <origin xyz="..." rpy="..."/>   <!-- 子坐标系在父坐标系里的位姿（零位时） -->
  <axis xyz="..."/>               <!-- 转动/移动轴，写在关节坐标系里 -->
  <limit effort="..." velocity="..."/>  <!-- 力/速度限制 -->
  <dynamics damping="..." friction="..."/> <!-- 阻尼/摩擦 -->
</joint>
```

常见 joint 类型：

| type | 含义 | 本项目用在哪 |
| --- | --- | --- |
| `fixed` | 焊死，两个 link 之间没有相对运动 | `base_joint`、`lidar_joint`、`imu_joint`、前后万向轮 |
| `continuous` | 转动副，**角度无上下限**，可以一直转 | `left_wheel_joint`、`right_wheel_joint` |
| `revolute` | 转动副，有上下限 | 未使用 |
| `prismatic` | 移动副（滑轨） | 未使用 |
| `floating` / `planar` | 自由 6 自由度 / 平面 3 自由度 | 未使用 |

几个容易忽略的点：

- `limit` 里 `effort` 是**最大力矩（N·m，转动关节）**，`velocity` 是**最大角速度（rad/s）**。`continuous` 关节也必须写这两个（URDF 规范要求），只是不用写 `lower`/`upper`。
- `dynamics` 的 `damping` 相当于轴承阻尼，能让轮子停下来时不至于因为数值噪声一直转；`friction` 是静摩擦。
- **名字很重要**：插件、TF、导航参数都是按名字引用的。`left_wheel_joint` / `right_wheel_joint` 必须和差速插件里的 `<left_joint>` / `<right_joint>` 完全一致；`base_footprint` / `lidar_link` 必须和 Nav2、AMCL、雷达插件里的 frame 名完全一致。

### 1.3 origin 与 rpy：坐标系怎么摆

URDF 里几乎每个元素都能写 `<origin>`：**xyz 是平移（米），rpy 是旋转（弧度）**。

`rpy` 的含义是“固定轴滚转-俯仰-偏航”：

```text
先绕 x 轴转 roll，再绕 y 轴转 pitch，最后绕 z 轴转 yaw，
最终旋转矩阵 R = Rz(yaw) · Ry(pitch) · Rx(roll)
```

例子：`rpy="0 0 1.5708"`（绕 z 转 +90°，即从上看逆时针 90°）作用在子坐标系上：

```text
子坐标系的 x 轴 → 父坐标系的 +y 方向
子坐标系的 y 轴 → 父坐标系的 -x 方向
子坐标系的 z 轴 → 父坐标系的 +z 方向（不变）
```

不同位置出现的 `<origin>` 含义不一样，别混：

| 出现位置 | 含义 |
| --- | --- |
| `<joint><origin>` | **子 link 坐标系**在父 link 坐标系里的位姿（零位时） |
| `<link><visual><origin>` | 几何体相对该 link 坐标系的位姿 |
| `<link><collision><origin>` | 同上，只不过服务于碰撞 |
| `<link><inertial><origin>` | **质心**相对 link 坐标系的位姿（`rpy` 一般不用） |

### 1.4 axis：写在哪个坐标系里（本章重点的前置知识）

`<axis>` 是单位向量，**写在“关节坐标系”里**；零位时关节坐标系和子 link 坐标系重合。

也就是说，`axis` **不是**父坐标系里的方向。想把它换算到父坐标系，要乘上关节 origin 的旋转：

```text
axis_父 = R(origin.rpy) · axis_子
```

还有一个容易踩坑的默认值：**不写 `<axis>` 时默认是 `(1, 0, 0)`（绕 x 轴）**。本项目的轮子如果漏写 axis，就会变成绕 x 轴转，同样会出问题。

正方向遵循右手定则：绕 `+axis` 正向转，角度为正。

### 1.5 为什么仿真里必须写惯量

#### 1.5.1 物理原因

RViz 只是画图，**没有惯性也能显示得很好**；但 Gazebo 是物理引擎，每个动态刚体都要参加牛顿-欧拉方程：

```text
平动：F = m·a            → 需要质量 m
转动：τ = I·α            → 需要 3×3 惯量张量 I
```

`<inertial>` 就是给物理引擎提供这两样东西：

- `<mass value="3.0"/>`：质量，单位 kg；
- `<origin>`：质心相对 link 坐标系的位置；
- `<inertia ixx ixy ixz iyy iyz izz/>`：相对质心的惯量张量，单位 kg·m²。

不写或写错会怎样：

1. **缺失 inertial**：Gazebo Classic 会按默认值兜底（常见是 1 kg + 单位惯量），3 kg 的车实际跑成 1 kg，加/减速、碰撞、翻车判断全都不对。
2. **惯量写成 0 或非正定**：物理求解器直接失败，常见报错 `mass matrix is not positive definite`，表现为机器人抖成筛子、翻车、甚至位置变成 NaN。
3. **惯量数值不对**：轮子惯量写得太大 → 起步肉、速度跟不上；车体惯量太小 → 一给轮子力矩车就“弹”；质心位置写错 → 加速/刹车时车头翘起甚至翻车。
4. **和几何不匹配**：几何体转了方向但惯量没转（见 §3.7），转起来会“发飘”。

> 一句话：**可视化和 TF 只需要 link/joint，物理仿真额外需要惯量**。所以“只做 RViz 展示”时容易一直不写惯量，等到接 Gazebo 才暴露问题。

#### 1.5.2 三个必备公式

本项目只用了三种基本几何体，惯量都有解析公式（原点在几何中心、坐标轴与 bodyframe 对齐）：

**长方体**（边长 x、y、z，质量 m）：

```text
Ixx = m·(y² + z²) / 12
Iyy = m·(x² + z²) / 12
Izz = m·(x² + y²) / 12
ixy = ixz = iyz = 0
```

**圆柱体**（半径 r、高 h，**圆柱轴沿 z 轴**，质量 m）：

```text
Ixx = Iyy = m·(3r² + h²) / 12
Izz = m·r² / 2
```

**球体**（半径 r，质量 m）：

```text
Ixx = Iyy = Izz = 2·m·r² / 5
```

> ⚠️ 圆柱公式的“轴沿 z”非常重要：本项目驱动轮就是靠这一点，让“几何轴”和“转动轴”合成同一根轴（§3 详细讲）。

#### 1.5.3 `common.xacro` 里的宏怎么用

`common.xacro` 把上面三个公式写成了 xacro 宏，用的时候只给质量和尺寸，惯量自动算：

```xml
<!-- 长方体：mass + 三个边长 -->
<xacro:box_inertial mass="${base_mass}" x="${base_len}" y="${base_width}" z="${base_height}"/>

<!-- 圆柱：mass + 半径 + 长度（轴沿 z） -->
<xacro:cylinder_inertial mass="${wheel_mass}" radius="${wheel_radius}" length="${wheel_width}"/>

<!-- 球：mass + 半径 -->
<xacro:sphere_inertial mass="${caster_mass}" radius="${caster_radius}"/>
```

宏展开后大致长这样（以车体为例）：

```xml
<inertial>
  <mass value="3.0"/>
  <origin xyz="0 0 0" rpy="0 0 0"/>   <!-- 质心就在 link 原点 -->
  <inertia ixx="..." ixy="0.0" ixz="0.0"
           iyy="..." iyz="0.0"
           izz="..."/>
</inertial>
```

宏的写法在 `common.xacro` 里，参数分别是 `mass x y z`、`mass radius length`、`mass radius`。
**改尺寸不用再手算惯量**，这就是把它单独抽成一个文件的意义。

#### 1.5.4 代入本项目尺寸算一遍（帮助理解，不是实测数据）

车体 `base_link`：m = 3.0 kg，x = 0.42 m，y = 0.32 m，z = 0.14 m。

```text
Ixx = 3.0 × (0.32² + 0.14²) / 12 = 3.0 × 0.1220 / 12 ≈ 0.0305 kg·m²
Iyy = 3.0 × (0.42² + 0.14²) / 12 = 3.0 × 0.1960 / 12 ≈ 0.0490 kg·m²
Izz = 3.0 × (0.42² + 0.32²) / 12 = 3.0 × 0.2788 / 12 ≈ 0.0697 kg·m²
```

驱动轮：m = 0.25 kg，r = 0.06 m，h = 0.03 m（圆柱轴沿子 link 的 z 轴）。

```text
Ixx = Iyy = 0.25 × (3×0.06² + 0.03²) / 12 = 0.25 × 0.0117 / 12 ≈ 2.44e-4 kg·m²
Izz      = 0.25 × 0.06² / 2            = 4.50e-4 kg·m²   ← 自转轴的惯量
```

> 这些数字是**公式代入算出来的**，不是实测值；实际运行时由 xacro 自动展开，不用手抄。

### 1.6 xacro 速成（本项目用到的部分）

xacro 是“带变量和宏的 URDF 生成器”，普通 XML 加上 `xmlns:xacro` 就能用：

| 语法 | 作用 | 本项目例子 |
| --- | --- | --- |
| `<xacro:arg name="..." default="..."/>` | 声明命令行参数 | `use_sim`，默认 `true` |
| `<xacro:property name="..." value="..."/>` | 定义变量（尺寸、质量、颜色等） | `base_len = 0.42` |
| `${表达式}` | 在属性值里做计算 | `${wheel_radius + base_height / 2.0}` |
| `<xacro:macro name="..." params="...">` | 定义可复用片段 | 惯量宏、轮子宏 |
| `<xacro:include filename="..."/>` | 引入子文件 | `$(find nav_bot_description)/urdf/...` |
| `<xacro:if value="${...}">` | 条件展开 | `use_sim` 为真才 include `gazebo.xacro` |

`$(find nav_bot_description)` 依赖 ament 包索引，所以**先编译并 source 工作空间**，否则 xacro 会报找不到包。
`use_sim` 有两个来源，容易混淆：

- `robot.urdf.xacro` 里自己的 xacro 参数 `use_sim` **默认是 `true`**；
- `display.launch.py` 的 launch 参数 `use_sim` **默认是 `false`**，然后通过 `xacro ... use_sim:=false` 覆盖掉默认值。

所以直接 `xacro` 展开会带 Gazebo 标签；用 `display.launch.py` 默认启动则不带。

---

## 2. 本项目机器人逐文件讲解

### 2.1 `robot.urdf.xacro`：总装入口

它做四件事：

1. 声明 `use_sim` 开关（true：带 Gazebo 插件；false：纯 RViz 展示）；
2. 定义所有尺寸、质量、颜色参数（单一数据源）；
3. 用尺寸推导几个关键坐标；
4. 依次 include 子文件，按 `use_sim` 决定是否 include `gazebo.xacro`。

#### 2.1.1 尺寸与质量参数一览

| 变量 | 值 | 含义 |
| --- | --- | --- |
| `base_len` | 0.42 m | 车体长（x 方向） |
| `base_width` | 0.32 m | 车体宽（y 方向） |
| `base_height` | 0.14 m | 车体高（z 方向） |
| `base_mass` | 3.0 kg | 车体质量（不含轮子/传感器） |
| `wheel_radius` | 0.06 m | 驱动轮半径 |
| `wheel_width` | 0.03 m | 驱动轮厚度 |
| `wheel_mass` | 0.25 kg | 单个驱动轮质量 |
| `wheel_separation` | 0.36 m | 轮距（左右轮中心距） |
| `wheel_offset_x` | 0.0 m | 轮轴相对车体中心的 x 偏移（居中） |
| `caster_radius` | 0.025 m | 万向轮半径 |
| `caster_mass` | 0.05 kg | 单个万向轮质量 |
| `caster_offset_x` | 0.15 m | 前/后万向轮相对车体中心的 x 偏移 |
| `lidar_radius` | 0.04 m | 雷达半径 |
| `lidar_height` | 0.05 m | 雷达高度 |
| `lidar_mass` | 0.12 kg | 雷达质量 |
| `imu_mass` | 0.01 kg | IMU 质量 |

派生坐标：

| 变量 | 公式 | 值 | 含义 |
| --- | --- | --- | --- |
| `base_link_z` | `wheel_radius + base_height / 2` | 0.06 + 0.07 = **0.13 m** | 车体几何中心离地高度 |
| `lidar_bottom_z` | `base_link_z + base_height / 2` | 0.13 + 0.07 = **0.20 m** | 雷达底面（= 车体顶面）高度 |
| `lidar` 扫描平面 | `lidar_bottom_z + lidar_height / 2` | 0.20 + 0.025 = **0.225 m** | 雷达中心高度，也就是 LaserScan 的参考平面 |
| `imu_z` | `base_link_z + 0.03` | **0.16 m** | IMU 中心高度（藏在车体内） |

> 整机总质量 ≈ 3.0（车体）+ 2×0.25（驱动轮）+ 2×0.05（万向轮）+ 0.12（雷达）+ 0.01（IMU）= **3.73 kg**。
> 注意 `base_mass = 3.0 kg` 只指车体那个长方体，不是整机。

#### 2.1.2 材质（颜色）

| 材质名 | rgba | 用在哪 |
| --- | --- | --- |
| `body_blue` | 0.12 0.35 0.72 1.0 | 车体 |
| `wheel_black` | 0.05 0.05 0.05 1.0 | 驱动轮 |
| `caster_grey` | 0.60 0.60 0.60 1.0 | 万向轮 |
| `lidar_red` | 0.85 0.10 0.10 1.0 | 雷达 |
| `imu_green` | 0.10 0.65 0.25 1.0 | IMU |

这些是 **URDF 材质**，主要给 RViz 用；Gazebo 里显示成什么颜色由 `gazebo.xacro` 里的 `<material>Gazebo/...` 决定（见 §4.2）。

### 2.2 `common.xacro`：惯量宏

见 §1.5.3，这里不重复。它的 `<inertial><origin>` 全部写成 `xyz="0 0 0"`，前提是**每个 link 坐标系都放在几何中心**——本项目的 link 全是这么放的，所以宏可以直接复用。

### 2.3 `chassis.xacro`：车体 + 轮子

#### 2.3.1 为什么要有 `base_footprint`

`base_footprint` 是一个**没有几何体的 link**，位置在机器人“贴地投影点”（地面上、z = 0）。它的作用：

1. **2D 导航需要一个地面参考点**。Nav2 / AMCL / 代价地图只关心机器人在平面上的位姿 `(x, y, yaw)`；把“脚踩在地上的点”单独做成一帧，导航代码就不用关心车体离地多高。
2. **车体中心 `base_link` 在 z = 0.13 m**。如果直接拿 `base_link` 当导航基准，AMCL 输出的位姿会带着 0.13 m 的高度，姿态里混入 3D 信息，和 2D 地图对齐时容易出现不必要的麻烦。
3. **代价地图的 footprint 是画在 `base_footprint` 平面上的多边形**（见 §5.7），和 z 无关。
4. **约定俗成**：TurtleBot 等经典差速车都是 `base_footprint → base_link` 的结构，Nav2 的 `robot_base_frame` 默认就是 `base_footprint`，参数里到处都是这个名字。
5. **物理上不会多出一个刚体**：`base_footprint` 没有几何/惯量；URDF→SDF 时 Gazebo 会把 fixed 关节合并（lumping），把 `base_link` 的质量并入根 link。所以多一个空 link 既不会凭空多出 1 kg，也不会丢质量。

对应到参数文件（`nav2_params.yaml`）：

- AMCL：`base_frame_id: "base_footprint"`
- 局部/全局代价地图：`robot_base_frame: base_footprint`
- 差速插件：`<robot_base_frame>base_footprint</robot_base_frame>`
- 行为树/巡检：`robot_base_frame: base_footprint`

它们必须和 URDF 里的 link 名一模一样。

#### 2.3.2 `base_link`：车体本体

```xml
<link name="base_link">
  <visual>   <box size="0.42 0.32 0.14"/>  <material name="body_blue"/> </visual>
  <collision><box size="0.42 0.32 0.14"/></collision>
  <xacro:box_inertial mass="3.0" x="0.42" y="0.32" z="0.14"/>
</link>
```

- 几何体是一个 `0.42 × 0.32 × 0.14` m 的长方体；
- 它的坐标系原点就在**长方体几何中心**，所以 visual / collision 的 origin 都是 `0 0 0`；
- 质量 3.0 kg，惯量由 `box_inertial` 宏算（§1.5.4）。

#### 2.3.3 `base_joint`：把车体架到 Footprint 上

```xml
<joint name="base_joint" type="fixed">
  <parent link="base_footprint"/>
  <child link="base_link"/>
  <origin xyz="0 0 0.13" rpy="0 0 0"/>
</joint>
```

含义：`base_link` 的原点在 `base_footprint` 正上方 0.13 m 处（= `base_link_z`）。
这一段是固定关节，`robot_state_publisher` 会把它发到 `/tf_static`，频率不随时间变化。

#### 2.3.4 驱动轮：一个宏生成左右轮

`chassis.xacro` 用 `drive_wheel(name, y_offset)` 宏生成两个轮子：

- 左轮：`name="left"`，`y_offset = wheel_separation/2 = +0.18`
- 右轮：`name="right"`，`y_offset = -wheel_separation/2 = -0.18`

（REP-103 里 `+y` 是左边，所以左轮在 `+y`。）

每个轮子生成：

| 元素 | 内容 |
| --- | --- |
| `left_wheel_link` / `right_wheel_link` | 圆柱 visual：`radius=0.06`、`length=0.03`；同样尺寸的 collision；惯量用 `cylinder_inertial(0.25, 0.06, 0.03)` |
| `left_wheel_joint` / `right_wheel_joint` | `type="continuous"`，父 `base_link`，子 wheel link；`origin xyz="0 ±0.18 -0.07"`，`rpy="-1.5708 0 0"`；`axis="0 0 1"`；`limit effort=20 velocity=40`；`dynamics damping=0.05 friction=0.0` |

几个数字的来历：

```text
轮子中心离地高度 = 轮半径 = 0.06 m
base_link 中心离地  = 0.13 m
所以关节 origin.z = 0.06 - 0.13 = -0.07 m          ← 让轮子最低点正好落在地面 z=0
轮距 0.36 m → 左右轮 y 偏移 ±0.18 m                 ← 和插件 wheel_separation 一致
```

再核对一下几何：

- 轮子内侧面 `y = 0.18 - 0.03/2 = 0.165 m`，车体半宽 `0.16 m`，两者差 5 mm，**不会互相穿模**；
- 轮子最低点 `z = 0.13 + (-0.07) - 0.06 = 0`，正好贴地。

`limit velocity="40"` 是 40 rad/s，轮子线速度上限 40 × 0.06 = 2.4 m/s，远大于 Nav2 里 `max_vel_x: 0.35`（对应 ≈ 5.83 rad/s），所以**不是瓶颈**；
`limit effort="20"` 与差速插件的 `<max_wheel_torque>20.0</max_wheel_torque>` 一致（插件会把关节的 fmax 设成这个值）。

#### 2.3.5 万向轮：用低摩擦小球模拟

前后各一个，`caster_wheel(name, x_offset)` 宏生成：

| 元素 | 内容 |
| --- | --- |
| `front_caster_link` / `rear_caster_link` | 球 visual/collision：`radius=0.025`；惯量用 `sphere_inertial(0.05, 0.025)` |
| `front_caster_joint` / `rear_caster_joint` | `type="fixed"`，origin `xyz="±0.15 0 -0.105"` |

- `caster_offset_x = 0.15`：前万向轮在 `+x`、后万向轮在 `-x`，左右居中；
- `origin.z = caster_radius - base_link_z = 0.025 - 0.13 = -0.105`，同样保证球最低点贴地；
- 万向轮是**固定的球**，不会真的转向，所以 Gazebo 里必须把它的摩擦系数调得接近 0（`mu1 = mu2 = 0.005`，见 §4.2），让它能在地上“滑动”，否则前后两个球会像刹车一样拖住车。

### 2.4 `sensors.xacro`：雷达与 IMU

#### 2.4.1 `lidar_link`：扫描平面在 0.225 m

```xml
<link name="lidar_link">
  <visual>   <cylinder radius="0.04" length="0.05"/> <material name="lidar_red"/> </visual>
  <collision><cylinder radius="0.04" length="0.05"/></collision>
  <xacro:cylinder_inertial mass="0.12" radius="0.04" length="0.05"/>
</link>

<joint name="lidar_joint" type="fixed">
  <parent link="base_link"/>
  <child link="lidar_link"/>
  <origin xyz="0 0 0.095" rpy="0 0 0"/>
</joint>
```

推导（和 `robot.urdf.xacro` 里的派生量对应）：

```text
雷达底面高度 lidar_bottom_z = 0.13 + 0.14/2 = 0.20 m  （正好是车体顶面）
雷达中心高度 = 0.20 + 0.05/2 = 0.225 m                （= 扫描平面）
关节 origin.z = 0.225 - 0.13 = 0.095 m
```

要点：

- **`lidar_link` 的坐标系原点就是传感器数据的参考系**，也就是 LaserScan 的 `frame_id` 和扫描平面高度（0.225 m）；
- `lidar_link` 与 `base_link` 姿态相同（无旋转），所以激光角度 0 对应车头正前方 `+x`；
- 雷达装得高一点，不容易被自己的轮子/车体挡住。

#### 2.4.2 `imu_link`：藏进车体

```xml
<link name="imu_link">
  <visual>   <box size="0.03 0.03 0.01"/> <material name="imu_green"/> </visual>
  <collision><box size="0.03 0.03 0.01"/></collision>
  <xacro:box_inertial mass="0.01" x="0.03" y="0.03" z="0.01"/>
</link>

<joint name="imu_joint" type="fixed">
  <parent link="base_link"/>
  <child link="imu_link"/>
  <origin xyz="0 0 0.03" rpy="0 0 0"/>
</joint>
```

IMU 中心高度 = 0.13 + 0.03 = 0.16 m，在车体内部。`imu_link` 与 `base_link` 姿态一致，所以 IMU 的 x/y/z 就是车体的前/左/上。

> 本项目 Nav2 只用了激光 + 里程计做定位，IMU 主要是“传感器配齐 + 可以演示 /imu 话题”，没有接 `robot_localization` 之类的融合。

### 2.5 全车 link / joint 一览

**Link：**

| link | 几何 | 质量 | 世界坐标位置（机器人出生在原点时） |
| --- | --- | --- | --- |
| `base_footprint` | 无（纯坐标系） | 无 | z = 0（地面投影点） |
| `base_link` | box 0.42×0.32×0.14 | 3.0 kg | z = 0.13 |
| `left_wheel_link` | cylinder r=0.06, h=0.03 | 0.25 kg | (0, +0.18, 0.06) |
| `right_wheel_link` | cylinder r=0.06, h=0.03 | 0.25 kg | (0, -0.18, 0.06) |
| `front_caster_link` | sphere r=0.025 | 0.05 kg | (+0.15, 0, 0.025) |
| `rear_caster_link` | sphere r=0.025 | 0.05 kg | (-0.15, 0, 0.025) |
| `lidar_link` | cylinder r=0.04, h=0.05 | 0.12 kg | (0, 0, 0.225) |
| `imu_link` | box 0.03×0.03×0.01 | 0.01 kg | (0, 0, 0.16) |

**Joint：**

| joint | type | parent → child | origin (xyz) | 作用 |
| --- | --- | --- | --- | --- |
| `base_joint` | fixed | `base_footprint` → `base_link` | (0, 0, 0.13) | 地面投影点 → 车体中心 |
| `left_wheel_joint` | continuous | `base_link` → `left_wheel_link` | (0, +0.18, -0.07) | 左轮驱动，绕车体 y 轴转 |
| `right_wheel_joint` | continuous | `base_link` → `right_wheel_link` | (0, -0.18, -0.07) | 右轮驱动，绕车体 y 轴转 |
| `front_caster_joint` | fixed | `base_link` → `front_caster_link` | (+0.15, 0, -0.105) | 前支撑 |
| `rear_caster_joint` | fixed | `base_link` → `rear_caster_link` | (-0.15, 0, -0.105) | 后支撑 |
| `lidar_joint` | fixed | `base_link` → `lidar_link` | (0, 0, 0.095) | 雷达安装 |
| `imu_joint` | fixed | `base_link` → `imu_link` | (0, 0, 0.03) | IMU 安装 |

**这些名字被谁引用：**

| 名字 | 引用方 | 写错会怎样 |
| --- | --- | --- |
| `left_wheel_joint` / `right_wheel_joint` | 差速插件 `<left_joint>`/`<right_joint>`、关节状态插件 `<joint_name>` | 插件报 `Joint [xxx] not found, plugin will not work.`，车不动 |
| `base_footprint` | 差速插件 `robot_base_frame`、AMCL `base_frame_id`、代价地图 `robot_base_frame`、Nav2 各参数 | TF 查不到，Nav2 报 `Could not transform ...` |
| `lidar_link` | 雷达插件 `<frame_name>`、雷达消息的 frame_id | `/scan` 的 frame_id 对不上 TF，报 `Could not transform from [lidar_link] ...` |
| `imu_link` | IMU 消息的 frame_id | 同上（本项目导航不依赖 IMU，但 TF 树会缺） |

---

## 3. 【重点】轮子关节的坑：rpy 一改，转轴就飞了

这一节是全章最值得花时间的地方。它的结论只有一句话：

> **URDF 的 `<axis>` 写在关节坐标系（零位时 = 子 link 坐标系）里，而子 link 坐标系已经被 `<origin rpy>` 旋转过了。所以“轮子看起来是横着的”不等于“转轴是水平的”。**

### 3.1 现象

`chassis.xacro` 里留了一段踩坑记录：一开始轮子关节写成 `rpy=+90° + axis=(0 1 0)`，结果：

- Gazebo 里轮子**在转**（插件确实在给关节速度）；
- 但车几乎不动，像在原地“空转打滑”；
- 一旦跑导航，就会出现原地转圈/卡住、里程计和激光对不上等一系列连锁问题。

### 3.2 关节变换的数学

一个 URDF 关节在零位时的变换是：

```text
T(父 ← 子) = 平移(origin.xyz) · 旋转(origin.rpy)
```

关节开始转动后，子坐标系相对父坐标系再绕 `<axis>` 转 `q` 角度：

```text
T(父 ← 子)(q) = Origin · Rot(axis, q)
```

关键点：

1. `axis` 是在**零位关节坐标系**里定义的，零位时它和**子 link 坐标系**重合；
2. 想知道 axis 在**父坐标系**里的方向，要乘旋转矩阵：

```text
axis_父 = R(origin.rpy) · axis_子
```

3. 轮子的**几何朝向**由 `visual/collision` 的几何体决定；圆柱体在 URDF 里默认**沿 z 轴**。本项目没有单独写 visual 的 origin，所以圆柱轴 = 子 link 的 z 轴。

于是我们同时要满足两个条件：

- 圆柱轴（子 z 轴）→ 父坐标系的水平横向（±y）：轮子看起来是“立着滚”的；
- 关节转轴（axis 子向量）→ 父坐标系的同一根水平横向：轮子绕这根轴滚。

### 3.3 正确写法：`rpy = -90°` + `axis = (0 0 1)`

`chassis.xacro` 的实际写法（用 `PI` 属性）：

```xml
<origin xyz="${wheel_offset_x} ${y_offset} ${wheel_radius - base_link_z}" rpy="${-PI / 2.0} 0 0"/>
<axis xyz="0 0 1"/>
```

即：

```text
origin xyz = (0, ±0.18, -0.07)
origin rpy = (-1.5708, 0, 0)   ← 绕 x 轴 -90°
axis       = (0, 0, 1)         ← 写在这个被旋转过的关节坐标系里
```

绕 x 轴转 -90° 的旋转矩阵：

```text
        [1   0   0]
R(-90°) = [0   0   1]
        [0  -1   0]
```

它把子坐标系的三个轴映射到父坐标系：

```text
子 x 轴 (1,0,0) → 父 (1, 0, 0)   = +x（车头方向）
子 y 轴 (0,1,0) → 父 (0, 0,-1)   = -z（向下）
子 z 轴 (0,0,1) → 父 (0, 1, 0)   = +y（车左侧）★
```

所以：

- 圆柱几何体的轴（子 z）→ 父 **+y**，轮子是横着装的 ✓
- 关节转轴 `axis=(0,0,1)`（子 z）→ 父 **+y**，轮子绕水平横轴滚 ✓
- **几何轴和转轴是同一根轴**，这就是正确的轮子。

再核对一下正方向：关节绕父 +y 正转时，轮子最下方接触点相对轮心的速度方向是 -x，于是车体向 +x 前进。也就是说 **关节正速度 = 车前进**，这正好符合差速插件“左右轮正速度 = 往前走”的约定（插件内部 `desired_wheel_speed = v ± ω·L/2`，见 §4.3）。

### 3.4 错误写法：`rpy = +90°` + `axis = (0 1 0)`

错误写法是：

```text
origin rpy = (+1.5708, 0, 0)   ← 绕 x 轴 +90°
axis       = (0, 1, 0)         ← 以为“轮子绕 y 转”就写 y
```

绕 x 轴转 +90° 的矩阵：

```text
        [1   0   0]
R(+90°) = [0   0  -1]
        [0   1   0]
```

映射关系：

```text
子 x 轴 → 父 +x
子 y 轴 → 父 +z    ★
子 z 轴 → 父 -y
```

代入 axis = (0,1,0)（子 y 轴）：

```text
axis_父 = R(+90°) · (0,1,0) = (0, 0, 1)   ← 竖直向上！
```

**转轴变成了竖直方向。** 而与此同时，圆柱几何体（子 z 轴）映射到父 **-y**——所以从外观上看，轮子仍然是“横躺”在车两侧的，看不出问题！

这就是这个坑最阴险的地方：

```text
         正确写法                          错误写法
圆柱轴 → 父 +y  （横着的轮子）        圆柱轴 → 父 -y  （横着的轮子，外观一样）
转轴   → 父 +y  （水平横轴）          转轴   → 父 +z  （竖直轴）✗
```

### 3.5 为什么“看起来装对了”却在 Gazebo 里打滑

物理上，轮子要推动车，靠的是轮胎与地面之间的**切向静摩擦**：轮子绕水平轴滚，接触点相对地面有向后的运动趋势，地面给轮子一个向前的摩擦力。

而错误写法下，关节让轮子（以及整个圆柱）绕**竖直轴**旋转——相当于把轮子当“转盘/陀螺”拧。此时：

- 接触点的运动方向主要是**横向剪切**，不是前进方向；
- 地面摩擦无法把它转换成向前的推力（理想情况下切向速度垂直于前进方向）；
- 插件依然认为“我给轮子下了速度指令”，于是：
  - `odometry_source=1`（世界真值）时：`/odom` 几乎不动，表现为“下了 cmd_vel 车不走”；
  - `odometry_source=0`（编码器）时：编码器按关节转速积分，里程计会**假增长**，表现为“车没动，odom 却跑了几米”（项目注释里记录的编码器漂移问题就属于这一类）。
- 在 RViz 里也能看出来：RViz 按 `/joint_states` 画轮子，看到的是轮子在原地“偏航打转”，而不是向前滚。

### 3.6 等价写法对比（顺便回答“那写成 +90 + (0 0 -1) 行不行”）

| 写法 | 圆柱轴在父系 | 转轴在父系 | 正转时前进？ | 评价 |
| --- | --- | --- | --- | --- |
| `rpy=-90°`, `axis=(0,0,1)` | +y | +y | 是 | ✅ **本项目采用** |
| `rpy=+90°`, `axis=(0,0,-1)` | -y | +y | 是 | ✅ 几何上等价（圆柱轴 ±y 是同一条线），也可以 |
| `rpy=-90°`, `axis=(0,1,0)` | +y | -z（竖直） | 否 | ❌ 错 |
| `rpy=+90°`, `axis=(0,1,0)` | -y | +z（竖直） | 否 | ❌ **项目踩过的坑** |
| `rpy=0`, `axis=(0,1,0)`，只把 visual/collision 的 origin 转 90° | +y（靠 visual origin） | +y | 是 | ⚠️ 几何/转轴对了，但惯量还是按“轴沿 z 的圆柱”算的，轮子自转惯量不对，转起来发飘，不推荐 |
| `rpy=0`, `axis=(0,1,0)`，手写惯量把自转轴改成 y | +y | +y | 是 | ⚠️ 理论可行但容易漏，本项目不采用 |

本项目选择 `rpy=-90°` 的另一个优点：**整个子 link 坐标系一起转**，于是 visual、collision、inertial 全部自动一致，`cylinder_inertial` 宏不用改，惯量张量也自动对应“轴沿 z 的圆柱”。

### 3.7 三步自检：怎么在运行时确认轮轴是对的

**第 1 步：静态检查 URDF 文本**

```bash
cd ~/nav2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

xacro src/nav_bot_description/urdf/robot.urdf.xacro use_sim:=true > /tmp/nav_bot.urdf
grep -n -A 8 'left_wheel_joint' /tmp/nav_bot.urdf
```

期望看到：

```xml
<joint name="left_wheel_joint" type="continuous">
  <origin xyz="0 0.18 -0.07" rpy="-1.5707963267948966 0 0"/>
  <parent link="base_link"/>
  <child link="left_wheel_link"/>
  <axis xyz="0 0 1"/>
  <limit effort="20.0" velocity="40.0"/>
  <dynamics damping="0.05" friction="0.0"/>
</joint>
```

**第 2 步：RViz 里拖关节看旋转方向**

```bash
ros2 launch nav_bot_description display.launch.py
```

在 `joint_state_publisher_gui` 窗口里拖动 `left_wheel_joint` / `right_wheel_joint` 的滑条：

- 正确：轮子**绕轴滚动**；
- 错误：轮子像方向盘一样**原地偏航**，或者绕竖直转。

**第 3 步：Gazebo 里给速度看车走不走**

```bash
# 启动仿真（另开一个终端）
ros2 launch nav_bot_gazebo gazebo.launch.py
# 让车以 0.2 m/s 前进 2 秒
ros2 topic pub -r 10 -t 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
# 再发一条 0 速度让它停下
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}}"
```

观察 Gazebo（或 RViz 里的 TF/Model）：

- 车的 `base_footprint` 应该向 +x 移动；
- `ros2 topic echo /odom --once` 里的 `twist.twist.linear.x` 应该接近 0.2；
- 如果轮子转得很快但车几乎不动，优先怀疑轴向（本节的坑）。

**第 4 步（可选）：直接看轮子相对车体的旋转轴**

```bash
ros2 run tf2_ros tf2_echo base_link left_wheel_link
```

输出里的 `Rotation` 四元数应该只绕 **y 轴**变化（`x`、`z` 分量接近 0）。如果 `z` 分量在变，说明轮子在绕 z 轴（竖直轴）转，轴向错了。

### 3.8 顺带三个相关坑

1. **`origin.z` 符号**：轮子中心的 z 偏移必须是 `wheel_radius - base_link_z = -0.07`，负号不能丢。如果写成 `+0.07`，轮子会跑到车体上方，车落地时轮子不着地。
2. **万向轮摩擦**：万向轮是固定球，靠“打滑”工作。如果忘了在 Gazebo 里给它 `mu1/mu2 ≈ 0`，它会像轮子一样“抓地”，前后两个球会把车拖住。
3. **惯量随几何转**：如果只转 visual/collision、不转 link 坐标系，`cylinder_inertial` 算出的惯量仍是“轴沿 z”的，自转惯量用错。项目直接旋转整个 link 坐标系，一次性解决。

---

## 4. Gazebo 插件讲解（`gazebo.xacro`）

### 4.1 URDF 怎么进 Gazebo

Gazebo 不直接读 URDF，它的原生格式是 SDF。流程是：

```text
xacro 展开 → URDF 字符串 → spawn_entity.py 调用 /spawn_entity 服务
           → Gazebo 内部把 URDF 转成 SDF（固定关节合并、几何/关节转换）
           → 解析 URDF 里的 <gazebo> 标签，把 Gazebo 专用配置贴上去
```

`<gazebo>` 标签有两种写法：

| 写法 | 作用 |
| --- | --- |
| `<gazebo>`（不带 `reference`） | **模型级**配置，通常写 `<plugin>`（差速驱动、关节状态发布等） |
| `<gazebo reference="某个 link">` | **link 级**配置：材质、摩擦、传感器（`<sensor>`）等 |

因为插件只在 Gazebo 里存在，所以 `gazebo.xacro` 用 `use_sim` 开关隔离：`display.launch.py` 默认 `use_sim=false`，不会展开这些标签；`gazebo.launch.py` 里写死 `use_sim:=true`，一定会带上插件。

### 4.2 摩擦与外观

```xml
<gazebo reference="left_wheel_link">
  <mu1>1.2</mu1><mu2>1.2</mu2>
  <material>Gazebo/Black</material>
</gazebo>
<gazebo reference="front_caster_link">
  <mu1>0.005</mu1><mu2>0.005</mu2>
  <material>Gazebo/Grey</material>
</gazebo>
```

| 参数 | 含义 | 本项目取值 |
| --- | --- | --- |
| `mu1` | 摩擦系数第一方向 | 驱动轮 1.2；万向轮 0.005 |
| `mu2` | 摩擦系数第二方向（正交方向） | 驱动轮 1.2；万向轮 0.005 |
| `<material>` | Gazebo 渲染材质名 | `Gazebo/Black`、`Gazebo/Grey`、`Gazebo/Blue`、`Gazebo/Red` |

**为什么驱动轮摩擦大、万向轮摩擦小到接近 0？**

- 驱动轮要“抓住”地面才能把轮子转速变成车体位移，摩擦越大越容易滚动前进；
- 万向轮只负责“撑住”，如果它也有大摩擦，前后两个球会形成额外的阻力/约束，转向时像被钉住（差速车只有两个驱动轮，万向轮必须是“滑动支撑”）。

> 注意：URDF 里的 `<material name="wheel_black">` 决定 RViz 颜色；Gazebo 显示的颜色由这里的 `<material>Gazebo/Black</material>` 决定。两套材质互不影响。

### 4.3 `libgazebo_ros_diff_drive.so`：差速驱动

```xml
<plugin name="diff_drive_controller" filename="libgazebo_ros_diff_drive.so">
  <ros><namespace>/</namespace></ros>
  <update_rate>30</update_rate>
  <left_joint>left_wheel_joint</left_joint>
  <right_joint>right_wheel_joint</right_joint>
  <wheel_separation>${wheel_separation}</wheel_separation>      <!-- 0.36 -->
  <wheel_diameter>${2.0 * wheel_radius}</wheel_diameter>        <!-- 0.12 -->
  <max_wheel_torque>20.0</max_wheel_torque>
  <max_wheel_acceleration>3.0</max_wheel_acceleration>
  <odometry_frame>odom</odometry_frame>
  <robot_base_frame>base_footprint</robot_base_frame>
  <odometry_source>1</odometry_source>
  <publish_odom>true</publish_odom>
  <publish_odom_tf>true</publish_odom_tf>
  <publish_wheel_tf>false</publish_wheel_tf>
</plugin>
```

这个插件是整台车“动起来”的核心，负责三件事：

1. **订阅 `/cmd_vel`**（`geometry_msgs/msg/Twist`），把线速度/角速度换算成左右轮目标转速；
2. **发布 `/odom`**（`nav_msgs/msg/Odometry`）；
3. **发布 `odom → base_footprint` 的 TF**。

参数逐一解释：

| 参数 | 含义 | 本项目值 | 插件默认值（Humble 版本源码） |
| --- | --- | --- | --- |
| `update_rate` | 控制/发布频率（Hz），0 表示每个物理步都更新 | 30 | 100 |
| `left_joint` / `right_joint` | 左右轮关节名，必须和 URDF 完全一致 | `left_wheel_joint` / `right_wheel_joint` | 无（不写会报错） |
| `wheel_separation` | 轮距（m），影响角速度和里程计 | 0.36 | 0.34 |
| `wheel_diameter` | 轮径（m） | 0.12（= 2 × 0.06） | 0.15 |
| `max_wheel_torque` | 轮子最大力矩（N·m），插件会写进关节 fmax | 20.0 | 5.0 |
| `max_wheel_acceleration` | 轮子（表面线速度）加速度上限，单位 **m/s²** | 3.0 | 0.0（不限） |
| `odometry_frame` | 里程计坐标系名 | `odom` | `odom` |
| `robot_base_frame` | 里程计对应的车体 frame 名 | `base_footprint` | `base_footprint` |
| `odometry_source` | 里程计来源：0=编码器，1=世界真值 | **1** | 1 |
| `publish_odom` | 是否发布 `/odom` | true | false |
| `publish_odom_tf` | 是否发布 `odom → base_footprint` 的 TF | true | false |
| `publish_wheel_tf` | 是否由插件发布轮子 TF | **false** | false |

> 插件的内部公式：`v_left = v - ω·L/2`，`v_right = v + ω·L/2`（L = `wheel_separation`）。
> 左右轮关节名写错时插件日志会直接打印：`Joint [xxx] not found, plugin will not work.`，车不会动。

#### 重点：`odometry_source` 0 和 1 的区别

| 取值 | 名字 | 原理 | 特点 |
| --- | --- | --- | --- |
| 0 | ENCODER | 把左右轮编码器（这里是 Gazebo 关节转速）积分成位姿 | 有累积误差，更接近真实机器人；轮子打滑时会“假增长” |
| 1 | WORLD | 直接取 Gazebo 里模型的世界位姿当作里程计 | 零误差、绝对正确；但真实机器人没有这种“上帝视角” |

本项目默认用 **1（世界真值）**，原因写在 `gazebo.xacro` 的注释里：仿真里机器人反复贴墙/原地转圈时，轮子会打滑，编码器里程计会积累可观的误差（项目注释记录了“约 5 分钟漂 7.8 m”的现象），AMCL 跟着漂之后 DWB 局部规划器会报
`None of the points of the global plan were in the local costmap`。
用世界真值先把“导航链路”调通，再用 `odometry_source=0` 体验真实定位问题，是作业里推荐的调试顺序。

一个容易忽略的推论：`odometry_source=1` 时，**`/odom` 的位姿直接就是模型的世界位姿**。所以 `odom → base_footprint` 的 TF 等价于世界坐标，这也是 `04_Gazebo仿真环境.md` 里“用 Gazebo 真值对比 AMCL 位姿”能成立的前提。

### 4.4 `libgazebo_ros_joint_state_publisher.so`：发布 `/joint_states`

```xml
<plugin name="joint_state_publisher" filename="libgazebo_ros_joint_state_publisher.so">
  <ros>
    <namespace>/</namespace>
    <remapping>~/out:=joint_states</remapping>
  </ros>
  <update_rate>30</update_rate>
  <joint_name>left_wheel_joint</joint_name>
  <joint_name>right_wheel_joint</joint_name>
</plugin>
```

作用：把 Gazebo 里两个轮子的实际转角/转速发布成 `/joint_states`（`sensor_msgs/msg/JointState`）。

**为什么需要它？**
`robot_state_publisher` 只会根据 `/joint_states` 更新**可动关节**（两个 continuous 轮子）。没有 `/joint_states`，TF 树里 `left_wheel_link` / `right_wheel_link` 就发不出来（RViz 里会看到 `No transform from [left_wheel_link]`）。Nav2 本身主要依赖 `base_footprint → 传感器` 这条链，不直接依赖轮子 TF，但任何需要完整 URDF 树的可视化/下游节点都会受影响。

参数：

| 参数 | 含义 | 本项目值 |
| --- | --- | --- |
| `update_rate` | 发布频率（Hz），不写默认 100 | 30 |
| `joint_name` | 要发布的关节，可写多个 | 左右轮各一个 |

> 小提示：Humble 版本的该插件源码里输出话题直接就是相对名 `joint_states`，namespace 为 `/` 时即 `/joint_states`。本项目额外写的 `<remapping>~/out:=joint_states</remapping>` 是从其它 gazebo_ros 插件沿用的写法，**不影响结果**（没有 `~/out` 这个话题可映射）。

### 4.5 `libgazebo_ros_ray_sensor.so`：2D 激光雷达

雷达分两部分：**Gazebo 传感器**（产生射线数据）+ **ROS 插件**（把数据转成 LaserScan 发出去）。

```xml
<gazebo reference="lidar_link">
  <sensor name="lidar" type="ray">
    <always_on>true</always_on>
    <visualize>false</visualize>
    <update_rate>10</update_rate>
    <ray>
      <scan>
        <horizontal>
          <samples>360</samples>
          <resolution>1</resolution>
          <min_angle>-3.14159265</min_angle>
          <max_angle>3.14159265</max_angle>
        </horizontal>
      </scan>
      <range>
        <min>0.10</min>
        <max>8.0</max>
        <resolution>0.01</resolution>
      </range>
      <noise>
        <type>gaussian</type>
        <mean>0.0</mean>
        <stddev>0.01</stddev>
      </noise>
    </ray>
    <plugin name="lidar_controller" filename="libgazebo_ros_ray_sensor.so">
      <ros>
        <namespace>/</namespace>
        <remapping>~/out:=scan</remapping>
      </ros>
      <output_type>sensor_msgs/LaserScan</output_type>
      <frame_name>lidar_link</frame_name>
    </plugin>
  </sensor>
</gazebo>
```

传感器参数：

| 参数 | 含义 | 本项目值 |
| --- | --- | --- |
| `type="ray"` | 射线传感器类型（2D 雷达用 ray） | ray |
| `always_on` | 世界启动后就一直算，不等订阅 | true |
| `visualize` | 是否在 gzclient 里画出射线 | false（省性能） |
| `update_rate` | 扫描频率（Hz） | 10 |
| `samples` | 一圈采样点数 | 360（≈ 1°/点） |
| `min_angle` / `max_angle` | 扫描角度范围（rad） | -π ~ +π（360°） |
| `range.min` / `range.max` | 量程（m） | 0.10 ~ 8.0 |
| `range.resolution` | 量程分辨率（m） | 0.01 |
| `noise` | 高斯噪声：均值 0、标准差 0.01 m | 模拟真实雷达抖动 |

ROS 插件参数：

| 参数 | 含义 | 本项目值 |
| --- | --- | --- |
| `output_type` | 输出消息类型 | `sensor_msgs/LaserScan` |
| `frame_name` | LaserScan 的 `frame_id`，**必须等于雷达所在 link 名** | `lidar_link` |
| `<remapping>~/out:=scan</remapping>` | 插件默认发到私有话题 `~/out`，重映射为 `/scan` | 是 |

**`frame_name` 写错会怎样？**
`/scan` 里的 `frame_id` 和 TF 树对不上，Nav2 的代价地图/AMCL 就会报：

```text
Could not transform from [lidar_link] to [base_footprint]
```

（或者反过来报一个不存在的 frame）。所以 `frame_name` 和 `sensors.xacro` 里的 `lidar_link` 必须一字不差。

**量程要和其他参数“对齐”**：本项目雷达量程 0.1~8.0 m，对应 `nav2_params.yaml` 里 AMCL 的 `laser_max_range: 8.0`；代价地图的 `raytrace_max_range` 是 6.0/8.0，都 ≤ 雷达量程，这样不会把“打不到”的距离当成障碍。

### 4.6 `libgazebo_ros_imu_sensor.so`：IMU

```xml
<gazebo reference="imu_link">
  <sensor name="imu_sensor" type="imu">
    <always_on>true</always_on>
    <update_rate>100</update_rate>
    <plugin name="imu_plugin" filename="libgazebo_ros_imu_sensor.so">
      <ros>
        <namespace>/</namespace>
        <remapping>~/out:=imu</remapping>
      </ros>
      <initial_orientation_as_reference>false</initial_orientation_as_reference>
    </plugin>
  </sensor>
</gazebo>
```

| 参数 | 含义 | 本项目值 |
| --- | --- | --- |
| `update_rate` | 发布频率（Hz） | 100 |
| `<remapping>~/out:=imu</remapping>` | 默认发到 `~/out`，重映射为 `/imu` | 是 |
| `initial_orientation_as_reference` | `false`：姿态相对**世界坐标系**；`true`：把开机那一刻的姿态当作零 | false |

输出是 `sensor_msgs/msg/Imu`，`frame_id` 默认取传感器挂载的 link（`imu_link`），不需要额外写 `frame_name`。

本项目 Nav2 不用 IMU（没有 `robot_localization` 融合），它主要是“传感器配齐 + 可演示”，以及给以后做扩展留接口。

### 4.7 插件 / 话题 / TF 总表

| 插件 | 订阅 | 发布 | TF | 关键参数 |
| --- | --- | --- | --- | --- |
| `libgazebo_ros_diff_drive.so` | `/cmd_vel` | `/odom` | `odom → base_footprint` | `left_joint`/`right_joint`/`wheel_separation`/`wheel_diameter`/`odometry_source`/`publish_odom_tf` |
| `libgazebo_ros_joint_state_publisher.so` | 无 | `/joint_states` | 不直接发 TF（给 `robot_state_publisher` 用） | `joint_name`/`update_rate` |
| `libgazebo_ros_ray_sensor.so` | 无 | `/scan` | 不直接发 TF（frame 靠 `frame_name`） | `output_type`/`frame_name` |
| `libgazebo_ros_imu_sensor.so` | 无 | `/imu` | 不直接发 TF | `initial_orientation_as_reference` |
| `robot_state_publisher`（非 Gazebo 插件） | `/joint_states` | `/tf`、`/tf_static` | 车体内部所有关节段 | `robot_description` |

### 4.8 插件层的四个坑

1. **关节名不一致**：插件报 `Joint [xxx] not found, plugin will not work.`，车不动。
2. **`frame_name` 不一致**：`/scan` 的 frame 对不上 TF，导航报 `Could not transform ...`。
3. **忘了 `use_sim:=true`**：直接 `xacro` 展开时默认 true 没问题，但用 `display.launch.py` 默认是 false，所以 RViz 里看不到 Gazebo 传感器——这是预期行为，不是 bug。
4. **同一段 TF 被发两次**：如果 `publish_wheel_tf` 也设成 true，插件和 `robot_state_publisher` 会同时发 `base_link → *_wheel_link`，TF 会抖动/报重复。本项目特意设成 `false`，只让 `robot_state_publisher` 发（见 §5.4）。

---

## 5. TF 树完整讲解

### 5.1 为什么是“map → odom → base_footprint → base_link”四层

这是 REP-105 规定的移动机器人坐标系划分，每一层解决一个问题：

| frame | 含义 | 特点 | 谁维护 |
| --- | --- | --- | --- |
| `map` | **地图坐标系**，全局唯一、不随时间漂移 | 会“跳变”（定位修正时整体跳一下） | AMCL / slam_toolbox |
| `odom` | **里程计坐标系**，连续、平滑，但会累积漂移 | 不跳变，但越走越偏 | 轮式里程计（这里是差速插件） |
| `base_footprint` | 车体在**地面上的投影点**（z=0） | 2D 导航基准 | 差速插件（通过 odom→base_footprint） |
| `base_link` | 车体几何中心（z=0.13） | 3D 车体基准 | `robot_state_publisher`（固定变换） |

这样分层的意义：

- 定位算法（AMCL）只负责 **`map → odom` 这一条边**：它把“里程计漂移”修正掉，让地图里的车位置正确；
- 里程计只负责 **`odom → base_footprint`**：它不关心地图，只保证短时间连续；
- 导航栈要车在地图里的位姿时，就是把这条链乘起来：`map → odom → base_footprint`。

### 5.2 完整 TF 树

```text
map
 └── odom                     ← AMCL（导航模式）或 slam_toolbox（建图模式）发布，话题 /tf
      └── base_footprint      ← 差速驱动插件发布，话题 /tf
           └── base_link      ← robot_state_publisher 发布，话题 /tf_static（fixed）
                ├── left_wheel_link     ← robot_state_publisher，/tf（由 /joint_states 驱动）
                ├── right_wheel_link    ← robot_state_publisher，/tf（由 /joint_states 驱动）
                ├── front_caster_link   ← robot_state_publisher，/tf_static（fixed）
                ├── rear_caster_link    ← robot_state_publisher，/tf_static（fixed）
                ├── lidar_link          ← robot_state_publisher，/tf_static（fixed）
                └── imu_link            ← robot_state_publisher，/tf_static（fixed）
```

### 5.3 每一段是谁发布的

| TF 段 | 发布者 | 话题 | 频率/性质 | 说明 |
| --- | --- | --- | --- | --- |
| `map → odom` | `amcl`（导航模式）/ `slam_toolbox`（建图模式） | `/tf` | 动态，定位更新时发 | 导航模式看 `nav2_params.yaml` 的 `amcl.tf_broadcast: true`；建图模式看 `slam_toolbox_params.yaml` 的 `transform_publish_period: 0.02` |
| `odom → base_footprint` | `libgazebo_ros_diff_drive.so` | `/tf` | 动态，30 Hz（`update_rate`） | 参数 `odometry_frame: odom`、`robot_base_frame: base_footprint`、`publish_odom_tf: true` |
| `base_footprint → base_link` | `robot_state_publisher` | `/tf_static` | 静态，发一次 | 来自 URDF 的 `base_joint`（fixed） |
| `base_link → left_wheel_link` | `robot_state_publisher` | `/tf` | 动态，30 Hz | 来自 `/joint_states`（Gazebo 插件发布） |
| `base_link → right_wheel_link` | `robot_state_publisher` | `/tf` | 动态，30 Hz | 同上 |
| `base_link → front_caster_link` | `robot_state_publisher` | `/tf_static` | 静态 | fixed 关节 |
| `base_link → rear_caster_link` | `robot_state_publisher` | `/tf_static` | 静态 | fixed 关节 |
| `base_link → lidar_link` | `robot_state_publisher` | `/tf_static` | 静态 | fixed 关节 |
| `base_link → imu_link` | `robot_state_publisher` | `/tf_static` | 静态 | fixed 关节 |

记忆口诀：

```text
map→odom        → 定位算法（AMCL / SLAM）
odom→base_footprint → 差速插件（里程计）
base_footprint 以下  → robot_state_publisher（URDF 树）
```

### 5.4 为什么轮子 TF 由 `robot_state_publisher` 发，而不是差速插件

差速插件本身有 `publish_wheel_tf` 参数，也能发轮子 TF。本项目把它设成 `false`，让 `robot_state_publisher` 统一发：

- `robot_state_publisher` 订阅 `/joint_states`，按 URDF 里的关节定义发布**所有**可动关节 TF，轮子是 continuous 关节，正好覆盖；
- 如果两边都发，同一个 `base_link → left_wheel_link` 会有两个发布者，TF 会报 `TF_REPEATED_DATA` / 时间戳跳变；
- 统一由 `robot_state_publisher` 发的另一个好处：TF 与 URDF 永远一致（插件发的是 Gazebo 里的实际位姿，理论上也可以，但没必要重复）。

### 5.5 验证 TF 树的命令

**① 看整棵树（生成 PDF）**

```bash
cd ~/nav2_ws
ros2 run tf2_tools view_frames
```

它会在当前目录生成一份 PDF（Humble 常见文件名是 `frames.pdf`，较新版本会带时间戳）——需要 `graphviz`；没装的话 `sudo apt install graphviz`。终端最后会打印实际文件名，打开它就能看到整棵树和每个 frame 的发布频率。

**② 逐段查数值（最常用）**

`tf2_echo` 的两个参数是 `source_frame target_frame`，输出的是 **target 在 source 下的位姿**。

```bash
# 固定关节：应与 URDF 里的 origin 完全一致
ros2 run tf2_ros tf2_echo base_footprint base_link
#   Translation: [0.000, 0.000, 0.130]

ros2 run tf2_ros tf2_echo base_link lidar_link
#   Translation: [0.000, 0.000, 0.095]

ros2 run tf2_ros tf2_echo base_link imu_link
#   Translation: [0.000, 0.000, 0.030]

ros2 run tf2_ros tf2_echo base_link left_wheel_link
#   Translation: [0.000, 0.180, -0.070]

ros2 run tf2_ros tf2_echo base_link right_wheel_link
#   Translation: [0.000, -0.180, -0.070]

ros2 run tf2_ros tf2_echo base_link front_caster_link
#   Translation: [0.150, 0.000, -0.105]

ros2 run tf2_ros tf2_echo base_link rear_caster_link
#   Translation: [-0.150, 0.000, -0.105]
```

**③ 看 TF 的两个来源**

```bash
# 动态 TF（odom→base_footprint、轮子）
ros2 topic echo /tf --once

# 静态 TF（base_footprint→base_link、雷达/IMU/万向轮）
ros2 topic echo /tf_static --once

# 关节角（轮子角度）
ros2 topic echo /joint_states --once
```

**④ 看车在地图/里程计里的位姿**

```bash
# 里程计位姿（只启动 gazebo.launch.py 时也能看）
ros2 run tf2_ros tf2_echo odom base_footprint

# AMCL 定位后的位姿（需要 bringup 启动导航模式）
ros2 run tf2_ros tf2_echo map base_footprint

# AMCL 直接发布的位姿话题（带协方差，适合和真值做差）
ros2 topic echo /amcl_pose --once
```

> 注意：**只启动 `gazebo.launch.py` 时，`map` 坐标系还不存在**（AMCL/SLAM 还没启动），`tf2_echo map base_footprint` 会报找不到 frame。这不是故障，是启动顺序问题——导航模式下要等 `bringup.launch.py` 里的导航栈起来（延迟 6 秒启动，生命周期节点激活还要一两秒）。

**⑤ 看 TF 延迟/丢帧**

```bash
ros2 run tf2_ros tf2_monitor base_footprint map
```

### 5.6 footprint 与 URDF 尺寸的对应关系

`nav2_params.yaml` 里局部/全局代价地图都这么写：

```yaml
footprint: "[[0.22, 0.19], [0.22, -0.19], [-0.22, -0.19], [-0.22, 0.19]]"
```

它是 `base_footprint` 平面里的一个矩形（单位 m），四点即：

```text
   +──────────────+
   │  (半长 0.22) │
   │  (半宽 0.19) │
   +──────────────+
```

和 URDF 的对应关系：

| 代价地图 footprint | 对应 URDF 尺寸 |
| --- | --- |
| 长 0.44 m（半长 0.22） | 车体长 0.42 m（半长 0.21）+ 约 1 cm 余量 |
| 宽 0.38 m（半宽 0.19） | 车体宽 0.32 m，两侧驱动轮最外沿 `y = 0.18 + 0.03/2 = 0.195 m`，取 0.19 近似 |
| 高度 | 不参与（2D 代价地图） |

要点：

- footprint 是**二维外接多边形的近似**：长方向比车体（0.42 m）多约 1 cm 余量；宽方向按两侧驱动轮外沿（±0.195 m）取 0.19 近似，比轮外沿小 5 mm——在 0.05 m 的代价地图栅格下可以忽略；
- 两点必须一致：代价地图的 `robot_base_frame: base_footprint` 与 URDF 的 link 名一致；footprint 的坐标系就是 `base_footprint`，不是 `base_link`；
- 门洞 1.4 m、膨胀半径 0.45 m 这些数值在 `04_Gazebo仿真环境.md` 里结合场景讲。

### 5.7 TF 相关常见报错对照表

| 报错/现象 | 常见原因 | 处理 |
| --- | --- | --- |
| `Could not transform from [lidar_link] to [base_footprint]` | `/scan` 的 frame_id 与 URDF 里的 link 名不一致；或 TF 还没建立 | 检查雷达插件 `frame_name`；确认 `robot_state_publisher` 已启动、`/tf_static` 有数据 |
| `Lookup would require extrapolation into the future` | 某个节点没有 `use_sim_time: true`，用的是系统时间而 TF 是仿真时间 | 检查所有节点的 `use_sim_time`；确认 `/clock` 有数据 |
| `No transform from [left_wheel_link]` | 没有 `/joint_states`（关节状态插件没起/关节名写错） | `ros2 topic echo /joint_states --once`；检查插件 `joint_name` |
| `TF_REPEATED_DATA` / TF 抖动 | 同一段 TF 有两个发布者（如 `publish_wheel_tf` 同时为 true） | 只保留一个发布者；本项目设 `publish_wheel_tf: false` |
| `map` frame 不存在 | AMCL/SLAM 没启动，或生命周期节点没激活 | 等 `bringup.launch.py` 的导航栈起来；查 `ros2 node list` |
| 车在 RViz 里原地“偏航”而不是滚动 | 轮子关节 axis 错了（本章 §3） | 按 §3.7 自检 |

---

## 6. 只看模型自检：`check_urdf` 与 `display.launch.py`

### 6.1 `check_urdf`：先验证 URDF 本身是合法的

```bash
cd ~/nav2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# 展开成纯 URDF 文件
xacro src/nav_bot_description/urdf/robot.urdf.xacro use_sim:=true > /tmp/nav_bot.urdf

# 校验（属于 liburdfdom-tools 包）
check_urdf /tmp/nav_bot.urdf
```

期望输出类似（link 顺序按名字排列）：

```text
robot name is: nav_bot
---------- Successfully Parsed XML ---------------
root Link: base_footprint has 1 child(ren)
    child(1):  base_link
        child(1):  front_caster_link
        child(2):  imu_link
        child(3):  left_wheel_link
        child(4):  lidar_link
        child(5):  rear_caster_link
        child(6):  right_wheel_link
```

`check_urdf` 能抓到的问题：

- XML 语法错误 / 标签拼错；
- link 重名、joint 重名；
- joint 的 parent/child 不存在；
- 根 link 不唯一、存在环（parent-child 成环）；
- 有的关节没有写 `limit` 等。

**它抓不到的问题**：尺寸是否合理、轮子轴向对不对、惯量是否正确、TF 到底通不通——这些要靠后面的 RViz 和 Gazebo。

> 可选：`urdf_to_graphiz /tmp/nav_bot.urdf` 会生成 `.gv` + `.pdf` 的关节树图（同样需要 graphviz）。

### 6.2 `display.launch.py`：RViz 里只看模型

```bash
# 默认：不带 Gazebo 插件，带 joint_state_publisher_gui
ros2 launch nav_bot_description display.launch.py

# 无显示器/远程 SSH：关掉滑动条 GUI（用普通 joint_state_publisher 兜底）
ros2 launch nav_bot_description display.launch.py use_joint_state_gui:=false

# 想连 Gazebo 插件标签一起展开（但不会启动 Gazebo）
ros2 launch nav_bot_description display.launch.py use_sim:=true
```

这个 launch 里起了什么：

| 节点 | 作用 |
| --- | --- |
| `robot_state_publisher` | 把 xacro 展开成 `robot_description`，发布 TF（`base_footprint` 及以下整棵树） |
| `joint_state_publisher_gui` | 提供滑条，拖动 wheel joint（`use_joint_state_gui:=true` 时启动） |
| `joint_state_publisher` | 没有 GUI 时的兜底，把所有可动关节发布成 0（`use_joint_state_gui:=false` 时启动） |
| `rviz2` | 加载 `rviz/display.rviz`，Fixed Frame 是 `base_footprint` |

在 RViz 里能检查什么：

1. **整体尺寸比例**：车体 0.42×0.32×0.14、轮子半径 0.06、雷达在车顶中央——对照 §2 的表格看；
2. **轮子姿态**：轮子应该是“立着”的圆柱，轴线水平横向（只有 visual，没有物理，但能看出朝向）；
3. **拖关节**：拖动 `left_wheel_joint` / `right_wheel_joint`，正确情况轮子**滚动**；如果轮子像方向盘一样偏航，说明 axis 错了（§3）；
4. **TF 显示**：勾选 TF，看 `base_footprint → base_link → {lidar_link, imu_link, *_wheel_link, *_caster_link}` 是否齐全、坐标轴方向是否符合 REP-103；
5. **雷达位置**：`lidar_link` 应该在 z = 0.225 m 处（从 `base_footprint` 数过去是 0.225，从 `base_link` 数是 0.095）。

**它检查不了什么**：物理仿真（质量、惯量、碰撞、摩擦、插件）——那些要进 Gazebo。

### 6.3 四层自检流程（推荐顺序）

排错时从便宜到贵，一层层排除：

```text
第 1 层：xacro 能展开 + check_urdf 通过        （纯文本，秒级）
第 2 层：display.launch.py 里模型“长得对”        （RViz，看尺寸/朝向/拖关节）
第 3 层：gazebo.launch.py 里车能站住、能走         （Gazebo，验证物理+插件）
第 4 层：bringup.launch.py 里能定位、能导航        （Nav2 全链路）
```

每一层只关注本层该关注的问题，不要把“URDF 轴向错误”和“Nav2 参数没调好”混在一起查。

---

## 7. 本章小结与答辩速查

### 7.1 关键数字

| 项目 | 值 |
| --- | --- |
| 车体（长×宽×高） | 0.42 × 0.32 × 0.14 m |
| 车体质量（base_link） | 3.0 kg（整机约 3.73 kg） |
| 驱动轮半径 / 厚度 / 质量 | 0.06 m / 0.03 m / 0.25 kg |
| 轮距（wheel_separation） | 0.36 m（左右各 ±0.18 m） |
| 万向轮半径 / 偏移 | 0.025 m / x = ±0.15 m |
| 雷达扫描平面高度 | 0.225 m（link 原点，底面 0.20 m） |
| IMU 高度 | 0.16 m |
| `base_link` 离地高度 | 0.13 m |
| 轮子关节 origin.z | -0.07 m（保证轮子最低点 z=0） |

### 7.2 关键名字

```text
link：base_footprint, base_link, left_wheel_link, right_wheel_link,
      front_caster_link, rear_caster_link, lidar_link, imu_link
joint：base_joint, left_wheel_joint, right_wheel_joint,
       front_caster_joint, rear_caster_joint, lidar_joint, imu_joint
frame：map, odom, base_footprint, base_link, lidar_link, imu_link, *_wheel_link, *_caster_link
```

### 7.3 关键话题

| 话题 | 类型 | 来源 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Nav2 → 差速插件 |
| `/odom` | `nav_msgs/msg/Odometry` | 差速插件 |
| `/joint_states` | `sensor_msgs/msg/JointState` | 关节状态插件 |
| `/scan` | `sensor_msgs/msg/LaserScan` | 雷达插件 |
| `/imu` | `sensor_msgs/msg/Imu` | IMU 插件 |
| `/tf`、`/tf_static` | `tf2_msgs/msg/TFMessage` | 差速插件 / robot_state_publisher / AMCL |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo（`gazebo_ros_init`） |

### 7.4 关键插件参数

| 参数 | 值 |
| --- | --- |
| `libgazebo_ros_diff_drive`：左右关节 | `left_wheel_joint` / `right_wheel_joint` |
| 轮距 / 轮径 | 0.36 m / 0.12 m |
| `odometry_source` | 1（世界真值） |
| `odometry_frame` / `robot_base_frame` | `odom` / `base_footprint` |
| `publish_odom_tf` / `publish_wheel_tf` | true / false |
| 雷达 `frame_name` | `lidar_link` |
| 雷达参数 | 360 点、10 Hz、0.10~8.0 m、±π |

### 7.5 三个“一句话答辩”

- **为什么要有 base_footprint？** —— 2D 导航只关心地面上投影点的位姿，`base_link` 在 0.13 m 高处，`base_footprint` 让导航栈拿到不掺高度的地面位姿，也是 Nav2/AMCL 的默认约定。
- **轮子关节为什么是 `rpy=-90° + axis=(0 0 1)`？** —— URDF 的 axis 写在子 link 坐标系里；绕 x 轴 -90° 后，子坐标系 z 轴指向父坐标系 +y，于是“圆柱几何轴”和“关节转轴”合成车体横向的水平轴，轮子才能滚。
- **为什么仿真里要写惯量？** —— RViz 不需要，但 Gazebo 的刚体动力学需要质量和惯量；缺省/写错会让物理引擎用默认值或在求解器里报非正定，表现为抖动、翻车或行为不对。

---

## 8. 待负责人补充（截图/实测占位）

> 以下内容需要实际运行后截图或录屏，本文不编造结果，由负责人补充：

- [ ] RViz 里 `display.launch.py` 的整机截图（带 TF 坐标轴），用于对照 §2 的尺寸表；
- [ ] `joint_state_publisher_gui` 拖动轮子关节的截图/动图（正确滚动的样子）；
- [ ] `check_urdf /tmp/nav_bot.urdf` 的完整终端输出截图；
- [ ] 运行 `ros2 run tf2_tools view_frames` 生成的 TF 树 PDF 截图；
- [ ] 正确轮轴 vs 错误轮轴（`rpy=+90° + axis=(0 1 0)`）在 Gazebo 里的对比录屏；
- [ ] `ros2 run tf2_ros tf2_echo` 各段的实测输出截图（可与 §5.5 的期望值对照）。

---

## 9. 本项目实测 TF 树截图

下面是本项目真实运行 `ros2 run tf2_tools view_frames` 生成的 TF 树（完整 PDF 由该命令输出）：

![本项目实测 TF 树](assets/tf_tree.png)

各段说明见本章前面的 TF 树小节；实测确认 `map → odom → base_footprint → base_link → 各传感器/轮子`
整条链路无断链，`lidar_link`、`imu_link` 的静态 TF 与 Gazebo 插件里的 `<frame_name>` 一致。
