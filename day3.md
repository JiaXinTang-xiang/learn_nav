# Day 3 — Nav2 导航栈完整接入

## 概述
在 Day 2 已完成的机器人硬件模型 + 传感器 + EKF 融合基础上，今日接入 slam_toolbox（建图/定位）、nav2_costmap_2d（成本图）、Nav2 导航栈（规划+控制），并为机器人配置正确的足迹。涉及三个 Nav2 教程：绘图与本地化、设置机器人脚印、设置导航插件。

---

## 一、话题名标准化

### 问题
Day 2 的 URDF 中 IMU 和差速驱动插件使用了 `<namespace>/demo</namespace>`：
- `/demo/odom`、`/demo/imu`、`/demo/cmd_vel`

但 Nav2、slam_toolbox 等 ROS 标准包默认读 `/odom`、`/imu`、`/cmd_vel`，命名空间不匹配导致数据断链。

### 修改文件

**`sam_bot_description.urdf`**：
- 删除 IMU 插件的 `<namespace>/demo</namespace>`
- 删除差速驱动插件的 `<namespace>/demo</namespace>`

**`config/ekf.yaml`**：
- `odom0: odom`（原 `odom0: demo/odom`）
- `imu0: imu`（原 `imu0: demo/imu`）

### 标准化后的话题映射

| 话题 | 标准化前 | 标准化后 | 消费者 |
|------|------|------|------|
| 里程计 | `/demo/odom` | `/odom` | `ekf_node`、`nav2_amcl` |
| IMU | `/demo/imu` | `/imu` | `ekf_node` |
| 速度指令 | `/demo/cmd_vel` | `/cmd_vel` | 差速驱动插件 |
| 激光扫描 | `/scan`（不变） | `/scan` | `slam_toolbox`、`nav2_amcl`、`nav2_costmap_2d` |

---

## 二、多终端 ROS 2 通信问题

### 现象
三个终端分别启动 sam_bot、slam_toolbox、Nav2 后，查看 TF 树：
```
frame_yaml='[]'   ← 完全为空，没有任何变换在发布
```
`ros2 topic info /tf_static` → `Publisher count: 0` → `robot_state_publisher` 不在线

### 原因
`ROS_LOCALHOST_ONLY=1` 只在终端 1 设了，终端 2/3 没设。ROS 2 默认用 DDS 多播发现节点，不同环境变量的终端走不同通信路径，互相看不到对方的话题和节点。

### 解决
**每个终端都要 `export ROS_LOCALHOST_ONLY=1`**。

写入 `~/.bashrc` 一劳永逸：
```bash
echo "export ROS_LOCALHOST_ONLY=1" >> ~/.bashrc
```

---

## 三、绘图与本地化 — slam_toolbox

### 原理

```
  slam_toolbox
    │
    │  订阅：/scan（sensor_msgs/LaserScan，360°，5Hz）
    │
    ├── 在线异步 SLAM：
    │     scan-to-map matching（当前扫描 vs 已有地图）
    │     新数据融入地图 → 地图持续增长
    │     同时推断机器人位姿 → 发布 map→odom 变换
    │
    ├── 发布：/map（nav_msgs/OccupancyGrid，全局栅格地图）
    │
    └── 发布：/tf（map → odom 变换）
            map→odom 何时更新？
            采样一帧激光 → 在已有地图中寻找最佳匹配位姿
            → 匹配位姿 vs odom 推算位姿的差值 = 漂移纠正量
```

### 启动命令

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```

**就绪标志**：日志出现 `Registering sensor: [Custom Described Lidar]`

### 关键参数

| 参数 | 默认值 | 说明 |
|------|------|------|
| `scan_topic` | `/scan` | 与我们的激光雷达话题一致 |
| `online_async` | 异步在线模式 | 持续建图并发布，适合探索未知环境 |
| `use_sim_time` | `true` | 使用 Gazebo 的 `/clock` 而非系统时钟 |

---

## 四、成本图 — nav2_costmap_2d

### 概念

成本图 = 占用的代价网格。每个格子存 0–254 的代价：

| 值 | 含义 |
|------|------|
| 0 | 空闲，可以走 |
| 1–127 | 有代价，但可通过 |
| 128–252 | 靠近障碍物，尽量绕开 |
| 253–254 | 致命障碍物，绝对不走 |
| 255 | 未知区域 |

### 两层架构

```
  /map（SLAM 输出）────────────→ global_costmap
                                     │  坐标系：map
                                     │  大小：全地图
                                     │  更新：1 Hz
                                     │  图层：static_layer（地图）
                                     │       obstacle_layer（障碍物扫描）
                                     │       inflation_layer（膨胀）
                                     │  足迹：圆形（robot_radius=0.3）
                                     │  用途：全局路径规划
                                     │
                                     ▼
                                /plan（全局路径）
                                     │
  /odom（里程计）────────────→ local_costmap
                                     │  坐标系：odom
                                     │  大小：3×3m 滑动窗口
                                     │  更新：5 Hz
                                     │  图层：voxel_layer（3D 体素）
                                     │       inflation_layer（膨胀）
                                     │  足迹：矩形（polygon footprint）
                                     │  用途：局部避障、轨迹优化
                                     │
                                     ▼
                              /local_plan（局部轨迹）
```

### 各图层作用

| 图层 | 功能 | 依赖 |
|------|------|------|
| `static_layer` | 将 SLAM 地图 `/map` 直接拷贝到成本图 | 需要 SLAM 运行 |
| `obstacle_layer` | 将 2D 激光扫描标记为障碍物，支持光线追踪清除 | `/scan`（LaserScan） |
| `voxel_layer` | 3D 体素层，标记障碍物高度信息，处理悬空/低矮物体 | `/scan` 或 PointCloud2 |
| `inflation_layer` | 围绕障碍物按 `inflation_radius` 膨胀，指数衰减代价 | 前面层的输出 |
| `range_layer` | 声呐/红外等 1D 测距传感器 | Range topic |

---

## 五、机器人足迹配置

### 配置文件

新建 `config/nav2_params.yaml`（从 Nav2 默认参数复制并修改）：

### 局部 costmap：矩形多边形

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      footprint: "[ [0.21, 0.195], [0.21, -0.195], [-0.21, -0.195], [-0.21, 0.195] ]"
```

四个点围成的矩形：长 0.42m × 宽 0.39m，贴合 sam_bot 外形，留小量安全边距。

### 全局 costmap：圆形

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      robot_radius: 0.3
```

矩形对角线 = √(0.21² + 0.195²) ≈ 0.286m，取 0.3m 加安全边距。

### 选型理由

| | 局部 costmap（矩形） | 全局 costmap（圆形） |
|------|------|------|
| 规划器 | DWB 控制器 | NavFn（A*/Dijkstra） |
| 碰撞检测 | 多边形精确检查 | 网格单元格圆形近似 |
| 是否需要真实形状 | **需要**：局部避障要求高 | **不需要**：网格算法只查格点 |
| 计算开销 | 局部窗口小（3m²），开销可接受 | 全地图圆形极快 |

---

## 六、规划器和控制器选型

### 当前配置（nav2_params.yaml 默认值）

| 服务器 | 插件 | 算法 |
|------|------|------|
| `planner_server` | `nav2_navfn_planner::NavfnPlanner` | A* / Dijkstra 网格搜索 |
| `controller_server` | `dwb_core::DWBLocalPlanner` | 改进动态窗口法（DWA） |

### 为什么这个组合适合 sam_bot

```
sam_bot = 差速驱动 + 矩形机身 + 室内环境

  NavFn（全局）:
    ✅ 差速驱动可原地旋转 → 任何角度的路径都能执行
    ✅ 室内地图网格化 → 搜索效率高
    ✅ 圆形足迹 → 简化碰撞检查
    ↓ 输出全局路径

  DWB（局部）:
    ✅ 差速驱动 → 候选轨迹 = (线速度, 角速度) 组合
    ✅ 矩形足迹 → 多边形碰撞精确
    ✅ 9 个 Critic 评分 → 综合最优轨迹
    ↓ 输出 /cmd_vel
```

### DWB 工作流程

```
 /local_costmap + /odom + 全局路径
        │
        ▼
  TrajectoryGenerator（生成候选轨迹）
    遍历各种 (v, ω) 组合 → 模拟前向 2.5s 内的轨迹
        │
        ▼
  9 个 Critic 插件评分:
    ├── ObstacleFootprintCritic  ← 碰撞风险
    ├── PathAlignCritic          ← 是否沿全局路径
    ├── PathDistCritic           ← 离路径终点距离
    ├── GoalAlignCritic          ← 朝向最终目标
    ├── GoalDistCritic           ← 离全局目标距离
    ├── OscillationCritic        ← 防止来回震荡
    ├── RotateToGoalCritic       ← 原地旋转对齐目标
    ├── BaseObstacleCritic       ← 底座碰撞
    └── PreferForwardCritic       ← 倾向前进（不倒车）
        │
        ▼
  总分最高的轨迹 → /cmd_vel（geometry_msgs/Twist）
```

### 可选算法一览

| 算法 | 支持机型 | 适用场景 |
|------|------|------|
| **NavFn** | 圆形差速/全向 | 室内、网格搜索 |
| **Smac 2D** | 圆形差速/全向 | 多分辨率、更平滑 |
| **Theta Star** | 圆形差速/全向 | 带视野线的非离散路径 |
| **Smac Hybrid-A*** | 非圆形/阿克曼/腿式 | 需要转弯限制 + 全尺寸碰撞 |
| **Smac Lattice** | 非圆形/全向/阿克曼 | 运动约束路径 |
| **DWB** | 差速/全向 | **动态避障，最常用** |
| **TEB** | 差分/全向/阿克曼/腿 | 时空最优 |
| **RPP** | 差分/阿克曼/腿 | 精确路径跟踪 |
| **MPPI** | 全支持 | 现代采样 MPC |
| **VP** | 差分/阿克曼/腿 | 高速路径跟踪 |

---

## 七、Nav2 导航栈启动

### 完整三步启动

#### 终端 1：机器人 + Gazebo
```bash
cd ~/桌面/nav
killall -9 gzserver gzclient 2>/dev/null
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch sam_bot_description display.launch.py
```

**此终端启动的节点和输出**：
| 进程 | 输出 |
|------|------|
| Gazebo + sam_bot | 物理仿真，5 个传感器插件运行 |
| `robot_state_publisher` | `/tf_static`：base_link → 各传感器（static xforms） |
| `joint_state_publisher` | `/joint_states`：轮子关节角度 |
| `ekf_node` | `/tf`：odom → base_link（融合 `/odom` + `/imu`） |
| `rviz2` | 3D 可视化 |

#### 终端 2：SLAM 建图/定位
```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```

等日志出现 `Registering sensor: [Custom Described Lidar]`。

**此终端启动的节点和输出**：
| 节点 | 输出 |
|------|------|
| `async_slam_toolbox_node` | `/map`：全局栅格地图 |
| | `/tf`：map → odom（扫描匹配纠正里程计漂移） |

#### 终端 3：Nav2 导航栈
```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch nav2_bringup navigation_launch.py \
  params_file:=/home/jiaxintang/桌面/nav/install/sam_bot_description/share/sam_bot_description/config/nav2_params.yaml \
  use_sim_time:=true
```

**此终端启动的 Nav2 节点**：
| 节点 | 功能 |
|------|------|
| `controller_server` | DWB 局部控制器，发布 `/cmd_vel` |
| `planner_server` | NavFn 全局规划器，发布 `/plan` |
| `behavior_server` | 恢复行为：spin、backup、wait |
| `bt_navigator` | 行为树导航引擎 |
| `smoother_server` | 路径平滑 |
| `velocity_smoother` | 速度平滑（防急加速/急刹） |
| `waypoint_follower` | 多点导航 |
| `global_costmap` | 全局成本图 |
| `local_costmap` | 局部成本图 |
| `lifecycle_manager_navigation` | 自动激活/停用各生命周期节点 |

### 足迹简化演示模式

如果只想验证足迹而不建图，把终端 2 的 SLAM 替换为静态变换：
```bash
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 map odom
```
这样 `map→odom` 固定不变，不需 SLAM，足迹也能在 RViz 中显示。

---

## 八、完整数据流

```
                    ┌──────────────┐
                    │ slam_toolbox │ ← /scan（360°激光雷达，5Hz）
                    └──────┬───────┘
                           │ /map（实时栅格地图）
                           │ /tf: map → odom（扫描匹配纠正）
                           ▼
  ┌──────────────────────────────────────────────────────┐
  │                    Nav2 导航栈                        │
  │                                                      │
  │  /map ──→ global_costmap ──→ planner_server（NavFn）    │
  │               │                   │                   │
  │         圆形半径 0.3           /plan（全局路径）          │
  │                                 │                     │
  │  /odom ──→ local_costmap ──→ controller_server（DWB）  │
  │               │                   │                   │
  │         矩形 footprint           /cmd_vel              │
  └───────────────│───────────────────│───────────────────┘
                  │                   ▼
  ┌───────────────│───────────────────────────────────────┐
  │               │     sam_bot（Gazebo 仿真）              │
  │               │                                       │
  │               └──→ 差速驱动 ← /cmd_vel                  │
  │                        │                              │
  │                    轮子转动                             │
  │                        │                              │
  │                    反算里程计                            │
  │                        │                              │
  │                        ├──→ /odom（nav_msgs/Odometry）  │
  │                        │                              │
  │  IMU ──────────────────→ /imu（sensor_msgs/Imu）        │
  │  激光雷达 ──────────────→ /scan                          │
  │  深度摄像头 ────────────→ /depth_camera/points          │
  │  关节发布 ──────────────→ /joint_states                 │
  └──────────────────────────────────────────────────────┘
                           │
                           ▼
  ┌──────────────────────────────────────────────────────┐
  │                    融合层                             │
  │                                                      │
  │  ekf_node ← /odom + /imu                             │
  │      └──→ /odometry/filtered（平滑里程计）              │
  │      └──→ /tf: odom → base_link                      │
  │                                                      │
  │  robot_state_publisher ← URDF（xacro 解析）            │
  │      └──→ /tf_static: base_link → 各传感器坐标          │
  └──────────────────────────────────────────────────────┘
```

---

## 九、TF 变换树（完整）

```
  map（全局固定，SLAM 起点）
    ↑ slam_toolbox 发布（scan-to-map matching 持续纠正）
  odom（里程计原点，连续平滑）
    ↑ ekf_node 发布（融合 /odom + /imu）
  base_footprint（地面投影，避障圆心）
    ↑ robot_state_publisher 发布（URDF static：z = -(wheel_radius+wheel_zoff) = -0.15m）
  base_link（机器人主体中心）
    ├── lidar_link           ← 激光雷达坐标系（z=0.25m）
    ├── camera_link          ← 摄像头壳体
    │   └── camera_depth_frame  ← 深度图/点云坐标系
    ├── imu_link             ← IMU 坐标系（z=0.01m）
    ├── drivewhl_l_link      ← 左轮（continuous 旋转）
    ├── drivewhl_r_link      ← 右轮（continuous 旋转）
    └── front_caster         ← 前脚轮（低摩擦）
```

**缺失任何一环的后果**：
- `map→odom` 缺失 → AMCL 无法定位，costmap 不知道机器人在哪
- `odom→base_link` 缺失 → costmap 报 "Timed out waiting for transform from base_link to odom"
- `base_link→lidar_link` 缺失 → 激光雷达数据坐标错误，SLAM 建图畸变

---

## 十、RViz 可视化验证

| 元素 | 添加方式 | Fixed Frame | 含义 |
|------|------|------|------|
| `/map` | By topic → Map | map | SLAM 建立的栅格地图 |
| `/global_costmap/costmap` | By topic → Map | map | 全局成本图（含障碍物膨胀） |
| `/local_costmap/costmap` | By topic → Map，Color Scheme: costmap | odom | 局部滑动成本图 |
| `/global_costmap/published_footprint` | By topic → Polygon | map | 圆形足迹（半径 0.3m） |
| `/local_costmap/published_footprint` | By topic → Polygon | odom | 矩形足迹（0.42×0.39m） |
| `/plan` | By topic → Path | map | 全局路径（蓝色粗线） |
| `/local_plan` | By topic → Path | odom | 局部轨迹（绿色细线） |
| TF | Displays → TF | — | 所有坐标系轴 |
| RobotModel | Displays → RobotModel | base_link | 机器人 3D 模型 |
| `/scan` | By topic → LaserScan | odom | 激光雷达点云 |
| `/my_marker` | By topic → Marker | odom | 3D 体素网格（障碍物高度） |

---

## 十一、踩坑记录

### 坑 1：话题命名空间不匹配
**现象**：Nav2 启动后 `local_costmap` 反复报 "Timed out waiting for transform from base_link to odom"。

**原因**：URDF 中使用了 `<namespace>/demo</namespace>`，话题为 `/demo/odom`、`/demo/cmd_vel`，但 Nav2 默认读 `/odom`、`/cmd_vel`。

**解决**：删除所有 `<namespace>` 标签，话题标准化。同步修改 `ekf.yaml`。

### 坑 2：多终端 DDS 发现失败
**现象**：TF 树为空 `frame_yaml='[]'`，`/tf_static` 发布者 0。三个终端的节点互相看不到。

**原因**：`ROS_LOCALHOST_ONLY=1` 只在终端 1 设了，终端 2/3 尝试多播但网卡不支持。

**解决**：每个终端都加 `export ROS_LOCALHOST_ONLY=1`。推荐写入 `~/.bashrc`。

### 坑 3：SLAM 与 Nav2 启动顺序
**现象**：Nav2 先启动 → 报 `/map` 不存在 → costmap 初始化失败。

**原因**：`global_costmap` 的 `static_layer` 依赖 `/map`，必须 SLAM 先运行。

**解决**：严格按顺序启动 — Gazebo → SLAM → Nav2。

---

## 十二、项目文件清单（当前状态）

```
桌面/nav/
├── .gitignore                          # 排除 build/ install/ log/
├── day1.md                             # Day 1 记录
├── day2.md                             # Day 2 记录
├── day3.md                             # Day 3 记录（本文件）
└── sam_bot_description/
    ├── CMakeLists.txt
    ├── package.xml
    ├── config/
    │   ├── ekf.yaml                    # EKF 融合配置
    │   └── nav2_params.yaml            # Nav2 导航参数（含足迹）
    ├── launch/
    │   └── display.launch.py           # 主启动文件
    ├── rviz/
    │   └── config.rviz                 # RViz 布局
    ├── world/
    │   └── my_world.sdf               # Gazebo 世界（红色立方体 + 蓝色球体）
    └── src/
        └── description/
            ├── sam_bot_description.urdf  # 机器人模型（含全部插件）
            └── sam_bot_description.sdf   # SDF 版本（备用）
```

---

## 十三、启动命令速查

```bash
# === 终端 1：机器人 + Gazebo（先启动，等 Gazebo 窗口出来） ===
cd ~/桌面/nav
killall -9 gzserver gzclient 2>/dev/null
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch sam_bot_description display.launch.py

# === 终端 2：SLAM（等 "Registering sensor" 日志） ===
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true

# === 终端 3：Nav2 ===
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch nav2_bringup navigation_launch.py \
  params_file:=/home/jiaxintang/桌面/nav/install/sam_bot_description/share/sam_bot_description/config/nav2_params.yaml \
  use_sim_time:=true
```

---

## 十四、下一步

- 生命周期节点管理（Lifecycle Manager）
- 调参：膨胀半径、速度限制、Critic 权重
- 多传感器融合（PointCloud2 加入 costmap）
- 行为树自定义（充电、靠边停等）
