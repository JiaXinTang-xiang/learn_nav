# Day 2 — sam_bot 仿真机器人完整搭建

## 目标
从零搭建一个完整的差速驱动机器人仿真模型，包含传感器、里程计、EKF 融合，并在 Gazebo 中运行。

## 环境
- Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11.10.2

---

## 项目结构

```
桌面/nav/sam_bot_description/
├── CMakeLists.txt
├── package.xml
├── config/
│   └── ekf.yaml                          # EKF 融合配置
├── launch/
│   └── display.launch.py                 # 主启动文件
├── rviz/
│   └── config.rviz                       # RViz 布局
├── world/
│   └── my_world.sdf                      # Gazebo 世界（含测试物体）
└── src/
    └── description/
        ├── sam_bot_description.urdf      # 机器人模型（含所有插件）
        └── sam_bot_description.sdf       # SDF 版本（备用）
```

---

## 机器人模型（URDF）

### 链接与关节

| 链接 | 类型 | 说明 |
|------|------|------|
| `base_link` | 主体 | 青色盒子 0.42×0.31×0.18m |
| `base_footprint` | 虚链接 | 地面投影，Nav2 避障圆心 |
| `drivewhl_l` / `drivewhl_r` | continuous | 差速驱动后轮，绕 Y 轴无限旋转 |
| `front_caster` | fixed | 前方球形脚轮，低摩擦被动滚动 |
| `imu_link` | fixed | IMU 传感器安装位 |
| `lidar_link` | fixed | 360° 激光雷达，距 base_link 0.25m 高 |
| `camera_link` | fixed | 深度摄像头，前方 0.215m |
| `camera_depth_frame` | fixed | 深度图/点云坐标系 |

### Gazebo 插件

| 插件 | 输入 | 输出 |
|------|------|------|
| `libgazebo_ros_diff_drive.so` | `/demo/cmd_vel` | `/demo/odom`、轮子转动 |
| `libgazebo_ros_imu_sensor.so` | — | `/demo/imu`（含噪声模型） |
| `libgazebo_ros_joint_state_publisher.so` | — | `/joint_states` |
| `libgazebo_ros_ray_sensor.so` | — | `/scan`（LaserScan，360°） |
| `libgazebo_ros_camera.so` | — | `/depth_camera/points`、`/depth_camera/image_raw` |

---

## 各模块详细说明

### 1. 差速驱动插件（`libgazebo_ros_diff_drive.so`）

```xml
<plugin name='diff_drive' filename='libgazebo_ros_diff_drive.so'>
  <left_joint>drivewhl_l_joint</left_joint>
  <right_joint>drivewhl_r_joint</right_joint>
  <wheel_separation>0.4</wheel_separation>      <!-- 左右轮间距 -->
  <wheel_diameter>0.2</wheel_diameter>           <!-- 轮子直径 -->
  <command_topic>demo/cmd_vel</command_topic>    <!-- 接收速度指令 -->
  <odometry_topic>demo/odom</odometry_topic>     <!-- 发布里程计 -->
  <odometry_frame>odom</odometry_frame>
  <robot_base_frame>base_link</robot_base_frame>
  <publish_odom_tf>false</publish_odom_tf>       <!-- 让 ekf_node 来发 TF -->
</plugin>
```

**工作原理**：

```
  Nav2 controller_server 发布 /cmd_vel（geometry_msgs/Twist）
        │   例：linear.x=0.5m/s, angular.z=0.1rad/s
        ▼
  差速驱动插件
        │
        │  左轮转速 = (linear.x - angular.z × separation/2) / radius
        │           = (0.5 - 0.1 × 0.2) / 0.1 =  4.8 rad/s
        │  右轮转速 = (linear.x + angular.z × separation/2) / radius
        │           = (0.5 + 0.1 × 0.2) / 0.1 =  5.2 rad/s
        │  左右转速不同 → 机器人转弯
        │
        ├── 驱动 Gazebo 物理引擎中的轮子关节旋转
        │
        └── 反算里程计：轮子转了多少圈 → 机器人走了多远
             位置 += 速度 × Δt
             朝向 += 角速度 × Δt
             发布 /demo/odom（nav_msgs/Odometry）
```

**没有它**：Nav2 发了 `/cmd_vel` 但轮子不动，机器人原地不动。

**关键参数解读**：
| 参数 | 含义 |
|------|------|
| `wheel_separation` | 左右轮中心间距，影响转弯半径 |
| `wheel_diameter` | 轮径，换算轮子转速→线速度 |
| `publish_odom_tf=false` | 不发布 odom→base_link TF，由 EKF 统一发布 |
| `robot_base_frame` | 里程计参考点，设为 base_link |

---

### 2. IMU 传感器（`libgazebo_ros_imu_sensor.so`）

```xml
<sensor name="imu_sensor" type="imu">
  <update_rate>100</update_rate>          <!-- 100Hz 高频采样 -->
  <imu>
    <angular_velocity>                    <!-- 三轴角速度 -->
      <x><noise ... stddev="2e-4" bias_mean="0.0000075"/></x>
      ...
    </angular_velocity>
    <linear_acceleration>                 <!-- 三轴线加速度 -->
      <x><noise ... stddev="1.7e-2" bias_mean="0.1"/></x>
      ...
    </linear_acceleration>
  </imu>
</plugin>
```

**噪声模型模拟真实传感器不完美**：

| 参数 | 含义 | 效果 |
|------|------|------|
| `stddev` | 高斯噪声标准差 | 每次读数随机抖动 |
| `bias_mean` | 偏置均值 | IMU 静止也有非零读数（零偏） |

**与轮式编码器的互补关系**：

| | 轮式编码器 | IMU |
|------|------|------|
| 优势 | 线速度准确，短距离准 | 角速度高频（100Hz），不受打滑影响 |
| 劣势 | 打滑漂移，长距累积误差 | 积分漂移，几秒角速度偏差累积 |
| 融合策略 | 线速度 X/Y + 角速度 Yaw | 只融合角速度 Yaw 修正朝向 |

**没有它**：轮子打滑时朝向估计错误，定位持续漂移。

---

### 3. EKF 融合（`ekf_node`）

```yaml
ekf_filter_node:
    frequency: 30.0
    publish_tf: true                     # 发布 odom→base_link 的 TF
    odom_frame: odom
    base_link_frame: base_link
    world_frame: odom

    odom0: demo/odom                     # 第 1 输入源：轮式里程计
    odom0_config: [false, false, false,   # X, Y, Z 位置 → 不融合
                   false, false, false,   # roll, pitch, yaw → 不融合
                   true, true, false,     # 线速度 X, Y 融合 ← 核心
                   false, false, true,    # 角速度 Yaw 融合 ← 核心
                   false, false, false]   # 线加速度 → 忽略

    imu0: demo/imu                       # 第 2 输入源：IMU
    imu0_config: [所有 false，只有角速度 Yaw = true]
```

**`odom0_config` 15 位矩阵解读**：

```
位置:  [X, Y, Z,   姿态: r, p, y,    速度: VX,VY,VZ,   角速: ωX,ωY,ωZ,   加速: aX,aY,aZ]
odom0: [f, f, f,   f,   f,   f,      t,   t,   f,      f,   f,   t,       f,   f,   f ]
                                                                              ↑
                                                                    只融合轮子 Yaw 角速度
imu0:  [f, f, f,   f,   f,   f,      f,   f,   f,      f,   f,   t,       f,   f,   f ]
                                                                              ↑
                                                                    只融合 IMU Yaw 角速度
```

**为什么 `publish_tf=true`**：差速驱动设了 `publish_odom_tf=false`，TF 单点由 EKF 发布，避免多个节点抢发 `odom→base_link`。

**没有它**：没有 `odom→base_link`，Nav2 costmap 和 AMCL 全部报 "Timed out waiting for transform"。

---

### 4. 激光雷达（`libgazebo_ros_ray_sensor.so`）

```xml
<sensor name="lidar" type="ray">
  <update_rate>5</update_rate>            <!-- 5Hz 扫描频率 -->
  <ray>
    <scan>
      <horizontal>
        <samples>360</samples>            <!-- 360 采样点 → 1° 分辨率 -->
        <min_angle>0</min_angle>
        <max_angle>6.28</max_angle>       <!-- 360° 全覆盖 -->
      </horizontal>
    </scan>
    <range>
      <min>0.12</min>                     <!-- 12cm 盲区 -->
      <max>3.5</max>                      <!-- 3.5m 最大探测距离 -->
    </range>
    <noise>
      <stddev>0.01</stddev>              <!-- ±1cm 随机噪声 -->
    </noise>
  </ray>
</plugin>
```

**在 Nav2 中的三个消费者**：

```
  激光雷达 ──→ /scan（sensor_msgs/LaserScan）
                    360 个点/帧，每个：(距离, 角度, 强度)
      │
      ├──→ slam_toolbox（建图）
      │    多帧拼接 → 全局地图 /map
      │    帧间匹配 → 推断运动
      │
      ├──→ nav2_amcl（定位）
      │    当前扫描 vs /map → 粒子滤波 → map→odom 变换
      │
      └──→ nav2_costmap_2d（避障）
           扫描点标记为障碍 → 规划器绕开
```

**关键参数**：
| 参数 | 含义 | 影响 |
|------|------|------|
| `samples=360` | 每帧 360 个点 | 1° 角分辨率 |
| `max=3.5m` | 最大距离 | 超 3.5m 看不见 |
| `min=0.12m` | 盲区 | 12cm 内看不见 |
| `stddev=0.01` | 1cm 噪声 | 模拟真实抖动 |

**没有它**：机器人"瞎子"——不能建图、不能定位、不能避障。

---

### 5. 深度摄像头（`libgazebo_ros_camera.so`）

```xml
<sensor name="depth_camera" type="depth">
  <update_rate>30.0</update_rate>         <!-- 30Hz -->
  <camera>
    <horizontal_fov>1.047198</horizontal_fov>  <!-- 60° 视场角 -->
    <image>
      <width>640</width>                  <!-- 640×480 分辨率 -->
      <height>480</height>
    </image>
    <clip>
      <near>0.05</near>                   <!-- 5cm 最近 -->
      <far>3</far>                        <!-- 3m 最远 -->
    </clip>
  </camera>
</plugin>
```

**输出**：

```
  深度摄像头（30Hz）
    │
    ├── /depth_camera/points（PointCloud2）
    │    640×480 = 307,200 个 3D 点/帧
    │    → nav2_costmap_2d：3D 障碍物检测
    │
    └── /depth_camera/image_raw（Image）
        → 可视化或计算机视觉任务
```

**对比**：
| | 激光雷达 | 深度摄像头 |
|------|------|------|
| 类型 | 2D 平面扫描 | 3D 点云 |
| 覆盖 | 360° 全向 | 前方 60° 锥形 |
| 精度 | ±1cm | 随距离下降 |
| 盲区 | 高于/低于扫描面 | 被遮挡区域 |
| 用途 | 建图/定位主力 | 检测桌面边缘等低矮/高空障碍 |

**没有它**：2D 激光雷达看不到桌子边缘（高过扫描面），机器人会撞上。

---

## 完整变换链（Nav2 视角）

```
  map（全局固定原点）
    ↑
    │ nav2_amcl 维护 map → odom（扫描匹配纠正）
    │
  odom（里程计原点，连续但不精确）
    ↑
    │ ekf_node 发布 odom → base_footprint（融合里程计+IMU）
    │
  base_footprint（地面投影，Nav2 避障圆心）
    ↑
    │ robot_state_publisher 发布 base_footprint → base_link（URDF static）
    │
  base_link（主体）
    ├── lidar_link（激光雷达坐标系）
    ├── camera_depth_frame（点云坐标系）
    ├── imu_link（IMU 坐标系）
    ├── drivewhl_l_link / drivewhl_r_link（轮子）
    └── front_caster（脚轮）
```

**缺失任何一环，Nav2 全部报错停摆**。

---

## 数据流全景

```
                      Gazebo 仿真侧                          ROS 2 节点侧
                      ════════════                          ════════════

/clock ─────────────────────────────────────────→ 所有节点统一时间源

IMU 传感器 ──→ /demo/imu ─┬────────────────────→ ekf_node（融合）
                           │                         │
差速驱动   ──→ /demo/odom ─┘                         ├──→ /odometry/filtered（平滑里程计）
                                                     ├──→ /accel/filtered
                                                     └──→ /tf: odom→base_link
关节发布   ──→ /joint_states ─────────────────→ robot_state_publisher ──→ /tf: base_link→各 link（static）

激光雷达   ──→ /scan ───────────────────────────→ slam_toolbox（建图）
                                           ├─────→ nav2_amcl（定位）
                                           └─────→ nav2_costmap_2d（避障）

深度摄像头 ──→ /depth_camera/points ────────────→ nav2_costmap_2d（3D 感知）

差速驱动   ←── /demo/cmd_vel ───────────────────── Nav2 controller_server（规划速度指令）
```

---

## 踩坑与解决

### 坑 1：gzserver 退出码 255 — 端口被占
**原因**：上次关闭的 gzserver 残留进程仍占用端口 11345。

**解决**：
```bash
killall -9 gzserver gzclient
```

### 坑 2：pkill 只能一个参数
`pkill -9 gzserver gzclient` → 报错。改用 `killall -9 gzserver gzclient`。

### 坑 3：多播报错 "Network is unreachable"
**原因**：网卡不支持多播，ROS 2 DDS 尝试发送多播发现消息失败。

**解决**：
```bash
export ROS_LOCALHOST_ONLY=1  # 单机仿真只用 127.0.0.1
```

### 坑 4：激光雷达测不到长方体
**原因**：lidar 初始高度 0.27m，盒子底边 0.35m，光束从下方穿过。

**解决**：
- lidar 高度从 0.12 → 0.25（扫描面 0.27 → 0.40）
- 世界物体中心调到 z=0.4，与扫描面一致

### 坑 5：教程选错版本
**现象**：第一个 Odometry 教程用 `gz-sim-diff-drive-system`、`ros_gz_bridge` 等 Gazebo Modern 插件。

**原因**：Nav2 文档有 "Gazebo"（Jazzy+）和 "Gazebo Classic"（Humble-）两套教程。

**解决**：切换至 Gazebo Classic 版本教程，使用 `libgazebo_ros_*.so` 插件。

---

## 常用命令

| 操作 | 命令 |
|------|------|
| 启动完整仿真 | `ros2 launch sam_bot_description display.launch.py` |
| 移动机器人 | `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/demo/cmd_vel` |
| 查看 TF | `ros2 run tf2_ros tf2_echo odom base_link` |
| 验证传感器 | `ros2 topic list | grep -E "scan\|odom\|imu\|depth"` |
| 查看 EKF 节点 | `ros2 node info /ekf_filter_node` |

---

## 启动命令（完整）
```bash
cd ~/桌面/nav
killall -9 gzserver gzclient 2>/dev/null
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch sam_bot_description display.launch.py
```
