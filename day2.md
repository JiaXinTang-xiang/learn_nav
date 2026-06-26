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

## EKF 融合（robot_localization）

### 输入
- `/demo/odom`：轮式里程计（线速度 X/Y + 角速度 Yaw）
- `/demo/imu`：IMU（仅角速度 Yaw 参与融合）

### 输出
- `/odometry/filtered`：融合后的平滑里程计
- `/accel/filtered`：融合后的加速度
- `/tf`：`odom → base_link` 变换

### 为什么
- 轮式编码器：短距离准，长距离累积漂移
- IMU：角速度短期准，长时间漂移
- EKF 融合两者 → 互补长短，输出平滑连续的定位

---

## 数据流全景

```
  Gazebo 仿真                        ROS 2 节点
  ────────────                       ──────────

  IMU 传感器 ──→ /demo/imu ──────────→ ekf_node ──→ /odometry/filtered
  差速驱动   ──→ /demo/odom ──────────→ ekf_node ──→ /tf (odom→base_link)
  关节发布   ──→ /joint_states         robot_state_publisher ──→ /tf (static)
  激光雷达   ──→ /scan                 (建图/定位/避障用)
  深度摄像头 ──→ /depth_camera/points  (3D 感知用)
             ←── /demo/cmd_vel ─────── Nav2 (规划速度指令)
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
