# Day 1 — ROS 2 Nav2 仿真环境搭建

## 目标
在 Gazebo 中运行 TurtleBot3 + Nav2 导航仿真。

## 环境
- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic 11.10.2
- GPU: NVIDIA GeForce RTX 4050

---

## 踩坑与解决

### 坑 1：gzserver 退出码 255
**现象**：`ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False` 启动后 gzserver 立即崩溃。

**原因**：上一次关闭时残留的 gzserver 进程仍占用端口（11345），新进程 bind 失败。

**解决**：
```bash
pkill -9 gzserver gzclient
```

### 坑 2：local_costmap 报 `odom` 坐标系缺失
**现象**：
```
Timed out waiting for transform from base_link to odom:
Invalid frame ID "odom" passed to canTransform
```

**原因链条**：
1. `models.gazebosim.org` 在国内无法访问
2. Gazebo 启动时尝试连接在线模型数据库，卡住 60+ 秒
3. `spawn_entity.py` 只有 30 秒超时 → 超时退出
4. 机器人从未被放入 Gazebo → diff_drive 插件未加载 → 没有 `/odom` → costmap 报错

**解决**（三个必须的环境变量）：
```bash
export TURTLEBOT3_MODEL=waffle
export GAZEBO_MODEL_PATH=/opt/ros/humble/share/turtlebot3_gazebo/models:/usr/share/gazebo-11/models
export GAZEBO_MODEL_DATABASE_URI=""   # 阻止在线查询，只走本地
```

### 坑 3：`Goal was rejected by server`
**原因**：RViz 中还没点 "Start" 按钮激活 Nav2 lifecycle，就设了导航目标。

**正确流程**：
1. 点击 RViz 左下角 **"Start"** 按钮
2. 用 **"2D Pose Estimate"** 在地图上设初始位姿
3. 等粒子云和 costmap 出现
4. 再用 **"Navigation2 Goal"** 设导航目标

---

## URDF 教程 — sam_bot_description

按照 Nav2 文档的 "First-Time Robot Setup Guide" 完成了第一个 URDF 机器人模型。

### 项目结构
```
桌面/nav/sam_bot_description/
├── CMakeLists.txt
├── package.xml
├── launch/
│   └── display.launch.py
├── rviz/
│   └── config.rviz
└── src/
    └── description/
        └── sam_bot_description.urdf
```

### 机器人构成
- **base_link**：主体，青色盒子 (0.42×0.31×0.18m)
- **base_footprint**：地面投影虚链接（Nav2 用于避障计算）
- **drivewhl_l / drivewhl_r**：两个差速驱动后轮（continuous 关节）
- **front_caster**：前方球形脚轮（fixed 关节）
- 物理属性：质量、惯量、碰撞区域

### 启动命令
```bash
source /opt/ros/humble/setup.bash
source ~/桌面/nav/install/setup.bash
ros2 launch sam_bot_description display.launch.py
```

---

## 常用命令备忘

| 操作 | 命令 |
|------|------|
| 清残留进程 | `pkill -9 gzserver gzclient` |
| 启动 TB3 仿真 | `ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False` |
| 手动 spawn 机器人 | `ros2 run gazebo_ros spawn_entity.py -entity <name> -file <sdf> -x -2 -y -0.5 -z 0.01` |
| 查 TF 树 | `ros2 run tf2_tools view_frames` |
| 查话题 | `ros2 topic list` |
| 查服务 | `ros2 service list` |
| 编译工作区 | `colcon build` |




好的，我逐文件详细解释。

1. URDF 文件 (sam_bot_description.urdf)
URDF = Unified Robot Description Format，机器人结构描述。Nav2 用它来知道各部件之间的空间关系。

1.1 Xacro 属性常量

<xacro:property name="base_width" value="0.31"/>
<xacro:property name="wheel_radius" value="0.10"/>
<!-- ... -->
xacro 相当于 C 语言的 #define——定义常量，后面用 ${base_width} 引用。好处：改一个数字，所有地方自动更新，不用一个个翻。

1.2 惯量宏

<xacro:macro name="box_inertia" params="m w h d">
  <inertial>
    <mass value="${m}"/>
    <inertia ixx="..." iyy="..." izz="..."/>
  </inertial>
</xacro:macro>
宏 = 可复用的函数模板。三个宏分别计算盒子、圆柱、球体的转动惯量。Gazebo 物理引擎需要这些来做碰撞反弹、加速减速的计算。没有惯量，机器人会在 Gazebo 里直接穿过障碍物。

1.3 base_link — 机器人主体

<link name="base_link">
  <visual>
    <geometry>
      <box size="${base_length} ${base_width} ${base_height}"/>
    </geometry>
    <material name="Cyan">
      <color rgba="0 1.0 1.0 1.0"/>    <!-- 青色 -->
    </material>
  </visual>
  <collision>
    <geometry>
      <box size="${base_length} ${base_width} ${base_height}"/>
    </geometry>
  </collision>
</link>
三个子标签：

标签	用途
<visual>	RViz 显示用的外观（颜色、形状、纹理），不影响物理
<collision>	Gazebo 碰撞检测的边界盒，简化=性能更好
<inertial>	质量、转动惯量，Gazebo 物理计算用
base_link 是坐标系树的根，所有其他部件都相对于它定位。

1.4 base_footprint — 地面投影点

<link name="base_footprint"/>

<joint name="base_joint" type="fixed">
  <parent link="base_link"/>
  <child link="base_footprint"/>
  <origin xyz="0 0 ${-(wheel_radius+wheel_zoff)}" rpy="0 0 0"/>
</joint>
base_footprint 是空链接（无形状），垂直投影到地面的机器人中心。

Nav2 用它来：

计算避障范围（以 base_footprint 为圆心画圆）
判断机器人是否到达目标
全局规划器中做碰撞检查
joint 类型 fixed = 刚性连接，无相对运动。origin 的 z = -(0.10+0.05) = -0.15，即 base_link 中心向下 15cm 投影到地面。

1.5 驱动轮 — 差速驱动

<xacro:macro name="wheel" params="prefix x_reflect y_reflect">
  <link name="${prefix}_link">
    <visual>...</visual>
    <collision>...</collision>
    <xacro:cylinder_inertia m="0.5" r="${wheel_radius}" h="${wheel_width}"/>
  </link>

  <joint name="${prefix}_joint" type="continuous">
    <parent link="base_link"/>
    <child link="${prefix}_link"/>
    <origin xyz="...${-wheel_zoff}" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>    <!-- 绕 Y 轴旋转 -->
  </joint>
</xacro:macro>

<xacro:wheel prefix="drivewhl_l" x_reflect="-1" y_reflect="1" />   <!-- 左轮 -->
<xacro:wheel prefix="drivewhl_r" x_reflect="-1" y_reflect="-1" />  <!-- 右轮 -->
宏定义 + 两次调用 = 左右两轮。

joint 类型 continuous = 无限旋转关节（没有角度限制），绕 Y 轴转。这就是差速驱动的核心——左右轮速不同 → 机器人转弯。

x_reflect="-1" 表示左轮在 x 轴负方向（机器人后方），y_reflect="1" 表示左轮在 y 轴正方向（左侧）。

1.6 前脚轮

<joint name="caster_joint" type="fixed">
  <origin xyz="${caster_xoff} 0 ${-(base_height/2)}" />
</joint>
球形脚轮，fixed 连接——它不驱动，只是支撑。在 Gazebo 仿真中会作为被动滚动件。

1.7 完整的 TF 变换树

base_link ─── base_footprint (↓ 15cm 到地面)
    │
    ├── drivewhl_l_link (后方左侧, continuous 旋转)
    ├── drivewhl_r_link (后方右侧, continuous 旋转)
    └── front_caster (前方, 支撑)
Nav2 用 base_link → base_footprint → map 这条链来确定机器人在世界中的位置。

2. Launch 文件 (display.launch.py)

robot_state_publisher_node = Node(
    package='robot_state_publisher',
    executable='robot_state_publisher',
    parameters=[{'robot_description': Command(['xacro ', LaunchConfiguration('model')])}]
)
三个节点各司其职：

节点	作用
robot_state_publisher	读取 URDF，发布所有 fixed joint 的 TF（base_link → base_footprint、base_link → front_caster 等）
joint_state_publisher	发布 非 fixed joint 的 TF（drivewhl_l、drivewhl_r 的 continuous 旋转）
joint_state_publisher_gui	提供滑动条 GUI 手动调关节角度（调试用）
两个 publisher 配合：joint_state_publisher 发布 /joint_states，robot_state_publisher 接收并解释成 TF 变换广播出去。


URDF 文件 ──xacro解析──> robot_description ──robot_state_publisher──> /tf
                              │
              joint_state_publisher ──> /joint_states
3. RViz 配置 (config.rviz)

Fixed Frame: base_link    # 所有显示相对于 base_link

Displays:
  - Grid               # 地面网格参考线
  - RobotModel         # 根据 /robot_description 渲染 3D 模型
  - TF                 # 显示所有坐标轴（每个 link 一个轴）
Fixed Frame: base_link 意味着 RViz 相机的参考系固定在机器人的 base_link 上——移动视角时围绕机器人中心旋转。

4. 包配置 (package.xml + CMakeLists.txt)

<!-- package.xml -->
<exec_depend>robot_state_publisher</exec_depend>
<exec_depend>joint_state_publisher_gui</exec_depend>
<exec_depend>rviz</exec_depend>
<exec_depend>xacro</exec_depend>
exec_depend = 运行时依赖，rosdep 和 apt 用于确保这些包已安装。


# CMakeLists.txt
install(
  DIRECTORY src launch rviz
  DESTINATION share/${PROJECT_NAME}
)
把 URDF、launch、rviz 配置复制到安装目录，ros2 launch 才能找到它们。

下一步（教程后续）
当前 URDF 只够在 RViz 里看，Gazebo 仿真还需要加 SDF 插件：


<!-- 差速驱动插件：发布 /odom、/tf、接收 /cmd_vel -->
<plugin name="diff_drive" filename="libgazebo_ros_diff_drive.so">
  <odometry_frame>odom</odometry_frame>
  <robot_base_frame>base_footprint</robot_base_frame>
  <command_topic>cmd_vel</command_topic>
</plugin>

<!-- 激光雷达插件 -->
<plugin name="laser" filename="libgazebo_ros_ray_sensor.so">
  <frame_name>base_scan</frame_name>
  <output_type>sensor_msgs/LaserScan</output_type>
</plugin>
加上这些后，机器人在 Gazebo 里就能：接收 /cmd_vel → 轮子转动 → 发布 /odom → Nav2 拿到里程计 → costmap 正常工作 → 完成自主导航。

这就是 TurtleBot3 的 waffle.model 已经帮你做好了的事情——我们折腾的那三个环境变量就是让它能正常加载。