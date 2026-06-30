# FAST-LIO2 + EGO-Planner Gazebo 仿真集成策略

> 写给 vibe coding：每个 Phase 是一个独立可验证的里程碑，
> 每个 Step 是一次 commit 粒度的操作。**验证通过再往下走**。

---

## 数据流全景

```
┌─────────────────────────────────────────────────────────────────────┐
│ Gazebo (urban_vins_lio_world / white_obstacle_world)                │
│   iris_stereo_lidar 模型:                                           │
│     Mid-360 LiDAR → /livox/lidar (PointCloud2 @10Hz)               │
│     D435 深度相机  → /d435/depth/points (PointCloud2 @30Hz)         │
│     IMU 200Hz     → /uav/imu/data (sensor_msgs/Imu)                │
└──────────┬────────────────────┬─────────────────────────────────────┘
           │ LiDAR + IMU        │ depth cloud
           ▼                    │
┌─────────────────────┐         │
│ FAST-LIO2           │         │
│  输入:              │         │
│   /livox/lidar      │         │
│   /uav/imu/data     │         │
│  输出:              │         │
│   /Odometry ────────┼─────────┼──────────┐
│   /cloud_registered ─┼─────────┤          │
└─────────────────────┘         │          │
                                ▼          ▼
                     ┌─────────────────────────────┐
                     │ EGO-Planner                  │
                     │  输入:                       │
                     │   odom ← /Odometry           │
                     │   cloud ← /cloud_registered  │
                     │          或 /d435/depth/points│
                     │   goal  ← /move_base_simple/ │
                     │           goal (RViz 2D Nav) │
                     │  输出:                       │
                     │   /planning/pos_cmd          │
                     │   (quadrotor_msgs/           │
                     │    PositionCommand)           │
                     └──────────────┬───────────────┘
                                    │ pos / vel / acc
                                    ▼
                     ┌─────────────────────────────┐
                     │ ego_bridge.py                │
                     │  PositionCommand             │
                     │  → mavros setpoint_position  │
                     │    + setpoint_velocity       │
                     │  @ 50Hz                      │
                     └──────────────┬───────────────┘
                                    │ OFFBOARD
                                    ▼
                     ┌─────────────────────────────┐
                     │ PX4 SITL → Gazebo actuators │
                     └─────────────────────────────┘
```

---

## Phase 0: 环境基线确认 (30 min)

> 目标：确保 ginger 基础仿真正常跑、传感器出数据

### Step 0.1 — 部署 ginger 并编译

```bash
cd ~/catkin_ws/src/ginger
bash deploy_ginger.sh
cd ~/catkin_ws && catkin build
source devel/setup.bash
```

### Step 0.2 — 启动基础仿真，验证传感器

```bash
# 终端 1: 启动仿真 (城市场景)
ginger urban

# 终端 2: 验证传感器 topic 存在
rostopic list | grep -E "d435|mid360|imu"
# 期望输出:
#   /d435/depth/points
#   /d435/infra1/image_rect_raw
#   /d435/infra2/image_rect_raw
#   /mid360/scan           ← 内置 ray sensor (LaserScan)
#   /uav/imu/data

# 检查频率
rostopic hz /uav/imu/data          # 应 ~200Hz
rostopic hz /d435/depth/points     # 应 ~30Hz
rostopic hz /mid360/scan           # 应 ~10Hz
```

### Step 0.3 — 验证 MAVROS

```bash
rostopic echo /mavros/state -n 1
# 看到 connected: True, armed: False, mode: "MANUAL"
```

**✅ Phase 0 通过标准**: 三个传感器都出数据，MAVROS 连接正常。

---

## Phase 1: LiDAR 点云升级 (1-2 hr)

> 目标：把 Mid-360 从 LaserScan 升级为 PointCloud2，FAST-LIO 才能用

### 问题分析

你的 SDF 里 Mid-360 用的是 `libgazebo_ros_laser.so` 插件，输出 `sensor_msgs/LaserScan`（2D 扫描）。但 FAST-LIO2 需要的是 `sensor_msgs/PointCloud2`（3D 点云）。

**两条路可选**（推荐 A）：

#### 路线 A — 安装 Livox 仿真插件（推荐，效果最真实）

```bash
# install_sensor_plugins.sh 已经覆盖了这步
cd ~/catkin_ws/src/ginger/uav_sim_platform
bash install_sensor_plugins.sh
cd ~/catkin_ws && catkin build
```

安装后 Mid-360 会用 `livox_laser_simulation` 插件，输出 `/livox/lidar` (PointCloud2)，
带非重复扫描模式的花瓣图案，更接近真实硬件。

#### 路线 B — 用 gazebo_ros_block_laser 或 point cloud 转换

如果 Livox 插件编译有问题，改 SDF 插件为 `libgazebo_ros_block_laser.so`（直接出 PointCloud2）：

### Step 1.1 — 修改 model.sdf 的 LiDAR 插件

如果走路线 B（Livox 插件没装成功的备用方案），编辑 model.sdf：

```xml
<!-- 替换 mid360 sensor 的 plugin 段 -->
<plugin name="mid360_cloud_plugin" filename="libgazebo_ros_block_laser.so">
  <robotNamespace>/mid360</robotNamespace>
  <topicName>points</topicName>
  <frameName>mid360_link</frameName>
  <updateRate>10.0</updateRate>
  <gaussianNoise>0.02</gaussianNoise>
  <maxRange>40.0</maxRange>
  <minRange>0.1</minRange>
</plugin>
```

这样 topic 变成 `/mid360/points` (PointCloud2)。后面配 FAST-LIO 时对应修改。

### Step 1.2 — 验证 3D 点云

```bash
ginger urban

# 另一终端
rostopic list | grep -E "livox|mid360"
# 路线 A: /livox/lidar
# 路线 B: /mid360/points

rostopic hz /livox/lidar      # 应 ~10Hz
rostopic echo /livox/lidar --noarr -n 1 | head -5
# 确认 header.frame_id = "mid360_link"
# 确认有 x,y,z 字段

# RViz 可视化验证
rviz &
# Add → PointCloud2 → Topic: /livox/lidar
# Fixed Frame: map
# 应看到 360° 的 3D 散点
```

**✅ Phase 1 通过标准**: `/livox/lidar` (或 `/mid360/points`) 输出 PointCloud2，RViz 可视化正常。

---

## Phase 2: FAST-LIO2 编译与配置 (1-2 hr)

> 目标：FAST-LIO2 跑起来，输出 /Odometry

### Step 2.1 — 克隆编译 FAST-LIO2

```bash
cd ~/catkin_ws/src

# FAST-LIO2
git clone https://github.com/hku-mars/FAST_LIO.git
cd FAST_LIO
git submodule update --init

# 依赖: livox_ros_driver (FAST-LIO 的 CMakeLists 里 find 了它)
cd ~/catkin_ws/src
git clone https://github.com/Livox-SDK/livox_ros_driver.git

# 依赖: Sophus (如果没有)
sudo apt-get install -y ros-noetic-sophus 2>/dev/null || {
    cd ~/catkin_ws/src
    git clone https://github.com/strasdat/Sophus.git
    cd Sophus && mkdir build && cd build
    cmake .. -DBUILD_TESTS=OFF
    make -j$(nproc) && sudo make install
}

# 编译
cd ~/catkin_ws
catkin build fast_lio
```

**常见编译坑**:
- `Eigen` 版本冲突：`sudo apt install libeigen3-dev` 确保 3.3+
- `PCL` 版本：Noetic 自带 PCL 1.10，够用
- `ikd-Tree` 在 submodule 里，确保 `git submodule update --init`

### Step 2.2 — 创建仿真专用 FAST-LIO 配置文件

在 `uav_sim_platform/config/` 下创建：

**文件: `fastlio_mid360_sim.yaml`**

```yaml
common:
    lid_topic: "/livox/lidar"          # Livox 插件输出
    # lid_topic: "/mid360/points"      # 备选: block_laser 路线
    imu_topic: "/uav/imu/data"
    time_sync_en: false                 # 仿真里时间戳已同步
    time_offset_lidar_to_imu: 0.0

preprocess:
    lidar_type: 1                       # 1=Livox, 2=Velodyne, 3=Ouster
    scan_line: 6                        # Mid-360 仿真用 6 线
    blind: 0.5                          # 近距盲区 (仿真可以小一点)
    feature_extract_enable: false       # FAST-LIO2 默认不提特征
    point_filter_num: 3                 # 每 N 个点取 1 个 (降采样)

mapping:
    acc_cov: 0.1                        # 加速度计噪声协方差
    gyr_cov: 0.1                        # 陀螺仪噪声协方差
    b_acc_cov: 0.0001                   # 加速度计偏置随机游走
    b_gyr_cov: 0.0001                   # 陀螺仪偏置随机游走
    fov_degree: 360                     # Mid-360 全向
    det_range: 40.0                     # 最大探测距离
    extrinsic_est_en: false             # 仿真里外参已知，不需要在线标定
    extrinsic_T: [0.0, 0.0, -0.04]     # base_link → mid360_link 平移
    extrinsic_R: [1, 0, 0,
                  0, 1, 0,
                  0, 0, 1]              # 无旋转

publish:
    path_en: true
    scan_publish_en: true               # 发布配准后的点云
    dense_publish_en: true
    scan_bodyframe_pub_en: false

pcd_save:
    pcd_save_en: false
    interval: -1
```

**关键参数说明** (vibe coding 时最容易搞错的):

| 参数 | 错了会怎样 | 怎么确认对了 |
|---|---|---|
| `lidar_type: 1` | 设成 2(Velodyne) 会解析不了点云格式，直接没输出 | rostopic echo /Odometry 有数据 |
| `lid_topic` | topic 名不匹配 → 没有点云输入 → FAST-LIO 卡在等待 | 终端看 "LiDAR data received" 日志 |
| `imu_topic` | 同理 | "IMU data received" 日志 |
| `extrinsic_T` | LiDAR-IMU 外参错 → 点云建图会歪/漂 | RViz 看 /cloud_registered 和 /Odometry path 是否合理 |
| `extrinsic_est_en: false` | 仿真里外参精确已知，开了反而引入噪声 | |
| `point_filter_num: 3` | 太大(10+)→点太稀疏建图差; 太小(1)→CPU爆 | htop 看 CPU，RViz 看点云密度 |

### Step 2.3 — 创建 FAST-LIO launch 文件

**文件: `launch/fastlio.launch`**

```xml
<launch>
    <arg name="config" default="$(find uav_sim_platform)/config/fastlio_mid360_sim.yaml"/>
    <arg name="rviz" default="false"/>

    <node pkg="fast_lio" type="fastlio_mapping" name="fastlio_mapping"
          output="screen" required="true">
        <rosparam command="load" file="$(arg config)"/>
    </node>

    <!-- FAST-LIO 输出的 odom frame_id 是 "camera_init"，
         需要桥接到 TF 树的 map → base_link -->
    <node pkg="tf2_ros" type="static_transform_publisher"
          name="tf_map_to_camera_init"
          args="0 0 0 0 0 0 map camera_init"/>

    <node if="$(arg rviz)" pkg="rviz" type="rviz" name="rviz_fastlio"
          args="-d $(find uav_sim_platform)/rviz/fastlio.rviz"/>
</launch>
```

### Step 2.4 — 验证 FAST-LIO2

```bash
# 终端 1: 仿真
ginger urban

# 终端 2: FAST-LIO
roslaunch uav_sim_platform fastlio.launch rviz:=true

# 终端 3: 验证
rostopic hz /Odometry              # 应 ~10Hz (与 LiDAR 同频)
rostopic hz /cloud_registered      # 应 ~10Hz

# 终端 4: 让飞机起飞动一下 (offboard_control 或手动)
# FAST-LIO 需要运动才能初始化，静止太久会退化
rosrun uav_sim_platform offboard_control.py
# 或
# rosrun mavros mavcmd takeoffcur 0 0 3
```

**排查**:
- FAST-LIO 卡住不动？→ 检查 `rostopic echo /livox/lidar --noarr -n 1`，确认有数据
- 点云建图明显漂移？→ `extrinsic_T` 的符号/方向搞反了
- 疯狂打 "IMU data is not" 日志？→ IMU topic 错了

**✅ Phase 2 通过标准**: `/Odometry` 持续输出，RViz 里 `/cloud_registered` 能看到逐步建出的 3D 地图，飞机移动时里程计路径合理。

---

## Phase 3: EGO-Planner 编译与配置 (1-2 hr)

> 目标：EGO-Planner 跑起来，能接收目标点并规划轨迹

### Step 3.1 — 克隆编译 EGO-Planner

```bash
cd ~/catkin_ws/src

# 推荐用 ego-planner-swarm (功能更全，单机也能用)
git clone https://github.com/ZJU-FAST-Lab/ego-planner-swarm.git

# 编译 (用单线程避免内存爆)
cd ~/catkin_ws
catkin build ego_planner -j1
```

**常见编译坑**:
- `Armadillo` 缺失: `sudo apt install libarmadillo-dev`
- 如果编译报 `quadrotor_msgs` 找不到: ego-planner-swarm 自带，确保整个 repo 都在 src 下
- NLopt 版本: ego-planner-swarm 内置了，不需要额外装

### Step 3.2 — 创建仿真专用 EGO-Planner 配置

核心是把 EGO-Planner 的输入源从它默认的 "简化仿真器" 切换到 "真实 Gazebo+FAST-LIO"。

**文件: `config/ego_planner_sim.yaml`**

```yaml
# ========== 感知输入 ==========
# EGO-Planner 需要: (1) 自身位姿  (2) 周围点云

# 方案 A: 用 FAST-LIO 的输出 (推荐, 最接近真实)
sdf_map:
  # 点云输入 — FAST-LIO 配准后的局部点云
  cloud_topic: "/cloud_registered"
  # 也可以用深度相机:
  # cloud_topic: "/d435/depth/points"

  # 地图参数
  map_size_x: 40.0
  map_size_y: 40.0
  map_size_z: 5.0
  resolution: 0.1                      # 栅格分辨率 10cm
  obstacles_inflation: 0.3             # 膨胀半径 (机身尺寸 + 安全余量)
  local_bound_inflate: 1.0
  local_map_margin: 50
  ground_height: -0.3
  # 深度相机滤波参数 (仿真里噪声小，阈值可以放宽)
  depth_filter_tolerance: 0.15
  depth_filter_maxdist: 8.0
  depth_filter_mindist: 0.2
  depth_filter_margin: 1

# ========== 里程计输入 ==========
odom:
  # 方案 A: FAST-LIO 里程计 (推荐)
  odom_topic: "/Odometry"
  # 方案 B: MAVROS 直接出 (用 PX4 EKF2, 仿真里也能用)
  # odom_topic: "/mavros/local_position/odom"

# ========== 规划参数 ==========
planner:
  max_vel: 2.0                          # 最大速度 m/s (仿真先别太快)
  max_acc: 3.0                          # 最大加速度 m/s^2
  max_jerk: 10.0                        # 最大 jerk
  feasibility_tolerance: 0.05
  planning_horizon: 7.5                 # 规划视野 m
  use_distinctive_trajs: true
  drone_id: 0
  
optimization:
  # B-spline 优化权重
  lambda_smooth: 1.0
  lambda_obs: 10.0                      # 障碍惩罚 (仿真里可以大一点)
  lambda_feas: 1.0
  lambda_fitness: 1.0
  dist0: 0.6                            # 障碍距离阈值
  max_iteration_num: 3
  algorithm1: 15                        # LBFGS
  algorithm2: 11                        # ALM
```

### Step 3.3 — 创建 EGO-Planner launch 文件

**文件: `launch/ego_planner_sim.launch`**

```xml
<launch>
    <!-- ========== 参数 ========== -->
    <arg name="drone_id" default="0"/>
    <arg name="map_size_x" default="40.0"/>
    <arg name="map_size_y" default="40.0"/>
    <arg name="map_size_z" default="5.0"/>
    <arg name="odom_topic" default="/Odometry"/>
    <arg name="cloud_topic" default="/cloud_registered"/>
    <arg name="max_vel" default="2.0"/>
    <arg name="max_acc" default="3.0"/>
    <arg name="obj_num" default="0"/>
    <arg name="rviz" default="true"/>

    <!-- ========== EGO-Planner 节点 ========== -->
    <node pkg="ego_planner" type="ego_planner_node" name="ego_planner"
          output="screen">

        <!-- 感知 -->
        <remap from="~grid_map/odom" to="$(arg odom_topic)"/>
        <remap from="~grid_map/cloud" to="$(arg cloud_topic)"/>

        <!-- 地图 -->
        <param name="grid_map/resolution" value="0.1"/>
        <param name="grid_map/map_size_x" value="$(arg map_size_x)"/>
        <param name="grid_map/map_size_y" value="$(arg map_size_y)"/>
        <param name="grid_map/map_size_z" value="$(arg map_size_z)"/>
        <param name="grid_map/local_update_range_x" value="5.5"/>
        <param name="grid_map/local_update_range_y" value="5.5"/>
        <param name="grid_map/local_update_range_z" value="4.5"/>
        <param name="grid_map/obstacles_inflation" value="0.3"/>
        <param name="grid_map/local_map_margin" value="50"/>
        <param name="grid_map/ground_height" value="-0.1"/>

        <!-- 深度相机参数 (用 D435 点云时需要) -->
        <param name="grid_map/cx" value="424.0"/>
        <param name="grid_map/cy" value="240.0"/>
        <param name="grid_map/fx" value="425.0"/>
        <param name="grid_map/fy" value="425.0"/>
        <param name="grid_map/use_depth_filter" value="true"/>
        <param name="grid_map/depth_filter_tolerance" value="0.15"/>
        <param name="grid_map/depth_filter_maxdist" value="8.0"/>
        <param name="grid_map/depth_filter_mindist" value="0.2"/>
        <param name="grid_map/depth_filter_margin" value="1"/>
        <param name="grid_map/cloud_to_map_en" value="true"/>
        <param name="grid_map/frame_id" value="map"/>

        <!-- 规划 -->
        <param name="planner_node/planner/max_vel" value="$(arg max_vel)"/>
        <param name="planner_node/planner/max_acc" value="$(arg max_acc)"/>
        <param name="planner_node/planner/max_jerk" value="10.0"/>
        <param name="planner_node/planner/feasibility_tolerance" value="0.05"/>
        <param name="planner_node/planner/planning_horizon" value="7.5"/>
        <param name="planner_node/planner/use_distinctive_trajs" value="true"/>
        <param name="planner_node/planner/drone_id" value="$(arg drone_id)"/>

        <!-- 优化 -->
        <param name="optimization/lambda_smooth" value="1.0"/>
        <param name="optimization/lambda_obs" value="10.0"/>
        <param name="optimization/lambda_feas" value="1.0"/>
        <param name="optimization/lambda_fitness" value="1.0"/>
        <param name="optimization/dist0" value="0.6"/>
        <param name="optimization/max_iteration_num" value="3"/>
        <param name="optimization/algorithm1" value="15"/>
        <param name="optimization/algorithm2" value="11"/>

        <!-- 不用 ego-planner 自带的仿真器, 用 Gazebo -->
        <param name="manager/use_geometric_path" value="false"/>
    </node>

    <!-- ========== RViz ========== -->
    <node if="$(arg rviz)" pkg="rviz" type="rviz" name="rviz_ego"
          args="-d $(find uav_sim_platform)/rviz/ego_planner.rviz"/>
</launch>
```

### Step 3.4 — 验证 EGO-Planner 地图构建

```bash
# 终端 1: 仿真
ginger urban

# 终端 2: FAST-LIO
roslaunch uav_sim_platform fastlio.launch

# 终端 3: EGO-Planner
roslaunch uav_sim_platform ego_planner_sim.launch

# 终端 4: 起飞
rosrun uav_sim_platform offboard_control.py

# 在 RViz 里:
#   1. 看 GridMap (ego_planner 发布的占据栅格) 有障碍物
#   2. 用 "2D Nav Goal" 工具点一个目标点
#   3. 看 /ego_planner/optimal_trajectory (Marker) 有轨迹线
```

**✅ Phase 3 通过标准**: RViz 能看到障碍栅格图，点 2D Nav Goal 后 EGO-Planner 输出轨迹可视化。

---

## Phase 4: 轨迹执行桥接 (核心！) (2-3 hr)

> 目标：EGO-Planner 的轨迹真正让 PX4 飞出来

### 问题分析

EGO-Planner 输出的是 B-spline 轨迹，采样后发布为:
- `quadrotor_msgs/PositionCommand` → 包含 position, velocity, acceleration, yaw

PX4 能接受的 MAVROS 接口:
- `/mavros/setpoint_position/local` (PoseStamped) — 只有位置
- `/mavros/setpoint_raw/local` (PositionTarget) — 位置+速度+加速度+yaw
- `/mavros/setpoint_raw/attitude` (AttitudeTarget) — 你特技飞行用的那个

对于正常避障飞行（不是特技），用 **`setpoint_raw/local`** 最合适，可以同时下发位置+速度前馈，跟踪效果远好于纯位置。

### Step 4.1 — 创建 EGO-Planner → PX4 桥接节点

**文件: `scripts/ego_bridge.py`**

```python
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ego_bridge.py — EGO-Planner 轨迹 → PX4 MAVROS 执行桥接。

订阅 EGO-Planner 的 PositionCommand，转为 MAVROS setpoint 下发。
包含完整的 OFFBOARD 切换、解锁、起飞、悬停保护流程。

用法:
  rosrun uav_sim_platform ego_bridge.py
  rosrun uav_sim_platform ego_bridge.py --hover_alt 2.5 --max_vel 3.0

话题连线:
  订阅: /planning/pos_cmd (quadrotor_msgs/PositionCommand)
  发布: /mavros/setpoint_raw/local (mavros_msgs/PositionTarget)
"""
import argparse
import math
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import (CommandBool, CommandBoolRequest,
                              SetMode, SetModeRequest)
from nav_msgs.msg import Odometry


class EgoBridge:
    """把 EGO-Planner 的 PositionCommand 转为 MAVROS 指令。"""

    def __init__(self, args):
        rospy.init_node("ego_bridge")

        self.hover_alt = args.hover_alt
        self.max_vel = args.max_vel
        self.rate_hz = args.rate
        self.cmd_timeout = rospy.Duration(args.cmd_timeout)

        # 状态
        self.state = State()
        self.pose = PoseStamped()
        self.last_cmd_time = rospy.Time(0)
        self.got_cmd = False
        self.armed_and_offboard = False
        self.pending_cmd = None  # 最新的 PositionCommand

        # Publisher
        self.setpoint_pub = rospy.Publisher(
            "/mavros/setpoint_raw/local", PositionTarget, queue_size=10)
        self.pos_pub = rospy.Publisher(
            "/mavros/setpoint_position/local", PoseStamped, queue_size=10)

        # Subscriber
        rospy.Subscriber("/mavros/state", State,
                         lambda m: setattr(self, "state", m))
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped,
                         lambda m: setattr(self, "pose", m))

        # 订阅 EGO-Planner 输出
        # 兼容两种消息类型
        try:
            from quadrotor_msgs.msg import PositionCommand
            rospy.Subscriber("/planning/pos_cmd", PositionCommand,
                             self._cmd_cb)
            rospy.loginfo("订阅 /planning/pos_cmd (PositionCommand)")
        except ImportError:
            rospy.logwarn("quadrotor_msgs 未安装，尝试用 Odometry 话题替代")
            rospy.Subscriber("/planning/odom_cmd", Odometry,
                             self._odom_cmd_cb)

        # MAVROS 服务
        rospy.wait_for_service("/mavros/cmd/arming", timeout=30)
        rospy.wait_for_service("/mavros/set_mode", timeout=30)
        self.arm_srv = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.mode_srv = rospy.ServiceProxy("/mavros/set_mode", SetMode)

    def _cmd_cb(self, msg):
        """处理 EGO-Planner 的 PositionCommand。"""
        self.pending_cmd = msg
        self.last_cmd_time = rospy.Time.now()
        self.got_cmd = True

    def _odom_cmd_cb(self, msg):
        """备用: 从 Odometry 消息提取位置速度。"""
        # 简单包装成类似 PositionCommand 的结构
        class FakeCmd:
            pass
        cmd = FakeCmd()
        cmd.position = msg.pose.pose.position
        cmd.velocity = msg.twist.twist.linear
        cmd.acceleration = type('', (), {'x': 0, 'y': 0, 'z': 0})()
        cmd.yaw = 0.0
        cmd.yaw_dot = 0.0
        self.pending_cmd = cmd
        self.last_cmd_time = rospy.Time.now()
        self.got_cmd = True

    def _make_pos_msg(self, x, y, z, yaw=0.0):
        m = PoseStamped()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = "map"
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = z
        m.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.orientation.w = math.cos(yaw / 2.0)
        return m

    def _make_target_msg(self, cmd):
        """PositionCommand → PositionTarget (位置+速度+加速度前馈)。"""
        m = PositionTarget()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = "map"
        m.coordinate_frame = PositionTarget.FRAME_LOCAL_NED

        # 同时下发位置 + 速度 + 加速度 + yaw
        m.type_mask = (PositionTarget.IGNORE_YAW_RATE)

        m.position.x = cmd.position.x
        m.position.y = cmd.position.y
        m.position.z = cmd.position.z

        # 速度前馈 (限幅保护)
        vx = np.clip(cmd.velocity.x, -self.max_vel, self.max_vel)
        vy = np.clip(cmd.velocity.y, -self.max_vel, self.max_vel)
        vz = np.clip(cmd.velocity.z, -self.max_vel, self.max_vel)
        m.velocity.x = vx
        m.velocity.y = vy
        m.velocity.z = vz

        # 加速度前馈
        m.acceleration_or_force.x = cmd.acceleration.x
        m.acceleration_or_force.y = cmd.acceleration.y
        m.acceleration_or_force.z = cmd.acceleration.z

        # yaw
        m.yaw = getattr(cmd, 'yaw', 0.0)

        return m

    def _reached(self, x, y, z, tol=0.5):
        d = self.pose.pose.position
        return (d.x - x)**2 + (d.y - y)**2 + (d.z - z)**2 < tol * tol

    def wait_fcu(self):
        r = rospy.Rate(2)
        while not rospy.is_shutdown() and not self.state.connected:
            r.sleep()
        rospy.loginfo("FCU connected")

    def takeoff(self):
        """起飞到悬停高度，切 OFFBOARD + 解锁。"""
        rate = rospy.Rate(self.rate_hz)
        hover = self._make_pos_msg(0, 0, self.hover_alt)

        # 预热 setpoint (PX4 要求 OFFBOARD 切换前有持续 setpoint)
        for _ in range(100):
            hover.header.stamp = rospy.Time.now()
            self.pos_pub.publish(hover)
            rate.sleep()

        last_req = rospy.Time.now()
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            if self.state.mode != "OFFBOARD" and now - last_req > rospy.Duration(2):
                self.mode_srv(SetModeRequest(custom_mode="OFFBOARD"))
                last_req = now
            elif not self.state.armed and now - last_req > rospy.Duration(2):
                self.arm_srv(CommandBoolRequest(value=True))
                last_req = now

            hover.header.stamp = rospy.Time.now()
            self.pos_pub.publish(hover)

            if (self.state.mode == "OFFBOARD" and self.state.armed
                    and self._reached(0, 0, self.hover_alt)):
                rospy.loginfo("起飞完成, 等待 EGO-Planner 指令...")
                self.armed_and_offboard = True
                return True
            rate.sleep()
        return False

    def run(self):
        """主循环: 转发 EGO-Planner 指令，超时则悬停保护。"""
        self.wait_fcu()
        if not self.takeoff():
            return

        rate = rospy.Rate(self.rate_hz)
        hover_pos = None

        while not rospy.is_shutdown():
            now = rospy.Time.now()

            if self.got_cmd and (now - self.last_cmd_time) < self.cmd_timeout:
                # 有新的规划指令 → 转发
                cmd = self.pending_cmd
                self.setpoint_pub.publish(self._make_target_msg(cmd))
                hover_pos = None  # 清除悬停记忆
            else:
                # 超时没收到新指令 → 就地悬停保护
                if hover_pos is None:
                    d = self.pose.pose.position
                    hover_pos = self._make_pos_msg(d.x, d.y,
                                                    max(d.z, self.hover_alt))
                    if self.got_cmd:
                        rospy.logwarn("EGO-Planner 指令超时 (%.1fs), 悬停保护",
                                      self.cmd_timeout.to_sec())
                hover_pos.header.stamp = rospy.Time.now()
                self.pos_pub.publish(hover_pos)

            rate.sleep()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hover_alt", type=float, default=2.5)
    ap.add_argument("--max_vel", type=float, default=3.0)
    ap.add_argument("--rate", type=float, default=50.0)
    ap.add_argument("--cmd_timeout", type=float, default=0.5,
                    help="超过此时间没收到新 cmd 就悬停 (s)")
    args, _ = ap.parse_known_args(rospy.myargv()[1:])
    EgoBridge(args).run()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
```

### Step 4.2 — 创建一体化 launch

**文件: `launch/fastlio_ego.launch`**

```xml
<launch>
    <!-- ========== 参数 ========== -->
    <arg name="world" default="$(find uav_sim_platform)/worlds/white_obstacle_world.world"/>
    <arg name="gui" default="true"/>
    <arg name="rviz" default="true"/>
    <arg name="hover_alt" default="2.5"/>
    <arg name="max_vel" default="2.0"/>
    <arg name="odom_topic" default="/Odometry"/>
    <arg name="cloud_topic" default="/cloud_registered"/>

    <!-- ========== Gazebo + PX4 + MAVROS ========== -->
    <include file="$(find uav_sim_platform)/launch/sim_platform.launch">
        <arg name="world" value="$(arg world)"/>
        <arg name="gui" value="$(arg gui)"/>
        <arg name="rviz" value="false"/>
    </include>

    <!-- ========== FAST-LIO2 ========== -->
    <include file="$(find uav_sim_platform)/launch/fastlio.launch">
        <arg name="rviz" value="false"/>
    </include>

    <!-- ========== EGO-Planner ========== -->
    <include file="$(find uav_sim_platform)/launch/ego_planner_sim.launch">
        <arg name="odom_topic" value="$(arg odom_topic)"/>
        <arg name="cloud_topic" value="$(arg cloud_topic)"/>
        <arg name="max_vel" value="$(arg max_vel)"/>
        <arg name="rviz" value="false"/>
    </include>

    <!-- ========== 轨迹执行桥接 ========== -->
    <node pkg="uav_sim_platform" type="ego_bridge.py" name="ego_bridge"
          output="screen"
          args="--hover_alt $(arg hover_alt) --max_vel $(arg max_vel)"/>

    <!-- ========== 统一 RViz ========== -->
    <node if="$(arg rviz)" pkg="rviz" type="rviz" name="rviz_all"
          args="-d $(find uav_sim_platform)/rviz/fastlio_ego.rviz"/>
</launch>
```

### Step 4.3 — 创建 RViz 配置

**文件: `rviz/fastlio_ego.rviz`**

需要显示的 topic:

| Display | Topic | 作用 |
|---|---|---|
| PointCloud2 | /cloud_registered | FAST-LIO 配准点云 (3D地图) |
| Odometry | /Odometry | FAST-LIO 里程计 |
| Path | /path | FAST-LIO 轨迹 |
| MarkerArray | /ego_planner/optimal_list | EGO-Planner 轨迹可视化 |
| Marker | /ego_planner/goal_point | 目标点 |
| GridCells 或 PointCloud2 | /ego_planner/grid_map/occupancy_inflate | 膨胀后的占据栅格 |
| PoseStamped | /mavros/local_position/pose | PX4 实际位姿 |
| TF | - | 坐标变换树 |

Fixed Frame 设为 `map`。

用 RViz 的 "2D Nav Goal" 工具发目标点 → 发到 `/move_base_simple/goal`
→ EGO-Planner 内部接收并规划。

**注意**: ego-planner-swarm 默认可能监听的是自己定义的 goal topic。
需要在 launch 中加 remap 或写一个小 relay 节点:

```xml
<!-- goal 话题转发 -->
<node pkg="topic_tools" type="relay" name="goal_relay"
      args="/move_base_simple/goal /ego_planner/goal"/>
```

### Step 4.4 — 全链路验证

```bash
# 一条命令全起来
roslaunch uav_sim_platform fastlio_ego.launch

# 等待:
#   1. Gazebo 加载完毕
#   2. PX4 SITL 连接
#   3. ego_bridge 打印 "FCU connected" → "起飞完成, 等待 EGO-Planner 指令..."
#   4. FAST-LIO 打印 "LiDAR data received"

# 在 RViz 里:
#   1. 确认看到点云地图和飞机位姿
#   2. 点 "2D Nav Goal"，在障碍物另一侧点一个目标
#   3. 观察: EGO-Planner 生成绿色轨迹线 → 飞机开始沿轨迹飞 → 自动避障
```

**✅ Phase 4 通过标准**: 在 RViz 点目标 → EGO-Planner 规划出避障轨迹 → 飞机实际飞过去并绕过障碍物。

---

## Phase 5: 注册到 ginger 快捷命令 (15 min)

### Step 5.1 — 更新 scenes.list

在 `config/scenes.list` 追加:

```
ego_urban|urban_vins_lio_world.world|0.0|0.0|0.1|0.0|px4|FAST-LIO + EGO-Planner 城市
ego_white|white_obstacle_world.world|0.0|0.0|0.1|0.0|px4|FAST-LIO + EGO-Planner 白障碍
```

### Step 5.2 — 在 ginger launcher 里加入 ego 模式

在 `deploy_ginger.sh` 的 launcher case 分支中添加:

```bash
    ego|ego_planner)
        world="${1:-urban_vins_lio_world.world}"; [ "$#" -gt 0 ] && shift || true
        max_vel="${1:-2.0}";                       [ "$#" -gt 0 ] && shift || true
        echo -e "${YELLOW}FAST-LIO + EGO-Planner ($world, max_vel=$max_vel)${NC}"
        roslaunch uav_sim_platform fastlio_ego.launch \
            world:="$UAV_SIM/worlds/$world" max_vel:="$max_vel" "$@"
        ;;
```

使用:

```bash
ginger ego                            # 默认城市场景
ginger ego white_obstacle_world.world  # 白障碍场景
ginger ego urban_vins_lio_world.world 3.0  # 最大速度 3 m/s
```

---

## Phase 6: 调优与排坑清单

### 6.1 — EGO-Planner 看不到障碍

| 可能原因 | 诊断 | 修复 |
|---|---|---|
| cloud_topic 不匹配 | `rostopic hz /cloud_registered` 无数据 | 检查 FAST-LIO 是否正常; 备选用 `/d435/depth/points` |
| 点云坐标系不对 | RViz 里点云飘在奇怪位置 | 检查 `frame_id`，确认 map → camera_init TF 存在 |
| EGO 栅格分辨率太粗 | 小障碍物被忽略 | `resolution` 从 0.1 降到 0.05 |
| 点云太稀疏 | FAST-LIO 的 `point_filter_num` 太大 | 降到 1-2 |

### 6.2 — 飞机跟踪轨迹时振荡

| 可能原因 | 诊断 | 修复 |
|---|---|---|
| 速度前馈和位置指令冲突 | 飞机在目标点附近来回晃 | 降低 `max_vel`; 增大 `cmd_timeout` |
| MAVROS setpoint 频率不够 | `rostopic hz /mavros/setpoint_raw/local` < 20Hz | 提高 ego_bridge `--rate` |
| PX4 位置环增益不匹配 | 延迟大、超调 | 调 `MPC_XY_P`, `MPC_Z_P` |

### 6.3 — FAST-LIO 里程计漂移

| 可能原因 | 诊断 | 修复 |
|---|---|---|
| LiDAR 点太少 | 空旷场景特征不够 | 换 urban 场景; 或同时融合 D435 点云 |
| IMU 噪声参数不匹配 | 协方差报警 | 调 `acc_cov` / `gyr_cov` |
| 外参 T 方向搞反 | 建图明显歪 | 打印 TF: `rosrun tf tf_echo base_link mid360_link` |

### 6.4 — 性能优化

```bash
# 查看 CPU 瓶颈
htop

# 如果 Gazebo 帧率低:
#   降低 LiDAR 分辨率: 360 samples → 180
#   降低 D435 分辨率: 848x480 → 424x240
#   关闭 Gazebo GUI: gui:=false

# 如果 FAST-LIO 占用过高:
#   point_filter_num: 3 → 5
#   scan_line: 6 → 4

# 如果 EGO-Planner 规划太慢:
#   resolution: 0.1 → 0.15
#   planning_horizon: 7.5 → 5.0
#   max_iteration_num: 3 → 2
```

---

## Phase 7: 进阶——深度相机直接驱动 (可选)

如果不想折腾 FAST-LIO，EGO-Planner 也可以直接用 D435 深度点云 + MAVROS 里程计:

```xml
<!-- 精简版: 不用 FAST-LIO -->
<arg name="odom_topic" default="/mavros/local_position/odom"/>
<arg name="cloud_topic" default="/d435/depth/points"/>
```

这条路更简单但有局限:
- PX4 EKF2 里程计在仿真里靠 GPS + 加速度计，漂移比 FAST-LIO 大
- D435 视场角只有 87°×58°，侧面和后面看不到
- 适合验证 EGO-Planner 本身的规划逻辑，不适合复杂环境

---

## 文件创建清单 (vibe coding checklist)

```
✅ Phase 0: 无需新建文件
✅ Phase 1: 运行 install_sensor_plugins.sh (已存在)
✅ Phase 2: 新建 ↓
   [ ] config/fastlio_mid360_sim.yaml
   [ ] launch/fastlio.launch
   [ ] rviz/fastlio.rviz
✅ Phase 3: 新建 ↓
   [ ] config/ego_planner_sim.yaml (参考, 实际参数可能在 launch 里)
   [ ] launch/ego_planner_sim.launch
   [ ] rviz/ego_planner.rviz
✅ Phase 4: 新建 ↓
   [ ] scripts/ego_bridge.py            ← 核心桥接节点
   [ ] launch/fastlio_ego.launch        ← 一键全家桶
   [ ] rviz/fastlio_ego.rviz            ← 统一可视化
✅ Phase 5: 修改 ↓
   [ ] config/scenes.list               ← 加两行
   [ ] deploy_ginger.sh                 ← 加 ego case
```

---

## 致命陷阱速查

1. **FAST-LIO 的 frame_id 是 `camera_init` 不是 `map`** — 必须加 static TF 桥接
2. **EGO-Planner 内置了自己的简化仿真器** — 确保关掉它，用 Gazebo 的真实物理
3. **`libgazebo_ros_laser.so` 只出 2D LaserScan** — FAST-LIO 要 3D PointCloud2
4. **ego-planner-swarm 的 goal topic** 和标准 move_base 不一样 — 需要 relay
5. **PX4 OFFBOARD 切换前必须有 2 秒持续 setpoint** — ego_bridge 里的预热不能删
6. **FAST-LIO 静止时会退化** — 飞机起飞后要先动一下才能正常初始化
7. **Gazebo 时间和 ROS 时间** — 确保 `use_sim_time: true`，否则 TF 全乱
