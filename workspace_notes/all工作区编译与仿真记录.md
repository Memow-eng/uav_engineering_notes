# Readme

```c++
给all放在catkin_ws里面编译
    
Errors     << base:make /home/jun/catkin_ws/logs/base/build.make.000.log       
In file included from /home/jun/catkin_ws/src/all/base/src/init.cpp:7:
/home/jun/catkin_ws/src/all/base/src/base/sys/ros/ros.hpp:3:10: fatal error: base/sys/define/define.hpp: 没有那个文件或目录
    3 | #include "base/sys/define/define.hpp"
    
cd ~/catkin_ws/src/all/base

# 把 include 路径从依赖 CMAKE_SOURCE_DIR 改成相对路径
sed -i 's|${CMAKE_SOURCE_DIR}/all/base/src|${CMAKE_CURRENT_SOURCE_DIR}/src|g' CMakeLists.txt
    
cd ~/catkin_ws/src/all

# 批量修复所有 CMakeLists.txt 中的 include 路径
find . -name "CMakeLists.txt" | xargs grep -l "CMAKE_SOURCE_DIR" | while read f; do
    echo "修复: $f"
    sed -i 's|${CMAKE_SOURCE_DIR}/all/|${CMAKE_SOURCE_DIR}/|g' "$f"
done

    
cd ~/catkin_ws/src/all

find . -name "CMakeLists.txt" | while read f; do
    # 把 ${CMAKE_SOURCE_DIR}/all/ 替换成绝对路径
    sed -i "s|\${CMAKE_SOURCE_DIR}/all/|$HOME/catkin_ws/src/all/|g" "$f"
    # 也处理没有 all/ 前缀的情况
    sed -i "s|\${CMAKE_SOURCE_DIR}/base/|$HOME/catkin_ws/src/all/base/|g" "$f"
    sed -i "s|\${CMAKE_SOURCE_DIR}/pos_control/|$HOME/catkin_ws/src/all/pos_control/|g" "$f"
    sed -i "s|\${CMAKE_SOURCE_DIR}/cloud/|$HOME/catkin_ws/src/all/cloud/|g" "$f"
    sed -i "s|\${CMAKE_SOURCE_DIR}/demo/|$HOME/catkin_ws/src/all/demo/|g" "$f"
    sed -i "s|\${CMAKE_SOURCE_DIR}/path_plan/|$HOME/catkin_ws/src/all/path_plan/|g" "$f"
    sed -i "s|\${CMAKE_SOURCE_DIR}/debug/|$HOME/catkin_ws/src/all/debug/|g" "$f"
    echo "已修复: $f"
done

cd ~/catkin_ws && catkin build
    
    
    
[FATAL] [1775528397.514585, 0.000000]: Error: specified file /home/jun/catkin_ws/src/uav_sim_platform/models/iris_d435_mid360/model.sdf does not exist
# 1. 检查目录是否存在
ls ~/catkin_ws/src/uav_sim_platform/models/iris_d435_mid360/

# 如果目录不存在就创建
mkdir -p ~/catkin_ws/src/uav_sim_platform/models/iris_d435_mid360/
# 如果你下载了 model.sdf 但没放对地方
mkdir -p ~/catkin_ws/src/uav_sim_platform/models/iris_d435_mid360/
# 把之前下载的 model.sdf 和 model.config 复制进去
cp ~/Downloads/model.sdf ~/catkin_ws/src/uav_sim_platform/models/iris_d435_mid360/
cp ~/Downloads/model.config ~/catkin_ws/src/uav_sim_platform/models/iris_d435_mid360   
    
# 终端1：用 PX4 自带方式启动（最可靠）
cd ~/PX4-Autopilot
source Tools/simulation/gazebo-classic/setup_gazebo.bash $(pwd) $(pwd)/build/px4_sitl_default
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$(pwd):$(pwd)/Tools/simulation/gazebo-classic/sitl_gazebo-classic

roslaunch px4 mavros_posix_sitl.launch world:=$HOME/catkin_ws/src/uav_sim_platform/worlds/white_obstacle_world.world
```

```c++
# 终端1: 仿真环境
roslaunch uav_sim_platform sim_platform.launch

# 终端2: base 参数 + 飞控核心
roslaunch base config/config.launch
rosrun base init

# 终端3: 点云处理
rosrun cloud get_send_cloud.py

# 终端4: 路径规划避障
rosrun path_plan Lazy_ThetaS_and_VFF_2d_c

# 终端5: 执行飞行任务
rosrun demo demo_simple_path
```

```c++
conda 不兼容问题，解决方法
    
conda deactivate

cd ~/PX4-Autopilot
source Tools/simulation/gazebo-classic/setup_gazebo.bash $(pwd) $(pwd)/build/px4_sitl_default
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$(pwd):$(pwd)/Tools/simulation/gazebo-classic/sitl_gazebo-classic

PX4_SIM_MODEL=iris_sensors roslaunch px4 mavros_posix_sitl.launch world:=$HOME/catkin_ws/src/uav_sim_platform/worlds/white_obstacle_world.world

echo 'alias roswork="conda deactivate 2>/dev/null; source /opt/ros/noetic/setup.bash; source ~/catkin_ws/devel/setup.bash"' >> ~/.bashrc
source ~/.bashrc
    
```

```c++
cd ~/PX4-Autopilot
source Tools/simulation/gazebo-classic/setup_gazebo.bash $(pwd) $(pwd)/build/px4_sitl_default
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$(pwd):$(pwd)/Tools/simulation/gazebo-classic/sitl_gazebo-classic
export PX4_SIM_MODEL=iris_sensors

roslaunch px4 mavros_posix_sitl.launch world:=$HOME/catkin_ws/src/uav_sim_platform/worlds/white_obstacle_world.world


查看传感器数据

rostopic list | grep -E "d435|mid360|imu"
rostopic hz /d435/depth/color/points
rostopic hz /mid360/points

没有传感器数据解决方案
 find ~/PX4-Autopilot -name "iris.sdf" -path "*/models/iris/*" 2>/dev/null
    
/home/jun/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris/iris.sdf
  
最可能的原因是 PX4 目录结构不同。直接找到正确路径：
# 根据上面找到的路径，替换 MODELS_DIR
MODELS_DIR=$(dirname $(dirname $(find ~/PX4-Autopilot -name "iris.sdf" -path "*/models/iris/*" | head -1)))
echo "模型目录: $MODELS_DIR"

# 创建 iris_sensors 模型
mkdir -p "$MODELS_DIR/iris_sensors"
cp ~/Downloads/iris_sensors_model.sdf "$MODELS_DIR/iris_sensors/"
cp ~/Downloads/iris_sensors_model.config "$MODELS_DIR/iris_sensors/model.config"

echo "已安装到: $MODELS_DIR/iris_sensors/"
ls -la "$MODELS_DIR/iris_sensors/"

还是找不到传感器：
    
model.config 里写的是 iris_sensors_model.sdf，但 PX4 默认找的是跟模型同名的 sdf。直接修复——重命名 sdf 文件并确保重新启动：
bashcd ~/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris_sensors

# 重命名为 PX4 能找到的名字
cp iris_sensors_model.sdf iris_sensors.sdf

# 更新 model.config
cat > model.config << 'EOF'
<?xml version="1.0"?>
<model>
  <name>iris_sensors</name>
  <version>1.0</version>
  <sdf version="1.5">iris_sensors.sdf</sdf>
  <description>PX4 iris with D435 and Mid-360</description>
</model>
EOF
    
    
    
    
上面两个方案无效i：
更好的方案——直接把传感器加到 PX4 原版 iris.sdf 里
cp ~/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris/iris.sdf \
   ~/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris/iris.sdf.bak

# 在 iris.sdf 的 </model> 标签前插入传感器定义
cd ~/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris

# 插入 D435 + Mid360 + IMU 传感器
sed -i '/<\/model>/i \
\
    <!-- ===== D435 深度相机 ===== -->\
    <link name="d435_link">\
      <pose>0.08 0 0.0 0 0.175 0</pose>\
      <inertial><mass>0.072</mass><inertia><ixx>3e-5</ixx><iyy>3e-5</iyy><izz>3e-5</izz></inertia></inertial>\
      <visual name="d435_body"><geometry><box><size>0.025 0.09 0.025</size></box></geometry>\
        <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>\
      <sensor name="d435_depth" type="depth"><always_on>true</always_on><update_rate>30</update_rate><visualize>false</visualize>\
        <camera><horizontal_fov>1.518</horizontal_fov><image><width>848</width><height>480</height><format>R_FLOAT32</format></image>\
          <clip><near>0.1</near><far>10.0</far></clip></camera>\
        <plugin name="d435_depth_plugin" filename="libgazebo_ros_openni_kinect.so">\
          <robotNamespace>/d435</robotNamespace><cameraName>depth</cameraName>\
          <imageTopicName>infra1/image_rect_raw</imageTopicName><cameraInfoTopicName>infra1/camera_info</cameraInfoTopicName>\
          <depthImageTopicName>depth/image_rect_raw</depthImageTopicName><depthImageCameraInfoTopicName>depth/camera_info</depthImageCameraInfoTopicName>\
          <pointCloudTopicName>depth/color/points</pointCloudTopicName><frameName>d435_depth_optical_frame</frameName>\
          <pointCloudCutoff>0.1</pointCloudCutoff><pointCloudCutoffMax>10.0</pointCloudCutoffMax>\
          <baseline>0.05</baseline><focalLength>425.0</focalLength></plugin></sensor>\
      <sensor name="d435_color" type="camera"><always_on>true</always_on><update_rate>30</update_rate><visualize>false</visualize>\
        <camera><horizontal_fov>1.204</horizontal_fov><image><width>640</width><height>480</height><format>R8G8B8</format></image>\
          <clip><near>0.1</near><far>100</far></clip></camera>\
        <plugin name="d435_color_plugin" filename="libgazebo_ros_camera.so">\
          <robotNamespace>/d435</robotNamespace><cameraName>color</cameraName>\
          <imageTopicName>image_raw</imageTopicName><cameraInfoTopicName>camera_info</cameraInfoTopicName>\
          <frameName>d435_color_optical_frame</frameName></plugin></sensor>\
      <sensor name="d435_infra1" type="camera"><always_on>true</always_on><update_rate>30</update_rate><visualize>false</visualize>\
        <camera><horizontal_fov>1.518</horizontal_fov><image><width>848</width><height>480</height><format>L8</format></image>\
          <clip><near>0.1</near><far>15</far></clip></camera>\
        <plugin name="d435_ir1" filename="libgazebo_ros_camera.so">\
          <robotNamespace>/d435</robotNamespace><cameraName>infra1</cameraName>\
          <imageTopicName>image_rect_raw</imageTopicName><cameraInfoTopicName>camera_info</cameraInfoTopicName>\
          <frameName>d435_infra1_optical_frame</frameName></plugin></sensor>\
      <sensor name="d435_infra2" type="camera"><pose>0 -0.05 0 0 0 0</pose><always_on>true</always_on><update_rate>30</update_rate><visualize>false</visualize>\
        <camera><horizontal_fov>1.518</horizontal_fov><image><width>848</width><height>480</height><format>L8</format></image>\
          <clip><near>0.1</near><far>15</far></clip></camera>\
        <plugin name="d435_ir2" filename="libgazebo_ros_camera.so">\
          <robotNamespace>/d435</robotNamespace><cameraName>infra2</cameraName>\
          <imageTopicName>image_rect_raw</imageTopicName><cameraInfoTopicName>camera_info</cameraInfoTopicName>\
          <frameName>d435_infra2_optical_frame</frameName><hackBaseline>0.05</hackBaseline></plugin></sensor>\
    </link>\
    <joint name="d435_joint" type="fixed"><parent>base_link</parent><child>d435_link</child></joint>\
\
    <!-- ===== Mid-360 激光雷达 ===== -->\
    <link name="mid360_link">\
      <pose>0 0 -0.04 0 0 0</pose>\
      <inertial><mass>0.265</mass><inertia><ixx>1.5e-4</ixx><iyy>1.5e-4</iyy><izz>2e-4</izz></inertia></inertial>\
      <visual name="mid360_body"><geometry><cylinder><radius>0.0375</radius><length>0.042</length></cylinder></geometry>\
        <material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material></visual>\
      <sensor name="mid360_lidar" type="ray"><always_on>true</always_on><update_rate>10</update_rate><visualize>true</visualize>\
        <ray><scan><horizontal><samples>360</samples><resolution>1</resolution><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal>\
          <vertical><samples>16</samples><resolution>1</resolution><min_angle>-0.1222</min_angle><max_angle>0.9076</max_angle></vertical></scan>\
          <range><min>0.1</min><max>40.0</max><resolution>0.002</resolution></range>\
          <noise><type>gaussian</type><mean>0.0</mean><stddev>0.02</stddev></noise></ray>\
        <plugin name="mid360_plugin" filename="libgazebo_ros_block_laser.so">\
          <robotNamespace>/mid360</robotNamespace><topicName>points</topicName>\
          <frameName>mid360_link</frameName><updateRate>10.0</updateRate></plugin></sensor>\
    </link>\
    <joint name="mid360_joint" type="fixed"><parent>base_link</parent><child>mid360_link</child></joint>\
\
    <!-- ===== IMU 200Hz ===== -->\
    <link name="ext_imu_link">\
      <pose>0 0 0 0 0 0</pose>\
      <inertial><mass>0.001</mass><inertia><ixx>1e-7</ixx><iyy>1e-7</iyy><izz>1e-7</izz></inertia></inertial>\
      <sensor name="ext_imu" type="imu"><always_on>true</always_on><update_rate>200</update_rate>\
        <imu><angular_velocity><x><noise type="gaussian"><mean>0</mean><stddev>0.0003</stddev></noise></x>\
          <y><noise type="gaussian"><mean>0</mean><stddev>0.0003</stddev></noise></y>\
          <z><noise type="gaussian"><mean>0</mean><stddev>0.0003</stddev></noise></z></angular_velocity>\
          <linear_acceleration><x><noise type="gaussian"><mean>0</mean><stddev>0.02</stddev></noise></x>\
          <y><noise type="gaussian"><mean>0</mean><stddev>0.02</stddev></noise></y>\
          <z><noise type="gaussian"><mean>0</mean><stddev>0.02</stddev></noise></z></linear_acceleration></imu>\
        <plugin name="ext_imu_plugin" filename="libgazebo_ros_imu_sensor.so">\
          <robotNamespace>/uav</robotNamespace><topicName>imu/data</topicName>\
          <frameName>ext_imu_link</frameName><updateRateHZ>200.0</updateRateHZ></plugin></sensor>\
    </link>\
    <joint name="ext_imu_joint" type="fixed"><parent>base_link</parent><child>ext_imu_link</child></joint>' iris.sdf

echo "完成！传感器已添加到 iris.sdf"
    
    
    
    
cd ~/PX4-Autopilot
source /opt/ros/noetic/setup.bash
source Tools/simulation/gazebo-classic/setup_gazebo.bash $(pwd) $(pwd)/build/px4_sitl_default
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$(pwd):$(pwd)/Tools/simulation/gazebo-classic/sitl_gazebo-classic

roslaunch px4 mavros_posix_sitl.launch world:=$HOME/catkin_ws/src/uav_sim_platform/worlds/white_obstacle_world.world
 
```

## MPC测试

````c++
# 1. 解压到 all 目录下
cd ~/catkin_ws/src/all
tar xzf nmpc_control.tar.gz

# 2. 编译
cd ~/catkin_ws && catkin build nmpc_control

# 3. 加载参数 + 启动
    
cd ~/PX4-Autopilot
source /opt/ros/noetic/setup.bash
source Tools/simulation/gazebo-classic/setup_gazebo.bash $(pwd) $(pwd)/build/px4_sitl_default
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$(pwd):$(pwd)/Tools/simulation/gazebo-classic/sitl_gazebo-classic
roslaunch px4 mavros_posix_sitl.launch world:=$HOME/catkin_ws/src/uav_sim_platform/worlds/white_obstacle_world.world
    
# 先加载参数
roslaunch ~/catkin_ws/src/all/base/launch/config/config.launch &
sleep 2
rosrun base init
    
source devel/setup.bash
roslaunch nmpc_control config.launch    # 加载参数
    
rosrun nmpc_control nmpc_node           # 启动 NMPC 控制器
rosrun nmpc_control nmpc_demo           # 执行演示飞行
```

**包的结构和与 all 的关系：**
```
all/
├── base/          ← 飞控核心 (offboard, 解锁, 位置发送)
├── pos_control/   ← 位置控制 (POS类, 路径执行)
├── cloud/         ← 点云处理
├── path_plan/     ← 路径规划 (Lazy Theta*)
├── demo/          ← 飞行演示
│
└── nmpc_control/  ← 新增! NMPC 控制器
    ├── src/
    │   ├── nmpc_control/solver/
    │   │   ├── nmpc_solver.hpp    ← NMPC 求解器 (13维动力学 + RK4 + 代价函数)
    │   │   └── l1_adaptive.hpp    ← L1 自适应补偿器
    │   ├── nmpc_node.cpp          ← 主节点 (读 now_pos/aim_pos, 写 set_pos)
    │   └── nmpc_demo.cpp          ← 演示 (类似 demo_simple_path)
    ├── config/config.yaml         ← NMPC 参数 (权重, 频率, 物理参数)
    ├── script/
    │   └── generate_acados_solver.py  ← 阶段二: 生成 acados 高性能求解器
    └── launch/config.launch
        
        
cd ~/catkin_ws/src/all/nmpc_control

sed -i "s|\${CMAKE_SOURCE_DIR}/all/nmpc_control/src|$HOME/catkin_ws/src/all/nmpc_control/src|g" CMakeLists.txt
sed -i "s|\${CMAKE_SOURCE_DIR}/all/pos_control/src|$HOME/catkin_ws/src/all/pos_control/src|g" CMakeLists.txt
sed -i "s|\${CMAKE_SOURCE_DIR}/all/base/src|$HOME/catkin_ws/src/all/base/src|g" CMakeLists.txt
sed -i "s|\${CMAKE_SOURCE_DIR}/all/cloud/src|$HOME/catkin_ws/src/all/cloud/src|g" CMakeLists.txt

cd ~/catkin_ws && catkin build nmpc_control
````

## MPC检测性能

```cassandra
看 NMPC 性能需要对比跟踪误差、响应速度等指标。

最快的方法——直接用 rqt_plot 实时看：
# 新终端：实时画出 位置跟踪误差
rqt_plot /mavros/local_position/pose/pose/position/x /mavros/setpoint_position/local/pose/position/x

更全面的方法——录 bag 然后分析：
# 终端：录制飞行数据
timeout 60 rosbag record -o nmpc_flight \
  /mavros/local_position/pose \
  /mavros/setpoint_position/local \
  /mavros/local_position/velocity_local \
  /mavros/imu/data \
  /nmpc/predicted_path
录完后用 plotjuggler 分析（比 rqt_plot 好用很多）：

# 安装
sudo apt install ros-noetic-plotjuggler-ros
# 打开
rosrun plotjuggler plotjuggler
然后拖入 bag 文件，可以画出：
实际位置 vs 目标位置（跟踪误差）
速度曲线（响应速度）
NMPC 预测轨迹 vs 实际轨迹（预测精度）
```

