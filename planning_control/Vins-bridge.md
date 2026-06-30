# Vins-fusion

```c++
    roslaunch vins vins_rviz.launch
    rosrun vins vins_node ~/catkin_ws/src/VINS-Fusion/config/euroc/euroc_mono_imu_config.yaml 
    rosrun loop_fusion loop_fusion_node ~/catkin_ws/src/VINS-Fusion/config/euroc/euroc_mono_imu_config.yaml 
    rosbag play MH_01_easy.bag
```



# Vins-bridge

```c++
roslaunch vins_bridge vins_bridge.launch

```

### 看桥接节点有没有在发布

```
rostopic list | grep vision_pose
```

你应该能看到：

```
/mavros/vision_pose/pose
```

### 看消息是否有数据

```
rostopic echo /mavros/vision_pose/pose
```

如果没数据，说明 **订阅端 `/vins_estimator/odometry` 没数据传进来**。

### 检查 VINS 输出

```
rostopic list | grep vins_estimator
rostopic echo /vins_estimator/odometry -n1
```

- 如果这里有数据 → 桥接应该能转发。

- 如果这里也没数据 → 说明 VINS-Fusion 没在跑。

  

  ## 桥接节点代码没触发回调

  如果 VINS 有数据，但 `/mavros/vision_pose/pose` 没东西，可能是：

  - 话题名字写错（比如 VINS 版本不同，话题是 `/vins_fusion/odometry` 或 `/vins_estimator/pose`）。
  - 桥接代码订阅的和实际不一致。

  👉 建议先用：

  ```
  rostopic list | grep odom
  ```

  确认 VINS 的 odometry 话题名称。

###  确认 VINS 的消息类型

执行：

```
rostopic type /vins_estimator/odometry
```

大概率是 `nav_msgs/Odometry`，但我们要确认。
 如果桥接节点写的订阅类型不对（比如写成 `geometry_msgs/PoseStamped`），回调不会触发。

------

### 手动桥接测试

你可以用 `rostopic echo` 确认一下 `/vins_estimator/odometry` 是真的有数据：

```c++
rostopic echo /vins_estimator/odometry -n1
```

如果这里能看到 `pose.pose.position`，那就说明 VINS 数据没问题

订阅 nav_msgs/Odometry → 提取 pose.pose → 转换成 geometry_msgs/PoseStamped → 发布到 /mavros/vision_pose/pose

## **确认 VINS 话题是否发布**

```
rostopic list | grep pose
```

- 典型 VINS 位姿话题：
  - `/vins_estimator/pose` 或 `/vins_estimator/odom`

## **检查桥接节点是否收到数据**

```
rostopic echo /mavros/vision_pose/pose
```


说明：

1. **VINS-Fusion 位姿已经成功通过 `vins_bridge` 发布到 `/mavros/vision_pose/pose`**
2. PX4 的 MAVROS 插件正在接收视觉定位数据
3. EKF2（PX4 内置滤波器）可以使用这些数据更新无人机状态

## 打开QGC

```c++
cd/qgroundcontrol/build/staging

./qgroundcontrol-start.sh 

//启动mavros
roslaunch mavros px4.launch fcu_url:=/dev/ttyACM3:115200

```

**ROS & MAVROS**

- ROS Noetic (对应 Ubuntu 20.04)

- MAVROS 能连接 PX4：

  ```
  rostopic echo /mavros/state
  ```

  输出 `connected: True`