# Fast-drone 250

## Mavros连接正常

```c++
roslaunch mavros px4.launch
rostopic hz /mavros/imu/data_raw，确认飞控传输的imu频率在200hz左右
```

## 检查realense驱动正常

```c++
roslaunch realsense2_camera rs_camera.launch enable_infra1:=true enable_infra2:=true
    
roslaunch realsense2_camera rs_camera.launch
```

## 修改相机内参

```c++
//查看相机数据
rostopic echo /camera/infra2/camera_info
rostopic echo /camera/infra1/camera_info

```



## Vins参数设置

```c++
进入realflight_modules/VINS_Fusion/config/

驱动realsense后，rostopic echo /camera/infra1/camera_info，把其中的K矩阵中的fx,fy,cx,cy填入left.yaml和right.yaml

在home目录创建vins_output文件夹(如果你的用户名不是fast-drone，需要修改config内的vins_out_path为你实际创建的文件夹的绝对路径)

修改fast-drone-250.yaml的body_T_cam0和body_T_cam1的data矩阵的第四列为你的无人机上的相机相对于飞控的实际外参，单位为米，顺序为x/y/z，第四项是1，不用改
```

## 相机外参标定

```c++
cd ~/catkin_ws
source devel/setup.bash   
cd ~/Fast-Drone-250/
source devel/setup.bash
sh ~/Fast-Drone-250/shfiles/rspx4.sh
    
rostopic echo /vins_fusion/imu_propagate
  
rqt_image_view
    
    
拿起飞机沿着场地尽量缓慢地行走，场地内光照变化不要太大，灯光不要太暗，不要使用会频闪的光源，尽量多放些杂物来增加VINS用于匹配的特征点
把vins_output/extrinsic_parameter.txt里的内容替换到fast-drone-250.yaml的body_T_cam0和body_T_cam1
重复上述操作直到走几圈后VINS的里程计数据偏差收敛到满意值（一般在0.3米内）
```


## 验证

```c++
cd ~/catkin_ws
source devel/setup.bash   
cd ~/Fast-Drone-250/
source devel/setup.bash
sh ~/Fast-Drone-250/shfiles/rspx4.sh
    
rostopic echo /vins_fusion/imu_propagate

cd ~/Fast-Drone-250/  
source devel/setup.bash
roslaunch ego_planner single_run_in_exp.launch
    
cd ~/Fast-Drone-250/
source devel/setup.bash
 roslaunch ego_planner rviz.launch

```

## 测试点云

```c++
cd ~/catkin_ws
source devel/setup.bash   
cd ~/Fast-Drone-250/
source devel/setup.bash
sh ~/Fast-Drone-250/shfiles/rspx4.sh

rostopic echo /vins_fusion/imu_propagate
    
rosrun vins vins_node /home/jun/Fast-Drone-250/src/realflight_modules/VINS-Fusion/config/fast_drone_250.yaml

 rosrun loop_fusion loop_fusion_node /home/jun/Fast-Drone-250/src/realflight_modules/VINS-Fusion/config/fast_drone_250.yaml
    
roslaunch vins vins_rviz.launch
    
```

## 测试Px4

```c++
make px4_fmu-v5_default
make px4_fmu-v5_default upload

roslaunch mavros px4.launch
rostopic hz /mavros/imu/data_raw
```

