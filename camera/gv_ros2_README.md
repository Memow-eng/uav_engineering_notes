
## gv camera node

## 运行
```sh
 
ros2 launch gv_ros2 gv_camera.launch.py 

```

## 1.依赖库

```sh
1.1 gv_d100 sdk
1.2 libusb
1.3 opnecv
1.4 ros2(>=galatic)
```

## 2.编译

```sh
2.1 cd gv_ros2
2.2 colcon build --packages-select gv_ros2
```

## 3.运行说明

```sh
3.1  . install/local_setup.sh
3.2  ros2 launch gv_ros2 gv_ros2.launch.py
```

## 4.参数配置说明

```sh
### camera config
# 开启深度图数据流并发布
depth_stream_switch: true
# 开启 ir 数据流
ir_stream_switch: true
# 开启 ir rect 数据流并发布
ir_rect_stream_switch: false 
# 开启rgb 数据流 并 发布
color_stream_switch: false
# 发布ir 数据流原图
publish_ir_raw_image: false
# 发布pointcloud 
publish_pointcloud: false
# 数据流带宽（决定数据帧率）
band_width: 3060
# ir补光灯的功率
ir_power: 1000 # 1000(default)
# ir补光灯开关
ir_switch: true
# 控制点云距离
max_distance: 4.0
```
## 5.注意事项
```sh
5.1 ir数据流和depth数据流不能同时开启

5.2 ir数据流和color数据流不能同时开启
```
