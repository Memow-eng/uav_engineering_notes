
## gv camera node

## 1.依赖库

```sh
1. sudo cp ./res/50-myusb.rules /etc/udev/rules.d/
2. sudo udevadm control --reload-rules
3. sudo /etc/init.d/udev restart
4. sudo apt install libusb-1.0-0-dev libuvc-dev
5. sudo apt install libyaml-cpp-dev
```

## 2.编译

```sh
2.1 cd gv_ros
2.2 catkin_make
```

## 3.运行说明

```sh
3.1  source devel/setup.sh
3.2  roslaunch gv_ros gv_ros.launch
```

## 4.参数配置说明

```sh
### camera config

# 设置相机数据流状态(0 (close), 1(ir), 2(depth), 3(color), 4(ir+depth), 5(color+depth))
stream_status: 5 

# 是否发布点云
publish_pointcloud: true

# 深度图像对齐到彩色图像
align_depth_to_color: false

# 设置每个相机数据流占用的带宽 bandwidth(0, 512,	1020,	1536,	2040,	2556,	3060)
band_width: 3060

# 生成点云时z向最大距离
max_distance: 4.0


# 是否打印数据流的相关信息
show_data_size: false
```
## 5.注意事项
```sh
5.1 ir数据流和depth数据流不能同时开启

5.2 ir数据流和color数据流不能同时开启
```
