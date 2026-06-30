# D430和PX4飞控IMU联合标定

## IMU内参标定

```cassandra
安装ceres库要安装高版本带cuda加速
cd 
git clone https://github.com/ceres-solver/ceres-solver.git
cd ceres-solver
# 可选：切换到稳定版本，例如 2.1.0
git checkout 2.1.0
mkdir build && cd build

cd ~/ceres-solver/build

cmake .. \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_TESTING=OFF \
    -DCMAKE_INSTALL_PREFIX=/usr/local/ceres \
    -DCUDA_TOOLKIT_ROOT_DIR=/usr/local/cuda \
    -DWITH_CUDA=ON \
    -DCUDA_ARCH_BIN="7.5" \
    -DWITH_EIGEN=ON \
    -DWITH_GFLAGS=ON \
    -DWITH_GLOG=ON \
    -DWITH_LAPACK=ON \
    -DBLAS=Atlas \
    -DSUITESPARSE=ON

make -j$(nproc)
sudo make install

```

## 安装code_utils

```c++
mkdir -p ~/kalibr_ws/src
cd ~/kalibr_ws
catkin_make
    
sudo apt-get install libdw-dev
cd kalibr_workspace/src
git clone https://github.com/gaowenliang/code_utils.git
cd ..
    
//编译之前需要修改 code_utils 的 CMakeLists.txt 文件
//①（CMAKE_CXX_FLAGS “-std=c++11” ）改为（CMAKE_CXX_STANDARD 14）
//② 添加 include_directories(include/code_utils)

catkin_make
```

报错


```c++
# 备份源文件
find . -name "*.cpp" -o -name "*.h" | xargs -I {} cp {} {}.bak

# 替换 CV_LOAD_IMAGE_GRAYSCALE → IMREAD_GRAYSCALE
find . -name "*.cpp" -o -name "*.h" | xargs sed -i 's/CV_LOAD_IMAGE_GRAYSCALE/IMREAD_GRAYSCALE/g'
//////////////////////////////////////////////////
# 替换 CV_MINMAX → NORM_MINMAX
find . -name "*.cpp" -o -name "*.h" | xargs sed -i 's/CV_MINMAX/NORM_MINMAX/g'

find . -name "*.cpp" -o -name "*.h" | xargs sed -i \
    -e 's/CV_LOAD_IMAGE_GRAYSCALE/IMREAD_GRAYSCALE/g' \
    -e 's/CV_LOAD_IMAGE_COLOR/IMREAD_COLOR/g' \
    -e 's/CV_MINMAX/NORM_MINMAX/g' \
    -e 's/CV_BGR2GRAY/COLOR_BGR2GRAY/g' \
    -e 's/CV_GRAY2BGR/COLOR_GRAY2BGR/g'

```


```c++
////////////////////////////////////////////

cd ~/kalibr_ws/src/code_utils/src

# 替换 CV_LOAD_IMAGE_UNCHANGED -> IMREAD_UNCHANGED
find . -type f -name "*.cpp" -exec sed -i 's/CV_LOAD_IMAGE_UNCHANGED/IMREAD_UNCHANGED/g' {} +

# 替换 CV_LOAD_IMAGE_GRAYSCALE -> IMREAD_GRAYSCALE
find . -type f -name "*.cpp" -exec sed -i 's/CV_LOAD_IMAGE_GRAYSCALE/IMREAD_GRAYSCALE/g' {} +

# 替换 CV_LOAD_IMAGE_COLOR -> IMREAD_COLOR
find . -type f -name "*.cpp" -exec sed -i 's/CV_LOAD_IMAGE_COLOR/IMREAD_COLOR/g' {} +

# 替换 CV_MINMAX -> NORM_MINMAX
find . -type f -name "*.cpp" -exec sed -i 's/CV_MINMAX/NORM_MINMAX/g' {} +

```

## 安装imu_utils,imu_utils依赖code_utils

```c++
cd kalibr_ws/src
git clone https://github.com/gaowenliang/imu_utils.git
cd ..
 //CMAKE_CXX_FLAGS “-std=c++11” ）改为（CMAKE_CXX_STANDARD 14）
catkin_make
```

# 录制IMU数据包以及标定

## 录制IMU数据包

```c++
无人机静置情况下采集飞控IMU数据，使用rosbag录制IMU静置数据，大约两小时

#（确认飞控的串口连接正常，一般是 /dev/ttyACM0）
ls /dev/tty* 
#（为串口附加权限）
sudo chmod 777 /dev/ttyACM0
#（启动mavros）
roslaunch mavros px4.launch fcu_url:=/dev/ttyACM0:57600

roslaunch mavros px4.launch 
#录制imu数据包
rosbag record /mavros/imu/data_raw -O imu_xsens.bag  

飞控的IMU数据有两个，一个为/mavros/imu/data_raw，一个为/mavros/imu/data，区别可以自行百度。因为这里后续vins-fusion订阅的是/mavros/imu/data_raw，所以直接录制该话题IMU数据。
```

## 修改Launch文件

```c++
<?xml version="1.0"?>


<launch>

    <node pkg="imu_utils" type="imu_an" name="imu_an" output="screen">
        <param name="imu_topic" type="string" value= "/mavros/imu/data_raw"/>
        <param name="imu_name" type="string" value= "xsens"/>
        <param name="data_save_path" type="string" value= "$(find imu_utils)/data/"/>
        <param name="max_time_min" type="int" value= "120"/>
        <param name="max_cluster" type="int" value= "100"/>
    </node>



</launch>
~                    
```


## 运行Imu_utils标定Imu

```c++
cd kalibr_ws
source devel/setup.bash
roslaunch imu_utils xsens.launch
rosbag play -r 200 imu_xsens.bag
```



### 文件结构

- `type: IMU` / `name: xsens` → 标定的 IMU 类型和名字（随便起，方便区分）。
- `Gyr` → 陀螺仪的噪声参数（单位 rad/s）。
- `Acc` → 加速度计的噪声参数（单位 m/s²）。

------

### 参数含义

- **gyr_n / acc_n** → **白噪声密度（Noise Density）**，代表每个采样周期测量值的噪声大小。
- **gyr_w / acc_w** → **随机游走（Random Walk, Bias Instability）**，代表零偏漂移。

`avg-axis` 表示三个轴的平均值；`x-axis/y-axis/z-axis` 则是单独每个轴的结果。

👉 通常在 VINS-Fusion、OKVIS 这些框架里，直接用 `avg-axis` 的参数就够了，不需要分轴写。

# 相机内参标定

## 安装相机内参标定环境

### 安装依赖

```c++
sudo apt-get install python3-setuptools ipython3 libboost-all-dev doxygen libopencv-dev libeigen3-dev
sudo apt-get install libopencv-dev ros-noetic-vision-opencv ros-noetic-image-transport-plugins ros-noetic-cmake-modules python3-software-properties software-properties-common libpoco-dev python3-matplotlib python3-scipy python3-git python3-pip libtbb-dev libblas-dev liblapack-dev python3-catkin-tools libv4l-dev
```

### 安装kalibr包

```c++
cd ~/kalibr_ws/src
git clone https://github.com/ethz-asl/Kalibr.git
cd ~/kalibr_ws
catkin build -DCMAKE_BUILD_TYPE=Release -j4
//catkin build有问题，可以先把kalibr_workspace下的build和devel文件夹删掉，再使用catkin_build编译。编译时间相对长，多等一会。
```


```c++
rm -rf ~/.catkin_tools
catkin build -DCMAKE_BUILD_TYPE=Release -j4
cd ~/kalibr_ws
catkin build code_utils -DCMAKE_BUILD_TYPE=Release
catkin build imu_utils -DCMAKE_BUILD_TYPE=Release

```

## 录制相机数据包

```c++
realsense-viewer #先去关闭结构光
//roslaunch realsense2_camera rs_camera.launch   #启动相机
//roslaunch realsense2_camera rs_camera.launch enable_infra1:=true enable_infra2:=true enable_depth:=true
//深度和红外
roslaunch realsense2_camera rs_camera.launch infra_width:=640 infra_height:=480 depth_width:=640 depth_height:=480 enable_infra1:=true enable_infra2:=true enable_depth:=true
//rostopic echo /camera/infra1/camera_info
//rostopic list | grep infra//
rqt_image_view   #查看图像
rosrun topic_tools throttle messages /camera/infra1/image_rect_raw 4.0 /infra_left #左目设置为4hz
rosrun topic_tools throttle messages /camera/infra2/image_rect_raw 4.0 /infra_right #右目设置为4hz

rosbag record -O double_cam_1 /infra_left /infra_right #录左右目数据包
```


再打开终端输入rqt_image_view检查话题/camera/infra1/image_rect_raw和/camera/infra2/image_rect_raw图像显示，

```c++
cd ~/kalibr_ws
source devel/setup.bash
rosrun kalibr kalibr_calibrate_cameras --target /home/jun/camera_data/april_6x6_80x80cm.yaml --bag /home/jun/camera_data/double_cam_1.bag --models pinhole-radtan pinhole-radtan --topic /infra_left /infra_right --show-extraction --approx-sync 0.1
```


```c++
sudo apt-get update
sudo apt-get install python3-wxgtk4.0 python3-matplotlib
sudo apt-get install python3-igraph
ls *.bag

mkdir camera_data
/home/camera_data/april_6x6_80x80cm.yaml
将官网标定文件移到这个文件
double_cam_1也弄进这个文件
~/camera_data$ ls
april_6x6_80x80cm.yaml  double_cam_1.bag

```




```c++
kalibr_bagcreater \
    --folder ~/data \
    --output-bag double_cam_sync.bag \
    --topics /infra_left /infra_right \
    --approx-sync 0.1//修改同步容差
    
kalibr_bagcreater \
    --folder ~/data \
    --output-bag double_cam_sync.bag \
    --topics /infra_left /infra_right \
    --approx-sync 0.2
即
rosrun kalibr kalibr_calibrate_cameras --target /home/jun/camera_data/april_6x6_80x80cm.yaml --bag /home/jun/camera_data/double_cam_1.bag --models pinhole-radtan pinhole-radtan --topic /infra_left /infra_right --show-extraction --approx-sync 0.2
```



## 查看K矩阵

```c++
rostopic list
rostopic echo /camera/infra1/camera_info
rostopic echo /camera/infra2/camera_info

```



## 相机和飞控联合标定

### 录制相机和飞控的数据包

```c++
realsense-viewer #关闭结构光
//roslaunch realsense2_camera rs_camera.launch  #启动相机
//roslaunch realsense2_camera rs_camera.launch enable_infra1:=true enable_infra2:=true enable_depth:=true
roslaunch realsense2_camera rs_camera.launch infra_width:=640 infra_height:=480 depth_width:=640 depth_height:=480 enable_infra1:=true enable_infra2:=true enable_depth:=true
//rostopic echo /camera/infra1/camera_info
roslaunch mavros px4.launch  #启动mavros
rosrun topic_tools throttle messages /camera/infra1/image_rect_raw 20.0 /infra_left #左目设置20hz
rosrun topic_tools throttle messages /camera/infra2/image_rect_raw 20.0 /infra_right #右目设置20hz
rqt_image_view 
rosbag record -O imu_cam_1.bag /infra_left /infra_right /mavros/imu/data_raw  #录左右目和imu数据包
```



```c++
cd ~/kalibr_ws
source devel/setup.bash
rosrun kalibr kalibr_calibrate_imu_camera --target /home/jun/camera_data/april_6x6_80x80cm.yaml --cam /home/jun/camera_data/double_cam_1-camchain.yaml --imu /home/jun/camera_data/imu.yaml --bag /home/jun/camera_data/imu_cam_1.bag
```

## 陀螺仪烧录固件2

```c++
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
cd PX4-Autopilot
git tag
git clone --branch v1.12.0 --depth 1 https://github.com/PX4/PX4-Autopilot.git

bash ./Tools/setup/ubuntu.sh
make px4_fmu-v5_default
make px4_fmu-v5_default upload
```



# 时间戳IMU频率200HZ

```
rosbag info imu_cam_1.bag
```

# 参数填写

## 相机内参




## 相机外参


时间偏差可取两者平均值


## QGC设置相机

```c++

cd ~/qgroundcontrol/build/staging
./qgroundcontrol-start.sh 

//启动mavros
roslaunch mavros px4.launch fcu_url:=/dev/ttyACM3:115200
    
在 QGroundControl 里连上飞控。

改 PX4 参数（QGC 里设置）
EKF2_AID_MASK = 24 （vision position + vision yaw）
EKF2_HGT_MODE = vision（如果用视觉高度）
EKF2_EV_DELAY ≈ 0.01（和 VINS 估计的 td 差不多）
EKF2_EV_POS_X/Y/Z = 相机到飞控 IMU 的外参
```

## 微空

```c++
git clone https://github.com/Minderring/PX4-Autopilot.git
git checkout micoair743-v1.14.3
git submodule update --init --recursive

make micoair_h743-v2_bootloader
make micoair_h743-v2_default
```



