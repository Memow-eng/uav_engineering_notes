# 配置slam环境

## Pangolin

```c++
git clone --recursive  https://github.com/stevenlovegrove/Pangolin.git
cd Pangolin/
git tag
git checkout v0.6
git submodule update
mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
sudo ldconfig//是更新系统动态库缓存的命令，让系统能找到新安装的 libpangolin.so 库
sudo apt-get install libssl-dev

```

## ORB_SLAM3

```c++
//cd ~
//mkdir -p slam_ws/src
//cd slam_ws
//catkin_make
//cd ~/slam_ws/src
git clone --recursive https://github.com/UZ-SLAMLab/ORB_SLAM3.git
git tag
git checkout v0.3-beta
git submodule update --init --recursive
cd Examples/ROS/
//打印路径
 pwd
/home/jun/ORB_SLAM3/Examples/ROS

sudo ldconfig
grep -rl "find_package(OpenCV 3.0 QUIET)" . | xargs sed -i 's/find_package(OpenCV 3.0 QUIET)/find_package(OpenCV 4.0 QUIET)/g'
chmod +x build.sh
./build.sh
在LoopClosing.h里面51行typedef map<KeyFrame*,g2o::Sim3,std::less<KeyFrame*>,
        Eigen::aligned_allocator<std::pair<const KeyFrame*, g2o::Sim3> > > 
            KeyFrameAndPose;
改成typedef map<KeyFrame*,g2o::Sim3,std::less<KeyFrame*>,
        Eigen::aligned_allocator<std::pair<KeyFrame *const, g2o::Sim3> > > KeyFrameAndPose;

# ---- 记得换PATH哦！！！
sed -i 's|<opencv/cv.hpp>|<opencv2/opencv.h>|g' ~/ORB_SLAM3/include/ORBextractor.h
sudo apt-get install libeigen3-dev

export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:/home/jun/ORB_SLAM3/Examples/ROS2
export ROS_PACKAGE_PATH=${ROS_PACKAGE_PATH}:PATH/ORB_SLAM3/Examples/ROS
chmod +x build_ros.sh
./build_ros.sh
    
```

## SLAM,opencv头文件粘贴

```c++
#include <opencv2/core/core_c.h>
#include <opencv2/imgcodecs/legacy/constants_c.h>
#include <opencv2/core/types_c.h>
#include <opencv2/imgproc/imgproc_c.h>
#include <opencv2/highgui/highgui_c.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d/calib3d_c.h>
#include <opencv2/imgproc/types_c.h>
#include <opencv2/calib3d.hpp>

```

## 修改Cmake头文件

```c++
find_package(OpenCV 4 QUIET)
if(NOT OpenCV_FOUND)
  message(FATAL_ERROR "OpenCV > 4.0 not found.")
endif()

```

## 测试数据集

```c++
rosrun ORB_SLAM3 Stereo ~/ORB_SLAM3/Vocabulary/ORBvoc.txt   ~/ORB_SLAM3/Examples/ROS/ORB_SLAM3/Mono_Inertial.yaml   true
 ETH Zurich 机器人系统实验室 (ASL) 的服务器下载 EuRoC MAV dataset（无人机数据集)
cd
wget http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/v1_02_medium/v1_02_medium.bag

```

## 解压

```c++
cp ~/ORB_SLAM3/Examples/Stereo/EuRoC.yaml ~/ORB_SLAM3/Examples/ROS/ORB_SLAM3/


cd ~/ORB_SLAM3/Vocabulary
ls -lh
tar -xvzf ORBvoc.txt.tar.gz

    
```

# 最后启动

```c++
roscore
rosrun ORB_SLAM3 Stereo Vocabulary/ORBvoc.txt \
>   ~/ORB_SLAM3/Examples/ROS/ORB_SLAM3/EuRoC.yaml \
>   true

rosbag play V1_02_medium.bag -r 0.5
rosrun topic_tools relay /cam0/image_raw /camera/image_raw
rosrun topic_tools relay /imu0 /imu
    
```

