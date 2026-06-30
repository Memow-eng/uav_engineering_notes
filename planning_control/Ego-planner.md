# Ego-planner

```c++
cd ~/catkin_ws/src
rm -rf ego-planner
git clone --recursive https://github.com/ZJU-FAST-Lab/ego-planner.git
cd ..
catkin_make

```

# Vins-fusion


OpenCV3 的旧宏替换成 OpenCV4 的写法，并且在需要的头文件里自动插入兼容 `#include`。

------

## ✅ 脚本内容（bash + sed）

保存为 `patch_vins_opencv4.sh` 放到 `~/catkin_ws/src/VINS-Fusion/` 目录下执行：

```c++

#!/bin/bash
# 自动修复 VINS-Fusion OpenCV3 -> OpenCV4 宏兼容性问题

echo "===> 开始修复 VINS-Fusion OpenCV4 兼容性问题..."

# 1. 宏替换（全工程递归）
find . -type f \( -name "*.cc" -o -name "*.cpp" -o -name "*.h" \) -print0 | xargs -0 sed -i \
    -e 's/CV_GRAY2BGR/cv::COLOR_GRAY2BGR/g' \
    -e 's/CV_BGR2GRAY/cv::COLOR_BGR2GRAY/g' \
    -e 's/CV_GRAY2RGB/cv::COLOR_GRAY2RGB/g' \
    -e 's/CV_LOAD_IMAGE_GRAYSCALE/cv::IMREAD_GRAYSCALE/g' \
    -e 's/CV_FONT_HERSHEY_SIMPLEX/cv::FONT_HERSHEY_SIMPLEX/g' \
    -e 's/CV_AA/cv::LINE_AA/g' \
    -e 's/CV_THRESH_BINARY_INV/cv::THRESH_BINARY_INV/g' \
    -e 's/CV_THRESH_BINARY/cv::THRESH_BINARY/g' \
    -e 's/CV_RETR_CCOMP/cv::RETR_CCOMP/g' \
    -e 's/CV_CHAIN_APPROX_SIMPLE/cv::CHAIN_APPROX_SIMPLE/g' \
    -e 's/CV_ADAPTIVE_THRESH_MEAN_C/cv::ADAPTIVE_THRESH_MEAN_C/g' \
    -e 's/CV_SHAPE_CROSS/cv::MORPH_CROSS/g' \
    -e 's/CV_SHAPE_RECT/cv::MORPH_RECT/g' \
    -e 's/CV_CALIB_CB_ADAPTIVE_THRESH/cv::CALIB_CB_ADAPTIVE_THRESH/g' \
    -e 's/CV_CALIB_CB_NORMALIZE_IMAGE/cv::CALIB_CB_NORMALIZE_IMAGE/g' \
    -e 's/CV_CALIB_CB_FILTER_QUADS/cv::CALIB_CB_FILTER_QUADS/g' \
    -e 's/CV_CALIB_CB_FAST_CHECK/cv::CALIB_CB_FAST_CHECK/g' \
    -e 's/CV_TERMCRIT_EPS/cv::TermCriteria::EPS/g' \
    -e 's/CV_TERMCRIT_ITER/cv::TermCriteria::MAX_ITER/g'

echo "===> 宏替换完成"

# 2. 头文件补充（只在特定文件里）
# CameraModels
grep -q "opencv2/imgproc/types_c.h" camera_models/include/camodocal/calib/CameraCalibration.h || \
echo "#include <opencv2/imgproc/types_c.h>" >> camera_models/include/camodocal/calib/CameraCalibration.h

grep -q "opencv2/imgproc/imgproc_c.h" camera_models/include/camodocal/calib/CameraCalibration.h || \
echo "#include <opencv2/imgproc/imgproc_c.h>" >> camera_models/include/camodocal/calib/CameraCalibration.h

grep -q "opencv2/imgproc/types_c.h" camera_models/include/camodocal/calib/Chessboard.h || \
echo "#include <opencv2/imgproc/types_c.h>" >> camera_models/include/camodocal/calib/Chessboard.h

grep -q "opencv2/calib3d/calib3d_c.h" camera_models/include/camodocal/calib/Chessboard.h || \
echo "#include <opencv2/calib3d/calib3d_c.h>" >> camera_models/include/camodocal/calib/Chessboard.h

# loop_fusion
grep -q "opencv2/imgproc/types_c.h" loop_fusion/src/VRIEF.h || \
echo "#include <opencv2/imgproc/types_c.h>" >> loop_fusion/src/VRIEF.h

# vins_estimator
grep -q "opencv2/highgui.hpp" vins_estimator/src/feature_tracker.h || \
echo "#include <opencv2/highgui.hpp>" >> vins_estimator/src/feature_tracker.h

grep -q "opencv2/cvconfig.h" vins_estimator/src/feature_tracker.h || \
echo "#include <opencv2/cvconfig.h>" >> vins_estimator/src/feature_tracker.h

grep -q "opencv2/imgproc/types_c.h" vins_estimator/src/feature_tracker.h || \
echo "#include <opencv2/imgproc/types_c.h>" >> vins_estimator/src/feature_tracker.h

echo "===> 头文件补充完成"

echo "✅ VINS-Fusion 已适配 OpenCV4，请重新编译"

```

使用方法

```c++
使用方法
cd ~/catkin_ws/src/VINS-Fusion
chmod +x patch_vins_opencv4.sh
./patch_vins_opencv4.sh


然后重新编译：

cd ~/catkin_ws
catkin_make -j$(nproc)

📌 总结

这个脚本会自动 批量替换宏（如 CV_XXX → cv::XXX）。

会自动在指定的头文件里补上缺失的 #include。

一次运行即可完成 OpenCV4 兼容性适配。
```


```c++
找到文件：

/home/jun/catkin_ws/src/VINS-Fusion/loop_fusion/src/ThirdParty/DVision/BRIEF.cpp

大约第 53 行：
cv::cvtColor(image, aux, CV_RGB2GRAY);
改成：
cv::cvtColor(image, aux, cv::COLOR_RGB2GRAY);

```

```c++
    roslaunch vins vins_rviz.launch
    rosrun vins vins_node ~/catkin_ws/src/VINS-Fusion/config/euroc/euroc_mono_imu_config.yaml 
    (optional) rosrun loop_fusion loop_fusion_node ~/catkin_ws/src/VINS-Fusion/config/euroc/euroc_mono_imu_config.yaml 
    rosbag play MH_01_easy.bag
```

# 编译报错


```c++
source devel/setup.bash
 catkin build
    
```

