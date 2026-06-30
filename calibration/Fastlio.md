# Fastlio

## 克隆源码

```c
git clone https://github.com/Luchuanzhao/Livox_simulation_customMsg
cd ..
catkin build    
```


## 替换Livox-simulation-customMsg路径

### 将xtdrone中的模型复制到px4中





### 然后打开livox_points_plugin.cpp文件


找到第54行，将avia.csv文件变成自己的路径

```c++
/home/PX4-Autopilot/Tools/simulation/gazebo/sitl_gazebo/models/livox_mid40/scan_mode/avia.csv"
```


### 修改Fast-lio
