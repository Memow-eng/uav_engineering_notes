# UAV Engineering Notes

无人机仿真、视觉惯性定位、FAST-LIO、EGO-Planner、PX4 控制、D430/PX4 标定与工程排障笔记合集。

这个仓库不是源码工程，而是工程过程文档集合，重点保留可以复现问题、解释技术路线、指导调参和排障的 Markdown 文档。

## Contents

### `simulation/`

Gazebo/PX4/ginger 仿真、FAST-LIO2 + EGO-Planner 集成、花飞迁移、集群编队、巡检场景等文档。

### `vins/`

VINS-Fusion 改造与高速飞行鲁棒性笔记，包括：

- 高速漂移修复
- 动态误判退化处理
- IMU 旋转辅助前端预测
- 低视差探测
- 视觉健康监测解耦
- 网格配额和好特征筛选
- 无人机动力学因子落地方案

### `calibration/`

D430 与 PX4 飞控 IMU 联合标定、D430 深度相机测试、SLAM/FAST-LIO 环境配置记录。

### `planning_control/`

EGO-Planner、Fast-Drone 250、VINS bridge、PX4 B 样条轨迹 PID 跟踪等规划与控制笔记。

### `camera/`

GV D100 / ROS1 / ROS2 / Python 相机驱动相关说明。

### `workspace_notes/`

工作区初始化、`all` 工程编译、仿真启动与排障记录。

## Notes

- 大体积数据、bag、训练模型、截图缓存和本地构建产物没有纳入仓库。
- 部分文档中保留了历史本地路径，主要用于说明当时的工程目录结构；复现时需要按自己的工作区路径调整。
- 源码项目分别维护在独立仓库中，本仓库只集中工程文档。
