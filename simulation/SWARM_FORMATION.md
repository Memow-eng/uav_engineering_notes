# 集群编队仿真（XTDrone 风格）

在本平台里起 N 架 PX4 SITL + Gazebo，做多机编队飞行：一字 / V 字 / 纵列 /
方阵 / 圆环 / 立体阶梯，支持运行时切换队形、跟随 leader 航迹穿门。

借鉴 [XTDrone](https://www.yuque.com/xtdrone/manual_cn) 的多机约定：
每架机一个独立 PX4 SITL 实例 + 独立端口 + 命名空间 `uav0 … uavN-1`，
上层用一个虚拟 leader 驱动整队。

---

## 1. 起多机

```bash
# 一键室外草地场景: 起多机并自动启动编队控制器
ginger formation_grass 6

# 分两步运行: 默认 6 架, 草地编队场 (swarm_grass_field.world)
ginger formation 6

# 或自定义
NUM_UAV=4 bash ~/catkin_ws/src/ginger/uav_sim_platform/scripts/swarm/multi_sitl.sh
```

`multi_sitl.sh` 会：启动 Gazebo 草地编队场 → 为每架机起一个 PX4 SITL 实例
（实例 `i`：仿真 TCP `4560+i`、MAVLink `14540+i / 14580+i`、`MAV_SYS_ID=i+1`）→
在 3 列网格阵位 spawn iris → 起对应命名空间 `/uavi` 的 mavros。

> 端口/阵位映射写在脚本顶部, 按需改 `NUM_UAV / SPACING / WORLD / VEHICLE`。

---

## 2. 启动编队控制器

等各机 `/uavK/mavros/state` 的 `connected=True` 后，**另开一个终端**：

```bash
ginger formation_ctrl 6
# 等价于 roslaunch uav_sim_platform swarm_formation.launch num_uav:=6
```

控制器（`formation_control.py`）会：逐机解锁 + 切 OFFBOARD → 按默认队形起飞 →
驱动虚拟 leader 沿 `leader_waypoints` 飞，各 follower 实时按相对偏移保持队形。

---

## 3. 运行时切换队形

```bash
rostopic pub /formation/pattern std_msgs/String "data: 'circle'" -1
# line | vee | column | grid | circle | echelon
```

偏移会在 leader 当前 yaw 朝向下应用，所以转弯时整队跟着转。

---

## 4. 配置

`config/formation_patterns.yaml`：

- `formation.num_uav`：默认集群规模，可被 `ginger formation_ctrl [N]` / `AUTO_CTRL=1` 覆盖
- `formation.default_pattern`：起飞默认队形
- `formation.spacing / leader_speed / takeoff_height`
- `patterns.*`：各队形的相对偏移 `[dx, dy, dz]`（leader 机体水平面，索引 0=leader）
- `leader_waypoints`：leader 航迹（留空则原地保持队形）

加新队形：在 `patterns` 下加一组偏移即可，控制器自动识别。

---

## 文件一览

| 文件 | 作用 |
|---|---|
| `scripts/swarm/multi_sitl.sh` | 起 N 架 PX4 SITL + Gazebo + 命名空间化 mavros |
| `scripts/swarm/formation_control.py` | 编队控制：起飞 / 保持 / 跟随 / 切队形 |
| `config/formation_patterns.yaml` | 队形库 + leader 航迹 |
| `worlds/swarm_grass_field.world` | 室外草地编队场（起飞坪 + 草地航道 + 穿越门 + 树线） |
| `worlds/swarm_formation_field.world` | 编队场（起飞阵位 + 边界 + 穿越门 + 柱障） |
| `launch/swarm_formation.launch` | 编队控制器 launch |

---

## 常见问题

- **有的机不解锁 / 不进 OFFBOARD**：编队前要先持续发设定点，控制器已处理；
  若仍失败，多半是该实例 mavros 没连上（看 `/tmp/mavros_K.log`）。
- **机数对不上**：`NUM_UAV`（multi_sitl）要和 `formation_ctrl [N]` 一致；一键 `formation_grass [N]` 已自动传递。
- **算力不够**：6 架 PX4+Gazebo 较吃 CPU，可先 `NUM_UAV=3` 验证流程。
