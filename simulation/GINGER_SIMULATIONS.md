# ginger UAV Simulation Bundle

`ginger` is the brand bundle for the UAV simulation assets collected in this
directory: 单机感知场景 + 室内/室外多场景 + 集群编队 + 特技飞行。

## Layout

```text
cd ~/catkin_ws
catkin build uav_sim_platform

ginger/
  deploy_ginger.sh          # 一键部署 + 安装 ginger 快捷命令
  uav_sim_platform/         # ROS 包 (模型/场景/脚本/launch/docs)
  worlds/                   # 所有 .world 的扁平副本 (部署兼容)
```

`uav_sim_platform` is the ROS package. `worlds` keeps a flat copy of all world
files for deployment compatibility.

## Included Simulations

| 类别 | Name | World | 启动 |
| --- | --- | --- | --- |
| 感知 | Urban VINS/LIO | `urban_vins_lio_world.world` | `ginger urban` |
| 感知 | White obstacle | `white_obstacle_world.world` | `ginger white` |
| 规划 | Swarm cylinder arena | `swarm_cylinder_arena.world` | `ginger swarm` |
| 巡检 | Inspection world | `inspection_world.world` | `ginger inspection` |
| 巡检 | Inspection patrol | `inspection_patrol_world.world` | `ginger patrol` |
| 室内 | Office | `indoor_office.world` | `ginger indoor_office` |
| 室内 | Warehouse | `indoor_warehouse.world` | `ginger indoor_warehouse` |
| 室内 | Maze | `indoor_maze.world` | `ginger indoor_maze` |
| 室外 | Forest | `outdoor_forest.world` | `ginger outdoor_forest` |
| 室外 | Farmland | `outdoor_farmland.world` | `ginger outdoor_farmland` |
| 室外 | Construction | `outdoor_construction.world` | `ginger outdoor_construction` |
| 编队 | Formation field | `swarm_formation_field.world` | `ginger formation 6` |
| 特技 | SO3 preview arena | `aerobatic_arena.world` | `ginger aerobatic_so3` |
| 特技 | PX4 aerobatic arena | `aerobatic_arena.world` | `ginger aerobatic gate_course 4.0` |

新增能力详见包内文档：
- 集群编队：`uav_sim_platform/docs/SWARM_FORMATION.md`
- 特技迁移：`uav_sim_platform/docs/AEROBATIC_MIGRATION.md`

## Branded Shortcut After Deployment

部署后（`bash deploy_ginger.sh`），新终端即可：

```bash
export ROS_MASTER_URI=http://localhost:11311
unset ROS_IP
unset ROS_HOSTNAME

rosclean check
rosclean purge


ginger list                 # 列出所有场景
ginger indoor_office        # 室内办公区
ginger outdoor_forest       # 室外树林
ginger indoor_maze gz       # 仅看场景, 不起 PX4
ginger formation 6          # 6 架集群编队 (另开终端: ginger formation_ctrl)
ginger aerobatic_so3        # 特技门阵 SO3 顺滑预览, 无 PX4
ginger aerobatic gate_course 4.0 # PX4 执行门阵航迹, 推重比 4
ginger patrol               # 自动巡检航线
```

The shortcut calls `~/ginger_sim.sh`, which is data-driven from
`uav_sim_platform/config/scenes.list` —— 加一行就是一个新场景。
