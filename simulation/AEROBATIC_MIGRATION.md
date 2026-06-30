# Aerobatic-Planner → Gazebo/PX4 迁移完全指南

## 为什么"肚皮朝天"

Aerobatic-Planner (ZJU FAST Lab, Science Robotics) 输出的是 **MINCO/SE(3) 全状态轨迹**，原本在 Unity 里做可视化。轨迹中包含大姿态翻转（loop 顶点倒飞、barrel roll 整圈旋转），这些机动在轨迹层面完全合法——但要在 Gazebo+PX4 上飞出来，需要解决两个核心矛盾：

**矛盾 1：执行接口不对**
PX4 的位置控制环（`/mavros/setpoint_position/local`）内部会把姿态限制在小角度范围内，根本发不出"翻过来"的指令。必须绕过位置环，直接走**姿态+角速率+油门通道**（`/mavros/setpoint_raw/attitude`，OFFBOARD 模式）。

**矛盾 2：推重比不够**
默认 PX4 SITL iris 四旋翼参数：

| 参数 | 值 |
|---|---|
| base_link mass | ~1.5 kg |
| motorConstant | ~8.54842e-06 |
| maxRotVelocity | ~1100 rad/s |
| 单电机最大推力 | ~10.3 N |
| 四电机总推力 | ~41.3 N |
| **推重比 T2W** | **~2.8** (有的版本更低 ~1.8) |

做 loop (半径 4m, 时长 4s) 时，顶点处所需的向心加速度约 10 m/s²，加上抵消重力（此时推力方向朝下），所需的比推力 ≈ |a + g| ≈ 19.6 m/s²，换算推重比需求 ≈ **2.0**。看起来刚好够？

问题在于 smootherstep 五阶多项式的角加速度峰值出现在进入和退出段，**实际峰值推力需求比稳态高 30-50%**。加上 PX4 内环控制器的带宽损耗和 Gazebo 物理步长误差，T2W < 3.0 时特技段会出现：
- 翻转后高度骤降（推力不足以维持轨迹曲率）
- 角速率饱和导致跟踪滞后
- 触发 PX4 失效保护（EKF height divergence）

结论：**T2W 需要 3.5~5.0**，真实特技机普遍在这个范围。

---

## 迁移方案总览

```
Aerobatic-Planner ─── MINCO 全状态 ─── CSV / ROS Topic
                                            │
                     ┌──────────────────────┘
                     ▼
              diff_flat.py ──── 微分平坦映射
              (acc,jerk,yaw → quaternion, body_rate, thrust)
                     │
                     ▼
           aerobatic_bridge.py ──── MAVROS OFFBOARD
           (/mavros/setpoint_raw/attitude @ 100Hz)
                     │
                     ▼
                PX4 SITL ──── 姿态/角速率内环
           (放开限幅: ROLLRATE_MAX=1800, TILTMAX=89°, AIRMODE=2)
                     │
                     ▼
              Gazebo iris ──── 改过 SDF
           (motorConstant 放大 → T2W=4.0)
```

---

## Step 1：调推重比（最关键的"偷偷修改"）

### 方法 A：只改电机常数（推荐，最简单）

```bash
# 查看当前推重比
python3 tune_thrust_to_weight.py --inspect

# 调到 T2W=4.0（自动备份原文件）
python3 tune_thrust_to_weight.py --target 4.0

# 输出示例:
#   T2W   : 1.82  ->  4.00
#   kf    : 8.548420e-06  ->  1.879452e-05
#   总推力: 26.76 N  ->  58.86 N
```

原理：`F_rotor = motorConstant × maxRotVelocity²`，只放大 `motorConstant` 等价于给电机换了更强的线圈，不改机械结构。

### 方法 B：同时降质量 + 补推力

```bash
# 质量降到 1.0kg，再补足 T2W=4.0
python3 tune_thrust_to_weight.py --target 4.0 --mass 1.0
```

好处是惯量更小、角加速度响应更快，适合需要极高角速率的 flip/snap roll。缺点是转动惯量变了可能影响 PX4 角速率环增益匹配。

### 方法 C：对于 jinja 模板格式

PX4 某些版本的 iris 模型用的是 `iris.sdf.jinja`，每次 build 会重新渲染覆盖 `iris.sdf`。这种情况下：

```bash
# 1. 先 build 一次 PX4 让它渲染出 iris.sdf
cd ~/PX4-Autopilot && make px4_sitl_default gazebo-classic

# 2. 然后改渲染后的 iris.sdf（不是 jinja）
python3 tune_thrust_to_weight.py --target 4.0 \
  --sdf ~/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris/iris.sdf
```

### 还原

```bash
python3 tune_thrust_to_weight.py --restore
```

---

## Step 2：放开 PX4 姿态限幅

默认 PX4 有多重安全限制会阻止大姿态机动，需要在 SITL pxh console 或启动参数中设置：

```bash
# 核心参数 (config/aerobatic_params.txt)
param set MPC_TILTMAX_AIR 89       # 最大倾角 89°（接近任意姿态）
param set MC_ROLLRATE_MAX 1800     # 横滚角速率 1800°/s
param set MC_PITCHRATE_MAX 1800    # 俯仰角速率 1800°/s
param set MC_YAWRATE_MAX 720       # 偏航角速率 720°/s
param set MC_AIRMODE 2             # Airmode: 允许反转电机差速

# 关掉干扰特技的保护
param set COM_LOW_BAT_ACT 0        # 禁用低电量保护
param set CBRK_SUPPLY_CHK 894281   # 跳过电源检查
param set COM_ARM_WO_GPS 1         # 允许无 GPS 解锁
param set COM_RC_IN_MODE 4         # 不要求 RC 输入

# 悬停油门标定
param set MPC_THR_HOVER 0.25       # 与 T2W=4.0 匹配 (1/4=0.25)
```

**MPC_THR_HOVER 很重要**：PX4 用它做油门前馈。T2W=4 时悬停油门应该是 1/T2W = 0.25。如果保持默认 0.5，悬停时实际输出推力 = 0.5 × 4g = 2g，飞机会猛往上蹿。

---

## Step 3：微分平坦映射详解

这是整个迁移的数学核心。给定轨迹在时刻 t 的全状态：

- 位置 **p**(t), 速度 **v**(t), 加速度 **a**(t), jerk **j**(t)
- 偏航 ψ(t), 偏航角速率 ψ̇(t)

映射到执行所需的：

```
比推力向量:  f = a + g·e_z           (含抵消重力)
推力大小:    c = |f|
机体 z 轴:   z_B = f / c             (可以朝下 → 倒飞!)
归一化油门:  T = (c / g) / T2W       ∈ [0, 1]

由 yaw 约束确定完整旋转矩阵 R = [x_B, y_B, z_B]
→ 转换为四元数 q = (w, x, y, z)

机体角速率由 jerk 投影得到:
  ωx = -(j_⊥ · y_B) / c
  ωy =  (j_⊥ · x_B) / c
  ωz =  ψ̇ · (e_z · z_B)
```

**关键洞察**：当 `a_z < -g` 时（比如 loop 顶点加速度向下 > 9.8），`f` 的 z 分量为负，`z_B` 朝下——这就是"肚皮朝天"在数学上的正确表达。不是 bug，是 feature！但前提是推力得够大才能维持住。

---

## Step 4：对接真 Aerobatic-Planner

### 用 CSV 中转（离线模式）

Aerobatic-Planner 的轨迹可以采样导出为全状态 CSV，格式：
```
t,px,py,pz,vx,vy,vz,ax,ay,az,jx,jy,jz,yaw,yaw_rate
```

`flip_traj.py` 生成的 CSV 完全匹配这个格式，所以：
- 开发调试阶段用 `flip_traj.py` 生成简单轨迹测试
- 接真规划器时把它的输出按同样格式写 CSV

```bash
# 生成 loop 测试轨迹
python3 flip_traj.py --maneuver loop --radius 4 --duration 4 --out loop.csv

# 执行
roslaunch uav_sim_platform aerobatic_flight.launch csv:=/tmp/ginger_loop.csv t2w:=4.0
```

### 用 ROS Topic 直连（在线模式）

Aerobatic-Planner 发布 `quadrotor_msgs/PositionCommand`，bridge 可以直接订阅：

```bash
rosrun uav_sim_platform aerobatic_bridge.py --topic /planning/pos_cmd --t2w 4.0
```

这种模式下规划器可以实时根据状态反馈修正轨迹，闭环效果更好。

---

## Step 5：Gazebo 物理引擎调优

特技飞行对物理仿真精度很敏感。`aerobatic_arena.world` 已配置：

```xml
<physics name="ode_physics" type="ode">
  <max_step_size>0.004</max_step_size>        <!-- 4ms，比默认 1ms 大但够用 -->
  <real_time_factor>1.0</real_time_factor>
  <real_time_update_rate>250</real_time_update_rate>  <!-- 250Hz -->
</physics>
```

如果遇到飞行不稳定（抖动、漂移），可以试：

```xml
<max_step_size>0.002</max_step_size>           <!-- 降到 2ms -->
<real_time_update_rate>500</real_time_update_rate>  <!-- 500Hz -->
```

代价是 CPU 负载翻倍，但物理精度提高后角速率环跟踪会更平滑。

---

## 常见问题排查

### Q: 飞机起飞后不切 OFFBOARD
检查 MAVROS 连接状态和是否有足够的 setpoint 预热：bridge 在切 OFFBOARD 前先发 100 帧位置 setpoint（PX4 要求 OFFBOARD 切换前 2 秒内有持续 setpoint 流）。

### Q: Loop 飞到一半掉下来
推重比不够。用 `flip_traj.py` 的输出看峰值推力需求：
```bash
python3 flip_traj.py --maneuver loop --radius 4 --duration 4 --out /dev/null
# 输出: 执行所需最小推重比 T2W >= 3.XX
```
确保你设的 T2W > 这个值 + 0.5 的余量。

### Q: 轨迹跟踪有明显滞后
1. 检查 bridge 下发频率是否真的到 100Hz（`rostopic hz /mavros/setpoint_raw/attitude`）
2. PX4 角速率环增益可能需要调（MC_ROLLRATE_P/I/D），改了质量后尤其需要
3. Gazebo 是否实时运行（`gz stats` 看 real time factor）

### Q: EKF 报 height divergence 然后切 LAND
大姿态翻转时 EKF 的加速度计偏差估计容易跑飞。临时解法：
```bash
param set EKF2_HGT_REF 0     # 用气压计做高度基准（不依赖加速度积分）
param set COM_ARM_EKF_AB 1.0  # 放宽加速度偏差容忍
```

### Q: 改了 iris.sdf 但重启后被覆盖
PX4 的 cmake build 会从 jinja 模板重新渲染 iris.sdf。解决：
- 改模板文件里的 jinja 变量默认值（永久生效）
- 或者只改渲染后的 sdf，每次 rebuild 后重新执行 `tune_thrust_to_weight.py`

---

## 各特技机动参数参考

| 机动 | 最小 T2W | 推荐 T2W | 典型时长 | 半径 |
|---|---|---|---|---|
| Loop | 2.0 | 4.0 | 3-5s | 3-6m |
| Flip (原地翻) | 2.5 | 4.0 | 1-2s | ~1m |
| Split-S | 2.5 | 4.0 | 2-3s | 3-5m |
| Barrel roll | 2.0 | 3.5 | 3-5s | 2-4m |
| Freestyle 组合 | 3.5 | 5.0 | - | - |

---

## 一键执行

```bash
# 部署 ginger
bash deploy_ginger.sh

# 调推重比（一次性）
python3 ~/catkin_ws/src/ginger/uav_sim_platform/scripts/aerobatic/tune_thrust_to_weight.py --target 4.0

# 飞 loop
ginger aerobatic loop 4.0

# 飞 flip
ginger aerobatic flip 4.0

# 飞 barrel roll
ginger aerobatic roll 3.5
```
