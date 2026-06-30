# 无人机场景：把 VID-Fusion 动力学+外力因子并进你的 VINS

> 目标：用四旋翼动力学（推力+姿态→加速度）做一个**常开**的度量约束，直接钉住尺度与垂直方向，
> 根治你那条"平滑上飘弧"。分两阶段：阶段 1 几行改动先见效；阶段 2 加外力状态，达到 VID-Fusion 水平。
> 参照实现：`github.com/ZJU-FAST-Lab/VID-Fusion`（和你 fast_drone_250 同实验室、同 VINS 基座）。

---

## 0. 你现状的问题（一句话）

你的 `ThrustDynamicsFactor`（`factor/blind_inertial_factor.h`）：
```cpp
Δv_pred = (R·thrust_acc·e_z - g)·dt        // 残差 r = (vj-vi) - Δv_pred
```
三个硬伤：
1. **只在 blind 时挂载**（`addBlindFactors` 里），健康飞行时完全不约束 → 平时尺度/垂直无人管 → 漂。
2. **没有外力项**：假设 `F_ext=0`。高速时阻力/桨涡/风是真实存在的力，残差被迫用位姿/速度去吸收 → 反而注入误差。
3. 端点 dt 近似，无预积分（精度其次，先不管）。

VID-Fusion 对应的解法：把它做成**常开** + **显式估计外力**。四旋翼平动动力学：
```
a_world = (1/m)·R·[0,0,T]ᵀ + g + f_ext        // g 指向下；f_ext 为外力加速度
        = R·thrust_acc·e_z + g + f_ext         // thrust_acc = T/m
```
把 `f_ext` 作为状态估出来，阻力/扰动就被 `f_ext` 吸收，位姿/速度保持干净。

---

## 1. 阶段 1：先把现有因子改成"常开"（几行，先止漂）

最小改动，立刻给全程度量约束。**没有外力项，所以权重要温和 + 鲁棒核**，高速段先别太信它。

### 1.1 把因子从 blind 路径搬到主优化

在 `optimization()` 里，IMU 因子那段之后、视觉因子附近，新增（**删掉 `addBlindFactors` 里那段 `BLIND_THRUST_WEIGHT` 的 thrust 循环**）：

```cpp
// —— 常开动力学约束（阶段 1，无外力）——
if (DYN_ENABLE && USE_IMU)
{
    ceres::LossFunction *dyn_loss = new ceres::HuberLoss(1.0);  // 鲁棒核，抗模型失配
    for (int i = 0; i < frame_count; i++)
    {
        const double dt = Headers[i + 1] - Headers[i];
        if (dt < DYN_MIN_DT || dt > DYN_MAX_DT) continue;
        double ta_i = getThrustAcc(Headers[i]);
        double ta_j = getThrustAcc(Headers[i + 1]);
        if (ta_i < 0.0 || ta_j < 0.0) continue;            // 无推力数据则跳过
        problem.AddResidualBlock(
            ThrustDynamicsFactor::Create(dt, ta_i, ta_j, g, DYN_VEL_WEIGHT),
            dyn_loss,
            para_Pose[i], para_SpeedBias[i],
            para_Pose[i + 1], para_SpeedBias[i + 1]);
    }
}
```

### 1.2 关键正确性自检（不做这步会"越加越飘"）

动力学因子方向错了会**反向推漂**，务必先验证：

- **悬停残差应≈0**：悬停时 `R·thrust_acc·e_z` 应当≈ `+|g|·e_z`（抵消重力），即 `predicted_dv≈0`。
  录一段悬停，打印该因子残差，应在零附近。不为零 → 推力方向/符号或 `thrust_acc` 标定错了。
- **body 系约定**：因子里推力沿 body `+z`(`e_z`)。确认你的 VINS body 系（常 FLU）与 mavros/PX4
  姿态目标（FRD，推力沿 body `-z_down`）一致；不一致就在喂入时翻符号。**这一步极易出 Z 漂**。
- **thrust_acc 标定**：你现在用 `(HOVER_ACC / HOVER_THROTTLE)·throttle` 线性映射。
  用悬停油门反推：悬停时 `thrust_acc≈|g|`，校准 `HOVER_THROTTLE`。

### 1.3 阶段 1 验证

`DYN_VEL_WEIGHT` 从小往大调（先 1.0）。上飘弧应明显收敛。**若高速段仍漂**（阻力导致）→ 进阶段 2。

---

## 2. 阶段 2：加外力状态（达到 VID-Fusion 水平）

把 `f_ext`（3 DoF）加进滑窗状态，让阻力/扰动被它吸收。VID-Fusion 的核心：
<!-- 形式与外力预积分参照 ZJU-FAST-Lab/VID-Fusion 源码移植即可 -->

### 2.1 新增状态：每帧一个外力参数块

`estimator.h`：
```cpp
double para_Force[WINDOW_SIZE + 1][3];     // f_ext 加速度 (世界系 or 机体系，二选一并固定)
Eigen::Vector3d Fs[WINDOW_SIZE + 1];       // 维护用
```
在 `vector2double()/double2vector()` 里同步 `Fs[i] <-> para_Force[i]`，
在 `slideWindow()` 里跟着位姿一起滑动，在 `optimization()` 里 `AddParameterBlock(para_Force[i], 3)`。

### 2.2 动力学+外力因子（残差加 f_ext 项）

把阶段 1 的因子扩成带外力（残差仍可只用速度差，或速度+位置差更强）：

```cpp
// 残差（速度形式）：r = (vj - vi) - [ R̄·thrust_acc·e_z + g + f̄_ext ]·dt
//   R̄、f̄_ext 取 i,j 两端平均（梯形）
struct DynExtForceFactor {
    // ctor: dt, thrust_acc_i, thrust_acc_j, g_world, sqrt_info(3x3)
    template<typename T>
    bool operator()(const T* pose_i, const T* sb_i, const T* force_i,
                    const T* pose_j, const T* sb_j, const T* force_j,
                    T* res) const {
        // qi,qj; vi,vj; fi=force_i, fj=force_j
        // thrust_w = 0.5*(qi*(ta_i*ez) + qj*(ta_j*ez))
        // f_mean   = 0.5*(fi + fj)
        // dv_pred  = (thrust_w + g + f_mean) * dt      // 注意 g 指向下，符号与你 g 定义一致
        // r = sqrt_info * ((vj - vi) - dv_pred)
    }
    // AutoDiff: <DynExtForceFactor, 3, 7,9,3, 7,9,3>
};
```

参数块顺序：`pose_i, sb_i, force_i, pose_j, sb_j, force_j`。

### 2.3 外力随机游走因子（让 f_ext 平滑、可观）

外力是缓变量，相邻帧之间加一个随机游走约束，否则 f_ext 不可观会乱跳：

```cpp
// r = (1/sigma_F) * (f_j - f_i)，sigma_F = DYN_FORCE_RW * sqrt(dt)
struct ForceRandomWalkFactor {
    template<typename T> bool operator()(const T* fi, const T* fj, T* res) const {
        for (int k=0;k<3;k++) res[k] = w_ * (fj[k]-fi[k]);
    }
    // AutoDiff: <ForceRandomWalkFactor, 3, 3, 3>
};
```
并给第 0 帧 f_ext 一个弱零先验（防整体漂）。

> 进一步（VID-Fusion 原版）：把上面做成像 IMU 那样的**预积分**——在 [i,j] 内按 IMU 子步积分
> `(R·thrust_acc·e_z + g + f_ext)`，得到 Δv、Δp 两个约束，精度更高。建议直接移植
> VID-Fusion 的 `dynamics` 预积分类，省得自己推 Jacobian。

### 2.4 退化/blind 时：外力因子 + 动力学就是天然桥接

进入视觉退化时，**不要清图、不要冻速度**。动力学因子常开 + f_ext 已估出当前外力，
此时纯靠"动力学+IMU"递推比裸积分准得多（模型约束了加速度）。
退出时按 DST-RTS 思路用恢复帧视觉回溯修正。

---

## 3. drone.yaml 需要的参数

```yaml
# —— 动力学/外力（替代散落的 BLIND_THRUST_* ）——
dyn_enable: 1
mass: 0.40                 # kg，整机质量（含电池/负载）
hover_throttle: 0.35       # 悬停时归一化油门（/mavros/setpoint_raw/attitude 的 thrust）
hover_acc: 9.81            # 悬停推力加速度 ≈ |g|，配合 hover_throttle 做线性映射
# thrust_acc = (hover_acc / hover_throttle) * throttle   （你现有 getThrustAcc 的逻辑）

dyn_vel_weight: 1.0        # 速度残差权重（阶段1/2）
dyn_min_dt: 0.005
dyn_max_dt: 0.10           # dt 过大不可信则跳过
dyn_force_rw: 2.0          # 外力随机游走噪声 (m/s^2 per sqrt(s))，阶段2
thrust_time_offset: 0.0    # 命令油门→实际推力的延迟补偿(s)，见下
```

**推力来源注意**：你订阅的是 `/mavros/setpoint_raw/attitude` 的**命令油门**，不是实测推力，
命令到实际有延迟。先用 `thrust_time_offset` 粗补；有电调/转速反馈的话改用实测更准。

---

## 4. 替换对照表（现有 thrust 代码 → 新）

| 现状 | 去向 |
|---|---|
| `addBlindFactors` 里 `BLIND_THRUST_WEIGHT` 的 thrust 循环 (estimator.cpp ~1361) | **删除**，搬到 `optimization()` 主体，常开（§1.1） |
| `ThrustDynamicsFactor` (blind_inertial_factor.h:144) | 阶段1 直接复用；阶段2 升级为 `DynExtForceFactor`（§2.2） |
| `getThrustAcc` / `inputThrust` / `thrustBuf` | 保留，去掉 `BLIND_` 前缀归到 `Dyn` 命名 |
| `BLIND_THRUST_HOVER_THROTTLE/ACC` | → `hover_throttle/hover_acc`（§3） |
| `enterBlind` 里 `f_manager.clearState()` + 冻结 `blind_v0` | **删除**；退化桥接交给常开动力学因子（§2.4） |
| `GravityDirectionFactor`(blind 内) | 可保留为低动态时的额外 tilt 约束，但不再依赖 blind 触发 |

---

## 5. 落地顺序

1. **先 `blind_enable:0`** 跑一遍确认上飘是 blind 子系统造成（强烈怀疑）。
2. **阶段 1**：thrust 因子常开（§1.1）+ 做完 §1.2 三项自检（悬停残差≈0 是底线）。看上飘是否收敛。
3. 高速段仍漂 → **阶段 2**：加 `para_Force` 状态 + `DynExtForceFactor` + 随机游走（§2）。
   建议直接移植 VID-Fusion 的动力学/外力预积分，少踩 Jacobian 的坑。
4. 删掉 blind 的 `clearState()`/冻速度，退化期靠常开动力学桥接（§2.4）。
5. 硬件允许再加下视测距灭残余 Z 漂。

---

### 参考
- **VIMO** — Nisar, Foehn, Falanga, Scaramuzza, *VIMO: Simultaneous Visual-Inertial Model-based Odometry and Force Estimation*, RA-L 2019（动力学因子原型，+29%）
- **VID-Fusion** — Ding et al., ICRA 2021, arXiv:2011.03993；代码 `github.com/ZJU-FAST-Lab/VID-Fusion`（**首选移植对象，同 VINS 基座**）
- **HDVIO** — *Hybrid Dynamics VIO*, arXiv:2306.11429（高速/激进飞行的学习式残差动力学）
