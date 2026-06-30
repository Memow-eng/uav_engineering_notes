# VINS 重构 · 第 0–1 步：止血 + 把"视觉健康/退化"子系统从 Estimator 剥离

> 目标：先用一行止住 RViz 抽搐(重启循环)，再把散落在 `estimator.cpp` 122 行/56+ 处的
> blind/degraded 逻辑，收进一个**纯净、可单测、无 Estimator 依赖**的 `VisualHealthMonitor`。
> 这样健康判据、降权、状态机各自独立，才能一个一个调到稳。

---

## 第 0 步：failureDetection 策略化（今天就做，止血）

当前 `estimator.cpp` 第 1039 行的 `failureDetection()` **仍然是开着的**（开头没有 `return false;`），
是 RViz 抽搐/重启循环的直接原因。改成"只在数值发散时重启 + 初始化后留 grace period"。

### 在 estimator.h 加两个成员

```cpp
int    nonlinear_frame_count_ = 0;   // 进入 NON_LINEAR 后已处理的帧数
static constexpr int FAILURE_GRACE_FRAMES = 15;  // 初始化后这些帧内不重启
```

进入 NON_LINEAR 时清零、每帧自增（在 processImage 的 NON_LINEAR 分支末尾 `nonlinear_frame_count_++;`，
在 `solver_flag = NON_LINEAR;` 处置 0）。

### 替换 failureDetection（estimator.cpp 第 1039 行整体替换）

```cpp
bool Estimator::failureDetection()
{
    // 1) 初始化刚完成的 grace period 内，绝不重启（早期 bias/重力本就在大幅收敛）
    if (nonlinear_frame_count_ < FAILURE_GRACE_FRAMES)
        return false;

    // 2) 只在状态真正数值发散（非有限）时才重启——这是唯一无争议该重启的情形
    if (!Ps[WINDOW_SIZE].allFinite() || !Rs[WINDOW_SIZE].allFinite())
    {
        ROS_WARN("failure: non-finite pose");
        return true;
    }
    if (USE_IMU && (!Vs[WINDOW_SIZE].allFinite() ||
                    !Bas[WINDOW_SIZE].allFinite() ||
                    !Bgs[WINDOW_SIZE].allFinite()))
    {
        ROS_WARN("failure: non-finite speed/bias");
        return true;
    }

    // 3) bias 幅值不再作为“重启”条件（这正是之前误重启的来源）。
    //    超限只 clamp（你已有 clampBlindBiases），不 reboot。
    return false;
}
```

> 与原版 VINS-Fusion 行为一致（原版直接 `return false;` 全关）。这里保留"非有限即重启 + grace"
> 是更稳的折中：真发散还能恢复，但不会因为一次粗糙初始化就抽搐。

验证：放同一个包，`grep -c "system reboot" run.log` 应从"几十上百"降到 0；RViz 轨迹变连续。

---

## 第 1 步：抽出 `VisualHealthMonitor`（解耦核心）

设计原则：**监测器是纯函数式的**——输入前端质量 + 后端统计，输出健康状态 + 降权 + 转移事件；
**不碰任何 Estimator 状态**（锚定、f_manager.clearState 等副作用留在 Estimator，由转移事件触发）。
这样它能脱离 ROS/Estimator 单元测试。

### 1.1 新建 `vins_estimator/src/estimator/visual_health_monitor.h`

```cpp
#pragma once
#include <algorithm>
#include "../featureTracker/feature_tracker.h"   // 复用已有 FrontendQuality

// 后端喂给监测器的统计量（从 f_manager / solver_flag 取，监测器不反向依赖 Estimator）
struct BackendStats {
    int    last_track_num    = 0;      // f_manager.last_track_num
    double last_avg_parallax = 0.0;    // f_manager.last_average_parallax (px)
    double min_info_eig      = -1.0;   // 可选：视觉信息矩阵最小特征值；<0 表示未提供
    bool   non_linear        = false;  // solver_flag == NON_LINEAR
};

enum class VisualHealth { HEALTHY = 0, DEGRADED = 1, BLIND = 2 };

struct HealthReport {
    VisualHealth state       = VisualHealth::HEALTHY;
    double visual_weight     = 1.0;    // 后端视觉降权基准 (1=不降权)
    bool   skip_visual_frame = false;  // 真 BLIND 时跳过本帧视觉
    bool   entered_blind     = false;  // 本次发生 (非BLIND)->BLIND
    bool   exited_blind      = false;  // 本次发生 BLIND->(非BLIND)
};

// 集中参数（替代散落的 BLIND_*/FRONTEND_* 全局，按 struct 分组、带默认值）
struct BlindParams {
    bool   enable                 = true;
    int    enter_track_num        = 8;
    int    exit_track_num         = 45;
    int    degraded_track_num     = 25;
    double parallax_threshold     = 2.0;    // px，进入闸门用
    double visual_weight_degraded = 1.0;
    double visual_weight_blind    = 0.25;
    int    quality_min_tracked    = 20;
    double min_lk_keep_ratio      = 0.35;
    double min_eigen              = 1e-6;
    double min_info_eig_thresh    = -1.0;   // <0 关闭可观测性判据
};

class VisualHealthMonitor {
public:
    explicit VisualHealthMonitor(const BlindParams& p = {}) : p_(p) {}
    void setParams(const BlindParams& p) { p_ = p; }
    void reset() { state_ = VisualHealth::HEALTHY; }

    // 每帧调用：唯一入口
    HealthReport update(const FrontendQuality& fq, const BackendStats& bs);

    VisualHealth state()   const { return state_; }
    bool isBlind()    const { return state_ == VisualHealth::BLIND; }
    bool isDegraded() const { return state_ == VisualHealth::DEGRADED; }

private:
    VisualHealth classify(const FrontendQuality& fq, const BackendStats& bs) const;
    bool frontendDegraded(const FrontendQuality& fq) const;
    bool frontendBlind(const FrontendQuality& fq, const BackendStats& bs) const;
    double weightFor(VisualHealth s) const;

    BlindParams  p_;
    VisualHealth state_ = VisualHealth::HEALTHY;
};
```

### 1.2 新建 `visual_health_monitor.cpp`（含"视差进入闸门"——治"一加速就飘"）

```cpp
#include "visual_health_monitor.h"

bool VisualHealthMonitor::frontendDegraded(const FrontendQuality& fq) const {
    const bool ransac_bad = fq.prev_points >= p_.quality_min_tracked &&
                            fq.tracked_after_ransac <= p_.degraded_track_num;
    return fq.low_tracking_quality || fq.weak_texture ||
           fq.poor_distribution || ransac_bad;
}

bool VisualHealthMonitor::frontendBlind(const FrontendQuality& fq, const BackendStats&) const {
    const int track = fq.prev_points > 0 ? fq.tracked_after_lk : fq.total_points;
    const bool severe_tex = fq.mean_track_eigen >= 0.0 && fq.mean_track_eigen < p_.min_eigen;
    return track <= p_.enter_track_num || severe_tex ||
           (fq.weak_texture && track <= p_.degraded_track_num);
}

VisualHealth VisualHealthMonitor::classify(const FrontendQuality& fq, const BackendStats& bs) const {
    // ★ 核心修复：进入退化前先看“是否可观测/有视差”。
    //   快速运动视差大 => 良态 => 不许进 DEGRADED/BLIND（之前漏了这个闸门）
    const bool high_parallax = bs.last_avg_parallax >= p_.parallax_threshold;
    const bool observable = (p_.min_info_eig_thresh < 0.0) ||
                            (bs.min_info_eig >= p_.min_info_eig_thresh);
    const bool well_constrained = high_parallax || observable;

    if (state_ == VisualHealth::BLIND) {
        const bool recovered = bs.last_track_num >= p_.exit_track_num &&
                               high_parallax && !frontendDegraded(fq);
        return recovered ? VisualHealth::HEALTHY : VisualHealth::BLIND;
    }

    if (well_constrained)                       // 良态：直接判健康，挡住误判
        return VisualHealth::HEALTHY;

    if (bs.last_track_num <= p_.enter_track_num || frontendBlind(fq, bs))
        return VisualHealth::BLIND;
    if (bs.last_track_num <= p_.degraded_track_num || frontendDegraded(fq))
        return VisualHealth::DEGRADED;
    return VisualHealth::HEALTHY;
}

double VisualHealthMonitor::weightFor(VisualHealth s) const {
    if (s == VisualHealth::DEGRADED) return p_.visual_weight_degraded;
    if (s == VisualHealth::BLIND)    return p_.visual_weight_blind;
    return 1.0;
}

HealthReport VisualHealthMonitor::update(const FrontendQuality& fq, const BackendStats& bs) {
    HealthReport r;
    // 初始化阶段或未启用：恒 HEALTHY，绝不干预（之前初始化失败的坑就来自介入过早）
    if (!p_.enable || !bs.non_linear) {
        state_ = VisualHealth::HEALTHY;
        return r;
    }
    const VisualHealth next = classify(fq, bs);
    r.entered_blind = (next == VisualHealth::BLIND && state_ != VisualHealth::BLIND);
    r.exited_blind  = (state_ == VisualHealth::BLIND && next != VisualHealth::BLIND);
    state_              = next;
    r.state             = next;
    r.visual_weight     = weightFor(next);
    r.skip_visual_frame = (next == VisualHealth::BLIND);
    return r;
}
```

### 1.3 Estimator 侧的胶水（副作用留在这里）

```cpp
// estimator.h
#include "visual_health_monitor.h"
VisualHealthMonitor health_;
HealthReport        health_report_;

// processImage 里，原 updateVisualHealth(...) 调用处替换为：
BackendStats bs;
bs.last_track_num    = f_manager.last_track_num;
bs.last_avg_parallax = f_manager.last_average_parallax;
bs.non_linear        = (solver_flag == NON_LINEAR);
// bs.min_info_eig   = ...  // 可选，第 2 步再接信息矩阵特征值
health_report_ = health_.update(frontend_quality, bs);

if (health_report_.entered_blind) {
    // —— 原 enterBlind 的“副作用”搬到这里（监测器不碰 Estimator 状态）——
    blind_start_time   = header;
    blind_anchor_valid = USE_IMU && solver_flag == NON_LINEAR;
    blind_ba0 = Bas[frame_count]; blind_bg0 = Bgs[frame_count];
    blind_v0  = Vs[frame_count];
    // f_manager.clearState();   // 如仍需要
    // idrAnchor(header);        // 接 IDR 时在这触发
}
if (health_report_.exited_blind) {
    // 原 exitBlind 的副作用 / IDR 接缝融合触发点
    blind_anchor_valid = false; blind_start_time = -1.0;
}
```

其余调用点统一替换：

| 旧调用 | 新调用 |
|---|---|
| `isBlind()` | `health_.isBlind()` |
| `isVisualDegraded()` | `health_.isDegraded()` |
| `shouldSkipVisualFrame(image, q)` | `health_report_.skip_visual_frame` |
| 优化里全局 `sqrt_info *= W_DEGRADED` | 用 `health_report_.visual_weight` 做逐特征 `ScaledLoss`（第 2 步） |

---

## 迁移对照表（哪段现有代码 → 去哪）

| estimator.cpp 现状（v2 行号） | 去向 | 说明 |
|---|---|---|
| `updateVisualHealth` (1180) | `VisualHealthMonitor::update`/`classify` | 纯判据逻辑搬入，**加视差进入闸门** |
| `shouldSkipVisualFrame` (1148) | `VisualHealthMonitor::frontendBlind` + report.skip_visual_frame | 合并进 classify |
| `enterBlind` (1120) 的判据部分 | monitor（产生 `entered_blind` 事件） | 判据与副作用分离 |
| `enterBlind` 的副作用（锚定/clearState） | 留在 Estimator 胶水 | 监测器不碰估计器状态 |
| `exitBlind` (1138) | 同上拆分 | |
| `isBlind` (1103)/`isVisualDegraded` (1108) | `health_.isBlind()/isDegraded()` | 薄封装可暂留转发 |
| `blindDuration` (1113) | 留 Estimator（属时间记账） | 或并入 IDR 层 |
| 成员 `visual_state/visual_track_num/visual_parallax` (224-226) | 删除，状态归 monitor | 单一真相源 |
| `BLIND_*`/`FRONTEND_*` 全局 (parameters.cpp) | 收进 `BlindParams` struct | 第 3 步配置结构化 |

---

## 单元测试（解耦后白拿的收益）

监测器无 ROS/Estimator 依赖，可直接喂合成序列测：

```cpp
TEST(VisualHealthMonitor, FastMotionStaysHealthy) {
    BlindParams p; VisualHealthMonitor m(p);
    FrontendQuality fq{};                 // 模拟快速运动：跟踪数掉、但…
    fq.prev_points = 200; fq.tracked_after_lk = 20; fq.low_tracking_quality = true;
    BackendStats bs; bs.non_linear = true;
    bs.last_track_num = 20;               // 计数低
    bs.last_avg_parallax = 8.0;           // …视差高 => 应判 HEALTHY，不漂
    auto r = m.update(fq, bs);
    EXPECT_EQ(r.state, VisualHealth::HEALTHY);   // 闸门生效
    EXPECT_FALSE(r.skip_visual_frame);
}

TEST(VisualHealthMonitor, TrueLowTextureEntersBlind) {
    BlindParams p; VisualHealthMonitor m(p);
    FrontendQuality fq{}; fq.total_points = 5; fq.weak_texture = true;
    BackendStats bs; bs.non_linear = true; bs.last_track_num = 5; bs.last_avg_parallax = 0.3;
    EXPECT_EQ(m.update(fq, bs).state, VisualHealth::BLIND);
}
```

之前那些"快速运动误判退化""初始化期间过早介入"的回归，从此能用测试钉死，不必每次跑整包。

---

## 落地顺序与验证

1. **第 0 步**（failureDetection 策略化）→ 放包，确认 `system reboot` 归零、RViz 连续。**先只做这步并验证。**
2. 新增 `visual_health_monitor.{h,cpp}`，加进 CMakeLists。
3. processImage 里替换调用点（1.3），删掉 `visual_state` 等成员，旧 `updateVisualHealth/shouldSkipVisualFrame/enterBlind/exitBlind` 函数体清空或删除。
4. 编译 + 单测 + 放包：行为应与改前一致（甚至更稳，因为加了视差闸门）。
5. 之后接第 2 步（逐特征 `ScaledLoss` 用 `visual_weight`）、第 3 步（`BlindParams` YAML 化）、第 5 步（IDR 输出仲裁层）。

---

### 参考
- OpenVINS (Geneva et al., ICRA 2020) — 模块化/类型系统/配置系统的工程标杆
- Zhang, Kaess, Singh, *On Degeneracy of Optimization-based State Estimation*, ICRA 2016 — `min_info_eig` 可观测性判据来源
- HeRO (arXiv:2008.09679) — 韧性层 / 源切换架构
