# 工程落地：根治"动态运动被误判退化 / blind 翻转"

> 现象（你的 log）：`pts=180` 恒定、`flow=7~32`、`tracks` 在 25 附近抖 → DEGRADED↔HEALTHY 疯狂翻转，
> 最后 `eig=3.3e-5` 触发 BLIND。
> 病根：`classify` 用**存活轨迹数**和**裸 eig** 判退化——这两个量在动态运动下都会塌，于是把
> "运动"误判成"退化"。`pts=180` 恒定就是铁证：特征一直检得出，根本不是退化。

下面三处改动，都对着你 v3 的 `visual_health_monitor.cpp` / `estimator.cpp`。

---

## 改动 1：`classify()` 判据换成"可检测性 + 运动感知"（核心）

**文件**：`estimator/visual_health_monitor.cpp`，整体替换 `classify()`

原则：
- **退化看 `pts`(可检测性) 和 `静止下的 eig`(纹理)，不看 `tracks`(存活)**。
- **eig 低只在静止时算退化**（动态低 eig = 运动模糊，不是没纹理）。
- 不再依赖 `visual_parallax`（你 log 里恒 0，`parallax_num==0` 时失效，见改动 3）。

```cpp
VisualState VisualHealthMonitor::classify(const VisualHealthSnapshot &s,
                                          bool blind_enable,
                                          bool solver_non_linear,
                                          VisualState current_state,
                                          bool /*blind_active*/) const
{
    if (!blind_enable || !solver_non_linear)
        return current_state;

    const int    pts  = s.image_points;        // 可检测特征数(=MAX_CNT 时恒高)
    const double flow = s.mean_pixel_flow;      // 运动量
    const double eig  = s.mean_track_eigen;     // 角点强度(动态会被模糊压低)

    // —— 运动判定:特征够 + 在动 ——
    const bool dynamic = (pts >= BLIND_PTS_OK) && (flow > BLIND_FLOW_DYN);

    // —— 真退化判定(与运动无关)——
    const bool cant_detect        = pts < BLIND_PTS_MIN;                    // 检不出特征
    const bool weak_texture_static = (eig >= 0.0 && eig < FRONTEND_QUALITY_MIN_EIGEN)
                                     && (flow < BLIND_FLOW_STATIC);          // 仅静止下的弱纹理才算
    const bool genuinely_degraded = cant_detect || weak_texture_static || s.poor_distribution;

    // —— 瞬时目标态(迟滞/去抖在 Estimator 侧做)——
    VisualState target;
    if (pts < BLIND_PTS_BLIND)                  // 几乎完全检不出 → BLIND
        target = VISUAL_BLIND;
    else if (genuinely_degraded && !dynamic)    // 真退化且非动态 → DEGRADED
        target = VISUAL_DEGRADED;
    else
        target = VISUAL_HEALTHY;                 // pts 够 = 健康(哪怕 tracks 掉 / eig 低 / flow 高)

    // BLIND 维持:只有真的恢复(能检出 + 非退化)才出,不再卡在恒 0 的 parallax 上
    if (current_state == VISUAL_BLIND && target != VISUAL_BLIND)
    {
        const bool recovered = (pts >= BLIND_PTS_OK) && !genuinely_degraded;
        if (!recovered) target = VISUAL_BLIND;
    }
    return target;
}
```

`shouldSkipVisualFrame` 同理收紧——只在 `pts < BLIND_PTS_BLIND` 时才跳过视觉帧（真没特征），
其余一律不跳：

```cpp
bool VisualHealthMonitor::shouldSkipVisualFrame(const VisualHealthSnapshot &s,
        bool blind_enable, bool use_imu, bool solver_non_linear,
        VisualState current_state, bool blind_active) const
{
    if (!blind_enable || !use_imu || !solver_non_linear) return false;
    const bool truly_blind = s.image_points < BLIND_PTS_BLIND;
    const bool hold = (current_state == VISUAL_BLIND) && blind_active &&
                      (s.image_points < BLIND_PTS_OK);     // 没恢复到可检测就维持
    return truly_blind || hold;
}
```

---

## 改动 2：去抖 + 迟滞（杀掉翻转）

**文件**：`estimator.h` 加成员 + `estimator.cpp` 改 `updateVisualHealth`

现在单帧一判就转移，`tracks` 在 24/41 抖就翻。改成**连续 N 帧一致才转移**，且
**慢进(退化)快出(恢复)**。

`estimator.h`：
```cpp
VisualState pending_state_ = VISUAL_HEALTHY;
int         pending_count_ = 0;
```

`estimator.cpp` —— 替换 `updateVisualHealth` 的转移段：
```cpp
void Estimator::updateVisualHealth(const map<int, vector<pair<int, FeatureObservation>>> &image,
                                   const FrontendQuality &frontend_quality,
                                   double header)
{
    if (!BLIND_ENABLE || solver_flag != NON_LINEAR) return;

    visual_track_num = f_manager.last_track_num;
    visual_parallax  = f_manager.last_average_parallax;          // 仅日志
    const VisualHealthSnapshot snap =
        makeVisualHealthSnapshot(image, frontend_quality, visual_track_num, visual_parallax);
    const VisualHealthMonitor monitor;
    const VisualState target = monitor.classify(snap, BLIND_ENABLE,
                                                solver_flag == NON_LINEAR, visual_state, blind_active);

    // —— 去抖:连续 need 帧一致才转移;退化慢、恢复快 ——
    if (target == visual_state)
    {
        pending_count_ = 0;
    }
    else
    {
        if (target == pending_state_) ++pending_count_;
        else { pending_state_ = target; pending_count_ = 1; }

        const int need = (target == VISUAL_HEALTHY) ? 1 : BLIND_DEBOUNCE_FRAMES;  // 例如 5
        if (pending_count_ >= need)
        {
            const VisualState old = visual_state;
            visual_state   = target;
            pending_count_ = 0;

            if (visual_state == VISUAL_BLIND && old != VISUAL_BLIND)      enterBlind(header);
            else if (old == VISUAL_BLIND && visual_state != VISUAL_BLIND) exitBlind(header);

            ROS_WARN("visual state %d -> %d, pts=%d, tracks=%d, flow=%.1f, eig=%.3g, par=%.2f",
                     (int)old, (int)visual_state, frontend_quality.total_points,
                     visual_track_num, frontend_quality.mean_pixel_flow,
                     frontend_quality.mean_track_eigen, visual_parallax);
        }
    }

    if (visual_state == VISUAL_HEALTHY && blind_anchor_valid)
    { blind_anchor_valid = false; blind_start_time = -1.0; }
}
```

---

## 改动 3：parallax 信号修正（次要，但别让它误导）

**文件**：`feature_manager.cpp` 的 `addFeatureCheckParallax`

`parallax_num==0` 时它保持 0（line 108），动态时恰好触发 → 报 `parallax=0.00` 误导。
要么**保持上一帧值**，要么干脆只当日志用（改动 1/2 已不依赖它）：

```cpp
if (parallax_num == 0)
{
    // 不要清 0;保持上一次的值,避免动态时误报 0
    return true;   // 视差不足,仍按关键帧处理
}
else
{
    last_average_parallax = parallax_sum / parallax_num * FOCAL_LENGTH;
    return parallax_sum / parallax_num >= MIN_PARALLAX;
}
```

> 真要在判据里用视差，别用这个 `last_average_parallax`（动态失效），用上一篇 `rejectWithR`
> 的**去旋转视差 `low_parallax_`**——它在动态时不失效，且能分开旋转/平移。

---

## 参数（parameters.h/.cpp + yaml）

```yaml
blind_pts_ok:        80     # pts ≥ 此 → 场景可检测,判健康
blind_pts_min:       40     # pts < 此 → 真的检不出 → 退化
blind_pts_blind:     15     # pts < 此 → 几乎无特征 → BLIND
blind_flow_dyn:      8.0    # flow > 此 → 动态(运动)
blind_flow_static:   3.0    # flow < 此 → 静止(才用 eig 判纹理)
blind_debounce_frames: 5    # 连续 N 帧一致才转移(退化方向)
```

在你这条 log 上代入：`pts=180 ≥ 80` 恒成立 → `genuinely_degraded=false`、`dynamic=true`
→ **target 恒为 HEALTHY** → 不再进 DEGRADED/BLIND、不再翻转。病根直接消失。

---

## 工程落地：安全部署 + 验证

1. **A/B 开关**：新判据放在 `if (BLIND_NEW_CLASSIFY)` 后面，老逻辑保留，yaml 一键切回，方便对比/回滚。
2. **离线回归**：放同一个包，统计 `visual state ->` 出现次数：
   - 改前：几十上百次翻转 + BLIND；
   - 改后：应为 0（这条健康序列上根本不该进退化）。
   这是最直接的验收数字。
3. **再造一段动态**：人为快速偏航/平移，确认：`pts` 仍高 → 保持 HEALTHY；只有真遮住镜头
   (`pts` 真的掉到 <40) 才进 DEGRADED、<15 才 BLIND。
4. **遥测**：持续打 `pts / tracks / flow / eig / visual_state`，动态时 `pts` 高而 `tracks` 低
   是正常的（运动冲存活轨迹），监测器不该对此反应。

---

## 一句话

把退化判据从 **"存活轨迹数 tracks + 裸 eig"** 换成 **"可检测性 pts + 静止下 eig"**，
加 **连续 N 帧去抖 + 慢进快出**，并停用恒 0 的 `last_average_parallax`。
`pts=180` 恒定的序列从此恒 HEALTHY，动态运动不再被误判为退化。
