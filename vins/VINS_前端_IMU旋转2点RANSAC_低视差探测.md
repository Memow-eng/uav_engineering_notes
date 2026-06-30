# 前端小优化：IMU 旋转辅助的 2-point RANSAC 剔外点 +（白送的）低视差探测

> 用 IMU 把旋转拿掉，对极约束退化到 2-DoF 平移方向，2 点即可 RANSAC：
> 比 5/8 点基础矩阵更小、更稳，低视差/高速下尤其明显；
> 同时**白送一个低视差/纯旋转信号**，直接喂给健康监测的 `LOW_PARALLAX`（不判退化）。

---

## 0. 几何原理（两种 regime）

记两帧间相机相对旋转 `R`（cur←prev，由 IMU 得），bearing 单位向量 `bᵢ`(prev)、`bⱼ`(cur)。
把 prev 旋到 cur 帧：`bᵢ' = R·bᵢ`。

- **去旋转视差** `pₖ = ‖bⱼ − bᵢ'‖`：内点在纯旋转下 ≈0，错匹配会偏大。
- **对极法向** `nₖ = bⱼ × bᵢ'`：真实平移方向 `t` 满足 `t·nₖ = 0`（内点）。

两种处理：
1. **低视差/纯旋转**（中位 `pₖ` 很小）：`t` 不可解，但**用去旋转残差 `pₖ` 就能剔外点**（内点残差小、错匹配残差大），且置位 `low_parallax`。
2. **视差充足**：2 点最小解 `t = nₐ × n_b`，RANSAC 数内点 `|t·nₖ|<阈值`。顺带用内点 `nₖ` 的散布条件数判"是否接近低视差"。

---

## 1. 前端：plumbing（把 IMU 旋转喂进 tracker）

`feature_tracker.h` 新增：
```cpp
public:
    void setRelativeRotation(const Eigen::Matrix3d &R_cur_prev);   // estimator 每帧调用
    bool lowParallax() const { return low_parallax_; }             // 低视差信号供后端读
    void rejectWithR();                                            // 新的剔外点
private:
    Eigen::Matrix3d R_cur_prev_ = Eigen::Matrix3d::Identity();
    bool R_valid_     = false;
    bool low_parallax_ = false;
```

`feature_tracker.cpp`：
```cpp
void FeatureTracker::setRelativeRotation(const Eigen::Matrix3d &R) { R_cur_prev_ = R; R_valid_ = true; }
```

`estimator.cpp` —— 算相机系相对旋转（用 IMU 陀螺积分），在 `trackImage` 之前喂进去：
```cpp
// 你已经在 predictPtsInNextFrame 用过 IMU 旋转,这里同源:
//   R_ccur_cprev = ric^T · ΔR_body · ric
bool Estimator::getRelativeRotationCam(double t0, double t1, Eigen::Matrix3d &R_cur_prev_cam)
{
    if (!USE_IMU) return false;
    Eigen::Quaterniond dq = Eigen::Quaterniond::Identity();
    // 在 [t0,t1] 用中点法积分 (gyr - Bg) 得到 body 相对旋转 ΔR_body
    // —— 需 IMU 缓存覆盖该区间;不够则 return false(回退 F)——
    if (!integrateGyroBetween(t0, t1, dq)) return false;     // 你按现有 IMU 缓存实现
    R_cur_prev_cam = ric[0].transpose() * dq.toRotationMatrix() * ric[0];
    return true;
}

// inputImage 里,trackImage 之前:
Eigen::Matrix3d Rrel;
if (prevImgTime_ > 0 && getRelativeRotationCam(prevImgTime_, curImgTime_, Rrel))
    featureTracker.setRelativeRotation(Rrel);
// 否则不调 setRelativeRotation,rejectWithR 内部自动回退 rejectWithF
```

> **时序提醒**：多线程模式下 `trackImage` 可能先于该区间 IMU 到齐。两条路：
> (a) 单线程跑（最稳）；(b) 接受用"上一可用区间"的旋转近似（高频 IMU 下误差极小）；
> 覆盖不足时 `getRelativeRotationCam` 返回 false → 自动回退 F 矩阵，安全。

---

## 2. 前端：`rejectWithR()`（替换/补充 `rejectWithF`）

```cpp
void FeatureTracker::rejectWithR()
{
    low_parallax_ = false;
    const int N = static_cast<int>(cur_pts.size());
    if (N < 8) return;
    if (!R_valid_) { rejectWithF(); return; }          // 无 IMU 旋转 → 回退 F

    std::vector<Eigen::Vector3d> bj(N), n(N);
    std::vector<double> par(N);
    for (int k = 0; k < N; ++k)
    {
        Eigen::Vector3d ri, rj;
        m_camera[0]->liftProjective(Eigen::Vector2d(prev_pts[k].x, prev_pts[k].y), ri);
        m_camera[0]->liftProjective(Eigen::Vector2d(cur_pts[k].x,  cur_pts[k].y ), rj);
        Eigen::Vector3d bi = (R_cur_prev_ * ri).normalized();   // prev 旋到 cur 帧
        bj[k] = rj.normalized();
        n[k]  = bj[k].cross(bi);                                 // t ⊥ n
        par[k]= (bj[k] - bi).norm();                            // 去旋转视差
    }

    std::vector<uchar> status(N, 1);

    // —— 判 regime:中位去旋转视差 ——
    std::vector<double> ps = par;
    std::nth_element(ps.begin(), ps.begin() + ps.size()/2, ps.end());
    const double med_par = ps[ps.size()/2];

    if (med_par < LOWPAR_PARALLAX)                              // 低视差/纯旋转
    {
        low_parallax_ = true;
        for (int k = 0; k < N; ++k)
            status[k] = (par[k] < LOWPAR_RESIDUAL) ? 1 : 0;     // 去旋转残差剔外点
    }
    else                                                        // 视差充足:2-point t-RANSAC
    {
        int best_in = 0; std::vector<uchar> best(N, 1);
        std::mt19937 rng(12345u);
        for (int it = 0; it < RANSAC_ITERS; ++it)
        {
            int a = rng() % N, b = rng() % N; if (a == b) continue;
            Eigen::Vector3d t = n[a].cross(n[b]);
            if (t.norm() < 1e-9) continue;
            t.normalize();
            int cnt = 0; std::vector<uchar> cur(N, 0);
            for (int k = 0; k < N; ++k)
            { if (std::fabs(t.dot(n[k])) < RANSAC_THRESH) { cur[k] = 1; ++cnt; } }
            if (cnt > best_in) { best_in = cnt; best = cur; }
        }
        status = best;

        // 顺带:内点 n 的散布条件数 → 判“接近低视差”(t 不唯一)
        Eigen::Matrix3d M = Eigen::Matrix3d::Zero(); int m = 0;
        for (int k = 0; k < N; ++k) if (status[k]) { M += n[k]*n[k].transpose(); ++m; }
        if (m >= 5)
        {
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(M);
            double lmin = es.eigenvalues()(0), lmid = es.eigenvalues()(1);  // 升序
            if (lmid > 0 && lmin / lmid > LOWPAR_COND_RATIO)   // 各向同性=平移方向不可分
                low_parallax_ = true;
        }
    }

    reduceVector(prev_pts, status);
    reduceVector(cur_pts, status);
    reduceVector(cur_un_pts, status);
    reduceVector(ids, status);
    reduceVector(track_cnt, status);
    reduceVector(track_quality, status);
}
```

把 `trackImage` 里那处 `rejectWithF();` 换成 `rejectWithR();` 即可。

---

## 3. 低视差信号接到后端（关键收益）

`low_parallax_` 通过特征消息或 tracker getter 传给 estimator，喂给上一轮设计的健康监测：

```cpp
// 处理图像时:
bool low_par = featureTracker.lowParallax();
if (low_par) {
    // ★ 不判退化、不进 blind、视觉权重保持 1.0
    health_report_.state = VisualHealth::HEALTHY;   // 或单独 LOW_PARALLAX 标志
    defer_triangulation_ = true;                     // f_manager.triangulate 跳过低视差特征
    marginalization_flag = MARGIN_SECOND_NEW;        // 保住有平移的关键帧
}
```

- `triangulate()` 里：`defer_triangulation_` 为真时，对去旋转视差不够的特征**不写深度**、保持 2D 跟踪。
- **绝不**因为 `low_par` 去触发 blind / clearState / 冻速度——这正是把"低视差"和"退化"分开。

---

## 4. 参数（bearing 单位；× FOCAL_LENGTH 约等于像素）

```yaml
use_rot_ransac: 1
lowpar_parallax:    0.020   # 中位去旋转视差 < 此 → 低视差 regime (~1.1°)
lowpar_residual:    0.012   # 低视差下剔外点阈值(去旋转残差)
ransac_thresh:      0.004   # t-RANSAC 角度残差阈值 (~0.23°)
ransac_iters:       200
lowpar_cond_ratio:  0.35    # 内点 n 条件数 λmin/λmid > 此 → 判低视差
```
> 阈值都按 bearing(归一化平面)给，乘以 `FOCAL_LENGTH` 约等于像素值便于直觉调参。
> 先用上面起点，看 `rejectWithR` 内点率 + `low_parallax` 触发是否合理，再微调。

---

## 5. 收益小结 & 验证

一个小改同时干三件事：
1. **更干净的 inlier**：低视差/高速下内点率显著高于 F 矩阵（F 此时本身退化）。
2. **更稳**：旋转来自 IMU 不参与拟合，只拟合 2-DoF。
3. **白送低视差探测**：直接喂 `LOW_PARALLAX`，触发延迟三角化而非误判退化。

验证：
- 日志打 `rejectWithR: N->M (inlier%)` 与 `low_parallax`，对比换之前的 `rejectWithF` 内点率。
- 做一段纯旋转/快速偏航：应看到 `low_parallax=1`、深度不发散（延迟三角化生效）、轨迹不飘。
- IMU 覆盖不足时确认回退到 `rejectWithF`，不崩。

---

### 参考
- RD-VIO（Li et al.）— 纯旋转检测 + 延迟三角化（低视差信号的用法）
- RISE-VIO — 旋转补偿的视差率筛选 + IMU 先验引导 GNC 剔外点
- 2-point / 1-point RANSAC with known rotation — Scaramuzza 等（IMU 已知旋转下的最小解 RANSAC）
