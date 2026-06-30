# VINS-Fusion 高速漂移修复：gyro-aided 预测 + 逐特征视觉协方差

> 适用对象：在 VINS-Fusion 上增加了 blind / visual-degraded 处理的改版。
> 目标：解决"速度一快就漂"——根因是 blind/degraded 检测把**快速运动**误判成**视觉退化**，
> 进而降权甚至丢弃全部视觉、纯靠 IMU 递推导致漂移。
> 本文给出两处可直接套用的补丁。

---

## 0. 背景与原理

快速运动会同时压低跟踪数、LK 保持率、角点强度（运动模糊），于是基于"计数"的退化检测
误判为退化；进入 DEGRADED 后视觉被全局降权，进入 BLIND 后 `if(!isBlind())` 直接关掉全部
视觉残差，系统退化为 IMU 死递推 → 漂移。

而快速运动恰恰是**视差最大、视觉最该被信任**的时刻。两处补丁分别从前端和后端入手：

| 补丁 | 作用域 | 解决的问题 |
|------|--------|-----------|
| (A) gyro-aided 预测 | 前端 LK 初值 | 高速段别再丢点、别被误判成退化 |
| (B) 逐特征视觉协方差 | 后端优化 | 即使真退化也"软过渡"，不再一刀切丢光视觉 |

两处一起上：(A) 治"误判"，(B) 治"丢弃"。

---

## 1. 补丁 (A)：gyro-aided 预测

**文件**：`vins_estimator/src/estimator/estimator.cpp`
**操作**：整体替换 `Estimator::predictPtsInNextFrame()`

### 改动要点

- 旋转项用 IMU 的 `latest_Q`（陀螺驱动），平移项保留常速外推。
- **对当前帧所有可见特征都生成预测**：
  - 已三角化的，用 `estimated_depth` 精确投影；
  - 未三角化的（含刚检测到的新点），用"当前视线 × 场景中值深度"做旋转主导的种子。
- 高速时像素位移以旋转为主，IMU 旋转预测能把 LK 初值拉回收敛域，丢点大幅减少。

> 配合点：现有 `FeatureTracker::setPrediction()` 已经会用相机模型 `spaceToPlane` 投影预测点，
> 并对没预测到的点用中位位移兜底。本补丁让更多特征拿到**精确的逐特征预测**，无需改 `setPrediction`。

### 代码

```cpp
void Estimator::predictPtsInNextFrame()
{
    if (frame_count < 2)
        return;

    Eigen::Matrix4d curT, prevT, nextT;
    getPoseInWorldFrame(curT);
    getPoseInWorldFrame(frame_count - 1, prevT);
    nextT = curT * (prevT.inverse() * curT);          // 平移：常速外推
    {
        std::lock_guard<std::mutex> lock(mPropagate);
        if (solver_flag == NON_LINEAR)
            nextT.block<3, 3>(0, 0) = latest_Q.toRotationMatrix();  // 旋转：IMU(陀螺)驱动
    }
    const Eigen::Matrix3d nextR = nextT.block<3, 3>(0, 0);
    const Eigen::Vector3d nextP = nextT.block<3, 1>(0, 3);

    // 场景中值深度，给未三角化的特征当兜底深度
    std::vector<double> depths;
    for (auto &it : f_manager.feature)
        if (it.estimated_depth > 0) depths.push_back(it.estimated_depth);
    double d_med = 5.0;
    if (!depths.empty())
    {
        std::nth_element(depths.begin(), depths.begin() + depths.size() / 2, depths.end());
        d_med = depths[depths.size() / 2];
    }

    map<int, Eigen::Vector3d> predictPts;
    for (auto &it_per_id : f_manager.feature)
    {
        int lastIndex = it_per_id.start_frame + (int)it_per_id.feature_per_frame.size() - 1;
        if (lastIndex != frame_count)         // 只预测在当前帧仍可见的特征
            continue;

        Eigen::Vector3d pts_w;
        if (it_per_id.estimated_depth > 0)
        {
            int firstIndex = it_per_id.start_frame;
            Eigen::Vector3d pts_c0 = ric[0] * (it_per_id.estimated_depth *
                                     it_per_id.feature_per_frame[0].point) + tic[0];
            pts_w = Rs[firstIndex] * pts_c0 + Ps[firstIndex];
        }
        else
        {
            const Eigen::Vector3d &bearing = it_per_id.feature_per_frame.back().point;
            Eigen::Vector3d pts_c = ric[0] * (d_med * bearing) + tic[0];
            pts_w = Rs[frame_count] * pts_c + Ps[frame_count];   // 旋转主导的种子
        }

        Eigen::Vector3d pts_local = nextR.transpose() * (pts_w - nextP);
        Eigen::Vector3d pts_cam   = ric[0].transpose() * (pts_local - tic[0]);
        if (pts_cam.z() > 0.1)                // 必须在相机前方
            predictPts[it_per_id.feature_id] = pts_cam;
    }
    featureTracker.setPrediction(predictPts);
}
```

### 依赖检查（均已存在，无需新增）

- 头文件 `<algorithm>`（`estimator.cpp` 已 include）
- 成员 `latest_Q`、`mPropagate`（`estimator.h` 已声明）

---

## 2. 补丁 (B)：逐特征视觉协方差

**文件**：`vins_estimator/src/estimator/estimator.cpp`（`optimization()`）、`estimator.h`
**操作**：新增 helper `visualConfidence()`，并改写 `optimization()` 的视觉残差部分

### 改动要点

- 不再用 `if(!isBlind())` 把视觉整段关掉，也不再全局缩放 `sqrt_info`。
- 每个特征算一个置信度 `w∈(0,1]`，用 `ceres::ScaledLoss` 给它的视觉残差降权。
- 退化越深、轨迹越短，`w` 越小；但**好特征始终参与**，不会一刀切丢光。
- `ScaledLoss(loss, w)` 等价于把该特征信息矩阵乘以 `w`（cost ≈ w·rᵀΣ⁻¹r），方向正确。

### 2.1 新增 helper

`estimator.h` 中声明：

```cpp
double visualConfidence(const FeaturePerId &f) const;
```

`estimator.cpp` 中实现：

```cpp
double Estimator::visualConfidence(const FeaturePerId &f) const
{
    // 1) 全局视觉状态：软降权，不再 on/off
    double w_state = 1.0;
    if (visual_state == VISUAL_DEGRADED) w_state = BLIND_VISUAL_WEIGHT_DEGRADED; // 例如 0.7
    else if (visual_state == VISUAL_BLIND) w_state = BLIND_VISUAL_WEIGHT_BLIND;  // 例如 0.25，>0 即可

    // 2) 轨迹长度：跟得越久越可信，5 帧饱和
    double w_len = std::min(1.0, f.feature_per_frame.size() / 5.0);

    // 3) 预留前端逐特征质量接口（暂置 1，将来把 patch 误差/反向光流偏差塞进来）
    double w_q = 1.0;

    return std::max(0.05, w_state * w_len * w_q);
}
```

### 2.2 改写 optimization() 视觉部分

**删除**现有的全局缩放与硬门（以及循环后恢复 `sqrt_info` 的几行）：

```cpp
// —— 删除：全局缩放 ——
if (isVisualDegraded()) {
    ProjectionTwoFrameOneCamFactor::sqrt_info *= BLIND_VISUAL_WEIGHT_DEGRADED;
    ProjectionTwoFrameTwoCamFactor::sqrt_info *= BLIND_VISUAL_WEIGHT_DEGRADED;
    ProjectionOneFrameTwoCamFactor::sqrt_info *= BLIND_VISUAL_WEIGHT_DEGRADED;
}
// —— 删除：硬门 ——
if (!isBlind())
{
    for (auto &it_per_id : f_manager.feature) { ... }
}
// —— 删除：循环后 sqrt_info 的 backup / restore 几行 ——
```

**改为**：循环始终执行，每个特征套一个带权鲁棒核：

```cpp
for (auto &it_per_id : f_manager.feature)
{
    it_per_id.used_num = it_per_id.feature_per_frame.size();
    if (it_per_id.used_num < 4)
        continue;
    ++feature_index;

    // 每个特征一个独立的带权鲁棒核：
    // ScaledLoss 拥有自己的 HuberLoss，Problem 析构时一并释放，无双重释放问题
    const double w = visualConfidence(it_per_id);
    ceres::LossFunction *feat_loss =
        new ceres::ScaledLoss(new ceres::HuberLoss(1.0), w, ceres::TAKE_OWNERSHIP);

    int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;
    Vector3d pts_i = it_per_id.feature_per_frame[0].point;

    // ……（保留你原有的观测下采样 max_obs 逻辑）……

    for (auto &it_per_frame : it_per_id.feature_per_frame)
    {
        imu_j++;
        if (imu_i != imu_j)
        {
            ProjectionTwoFrameOneCamFactor *f_td =
                new ProjectionTwoFrameOneCamFactor(pts_i, it_per_frame.point,
                    it_per_id.feature_per_frame[0].velocity, it_per_frame.velocity,
                    it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
            problem.AddResidualBlock(f_td, feat_loss,        // ← 用 feat_loss，不再用全局 loss_function
                para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0],
                para_Feature[feature_index], para_Td[0]);
        }

        if (STEREO && it_per_frame.is_stereo)
        {
            Vector3d pts_j_right = it_per_frame.pointRight;
            if (imu_i != imu_j)
            {
                ProjectionTwoFrameTwoCamFactor *f =
                    new ProjectionTwoFrameTwoCamFactor(pts_i, pts_j_right,
                        it_per_id.feature_per_frame[0].velocity, it_per_frame.velocityRight,
                        it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                problem.AddResidualBlock(f, feat_loss,       // ← 同样换成 feat_loss
                    para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Ex_Pose[1],
                    para_Feature[feature_index], para_Td[0]);
            }
            else
            {
                ProjectionOneFrameTwoCamFactor *f =
                    new ProjectionOneFrameTwoCamFactor(pts_i, pts_j_right,
                        it_per_id.feature_per_frame[0].velocity, it_per_frame.velocityRight,
                        it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                problem.AddResidualBlock(f, feat_loss,       // ← 同样换成 feat_loss
                    para_Ex_Pose[0], para_Ex_Pose[1],
                    para_Feature[feature_index], para_Td[0]);
            }
        }
        f_m_cnt++;
    }
}
```

> 内存说明：每个特征 new 一个 `ScaledLoss`，它以 `TAKE_OWNERSHIP` 持有自己的 `HuberLoss`；
> `ceres::Problem` 析构时会释放每个 `ScaledLoss` 及其内部 `HuberLoss`，不存在双重释放。

---

## 3. 配套改动

### 3.1 新增参数 `BLIND_VISUAL_WEIGHT_BLIND`

`parameters.h`：

```cpp
extern double BLIND_VISUAL_WEIGHT_BLIND;
```

`parameters.cpp`（默认值 + 读取）：

```cpp
double BLIND_VISUAL_WEIGHT_BLIND = 0.25;
// 在 readParameters() 内：
readOptionalParam(fsSettings, "blind_visual_weight_blind", BLIND_VISUAL_WEIGHT_BLIND);
```

config yaml：

```yaml
blind_visual_weight_degraded: 1.0   # 先调回 1.0，验证软降权本身是否已够稳
blind_visual_weight_blind: 0.25     # 真 BLIND 时的视觉残余权重，>0 即可
```

### 3.2 去掉 processImage 里多余的硬门

`processImage()` 的 NON_LINEAR 分支中，下面两处的 `if (!isBlind())` 一并去掉，
让前端三角化 / 外点剔除照常跑，保持整条链路一致（真没特征时它们自然是空操作）：

```cpp
// 改前
if (!isBlind())
    f_manager.triangulate(frame_count, Ps, Rs, tic, ric);
...
if (!isBlind())
{
    outliersRejection(removeIndex);
    f_manager.removeOutlier(removeIndex);
}

// 改后：去掉 if(!isBlind()) 包裹，直接调用
f_manager.triangulate(frame_count, Ps, Rs, tic, ric);
...
outliersRejection(removeIndex);
f_manager.removeOutlier(removeIndex);
```

---

## 4. 应用步骤与验证清单

1. 替换 `predictPtsInNextFrame()`（补丁 A）。
2. `estimator.h` 加 `visualConfidence()` 声明；`estimator.cpp` 加其实现（补丁 B-1）。
3. 改写 `optimization()` 视觉残差部分：删全局缩放 + 硬门，改逐特征 `ScaledLoss`（补丁 B-2）。
4. 加参数 `BLIND_VISUAL_WEIGHT_BLIND`，yaml 里 `blind_visual_weight_degraded` 先回 1.0（§3.1）。
5. 去掉 `processImage` 里两处 `if(!isBlind())`（§3.2）。
6. 编译、跑高速序列，确认：
   - 日志里 `VINS visual state -> 1/2`（DEGRADED/BLIND）的翻转明显减少；
   - 高速段轨迹不再发散；
   - 进入真退化时是平滑过渡而非视觉突然丢光。

---

## 5. 后续可选增强（更接近 Yoon et al. 的逐对应不确定性）

把前端的逐特征质量透传到后端，填进补丁 B 的 `w_q`：

- 反向光流偏差 `distance(prev_pts[i], reverse_pts[i])`（越大越不可信）；
- patch 误差（参考点 patch 与目标点 patch 的 RMSE）；
- IMU 预测点与实测点的偏差（越大说明该点越可能是被遮挡/模糊污染的外点）。

实现上需要扩展 feature 消息（当前 `Matrix<double,7,1>`，可加一个 quality 通道），
在前端写入、后端读到 `FeaturePerFrame` 里，供 `visualConfidence()` 使用。
这样退化处理就从"按帧/按状态"细化到"按对应点"，对运动模糊与遮挡最鲁棒。

---

### 参考

- S. Yoon, J. Kim, S. Sull, *Inertial Guided Uncertainty Estimation of Feature Correspondence in VIO/SLAM*, arXiv:2311.03722
- W. Huang, H. Liu, *A Robust Pixel-Aware Gyro-Aided KLT Feature Tracker for Large Camera Motions*, IEEE TIM 2022
- M. Hwangbo, J.-S. Kim, T. Kanade, *Inertial-Aided KLT Feature Tracking for a Moving Camera*, IROS 2009
- J. Zhang, M. Kaess, S. Singh, *On Degeneracy of Optimization-based State Estimation Problems*, ICRA 2016
