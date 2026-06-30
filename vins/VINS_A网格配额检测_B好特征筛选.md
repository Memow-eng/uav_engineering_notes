# 前端分布 + 后端点选择：A 网格配额检测 + B 好特征(可观测性)筛选

> A 治"点全挤在左半边"——把全图单阈值检测改成**逐格配额 + 空格降阈值**（ORB-SLAM 式）。
> B 在点有富余时，用 **Max-logDet 贪心**按"对位姿估计的信息贡献"选最优子集，提精度 + 降延迟。
> 先上 A（直接见效、低风险），点铺开后再上 B。

---

## A. 网格配额检测（前端，治分布偏）

**文件**：`featureTracker/feature_tracker.cpp`
**操作**：整体替换 `addAdaptiveCorners`

### 问题根因
你现在 `goodFeaturesToTrack(cur_img, …, 0.01, MIN_DIST, mask)` 是**全图单次检测**，
`qualityLevel=0.01` 相对**全图最强角点**：左半纹理强 → 阈值被抬高 → 右半弱角点被压没。

### 替换实现

```cpp
void FeatureTracker::addAdaptiveCorners(int need_cnt)
{
    if (need_cnt <= 0 || cur_img.empty() || mask.empty())
        return;

    const int GR = std::max(1, FRONTEND_DETECT_GRID_ROWS);   // 例如 6
    const int GC = std::max(1, FRONTEND_DETECT_GRID_COLS);   // 例如 8
    const int cell_h  = std::max(1, row / GR);
    const int cell_w  = std::max(1, col / GC);
    const int per_cell = std::max(1, (need_cnt + GR * GC - 1) / (GR * GC));  // 每格配额(向上取整)

    const double q_hi = 0.01;                                  // 正常阈值
    const double q_lo = std::max(1e-4, FRONTEND_MIN_QUALITY);  // 空格降阈值(救弱纹理一侧)
    const int    md   = std::max(5, MIN_DIST);

    for (int gr = 0; gr < GR && (int)n_pts.size() < need_cnt; ++gr)
    for (int gc = 0; gc < GC && (int)n_pts.size() < need_cnt; ++gc)
    {
        const int x = gc * cell_w, y = gr * cell_h;
        const int w = (gc == GC - 1) ? (col - x) : cell_w;
        const int h = (gr == GR - 1) ? (row - y) : cell_h;
        if (w <= 1 || h <= 1) continue;
        const cv::Rect roi(x, y, w, h);

        auto detectCell = [&](double q) -> int {
            std::vector<cv::Point2f> tmp;
            // 注意:在 ROI 子图上检测,坐标是局部的,要加回 (x,y)
            cv::goodFeaturesToTrack(cur_img(roi), tmp, per_cell, q, md, mask(roi));
            int added = 0;
            for (auto &p : tmp) {
                cv::Point2f gp(p.x + x, p.y + y);
                if (!inBorder(gp) || mask.at<uchar>(gp) == 0) continue;
                n_pts.push_back(gp);
                cv::circle(mask, gp, md, 0, -1);
                if (++added >= per_cell) break;
                if ((int)n_pts.size() >= need_cnt) break;
            }
            return added;
        };

        int got = detectCell(q_hi);
        if (got == 0)            // 这格高阈值一个都检不出 → 降阈值再试(关键:把右半弱纹理点捞回来)
            detectCell(q_lo);
    }
}
```

要点：
- 逐格各拿 `per_cell` 个，强纹理格不再"赢者通吃"，点被强制铺开。
- 空格用 `q_lo` 再检一次——若右半**有弱纹理**，这步能把它救回来；若右半**本就空白/天空**，自然还是空（无害）。
- `goodFeaturesToTrack` 在 `cur_img(roi)` 上检测，结果是局部坐标，务必 `+ (x,y)` 回全图。

### 新增参数（parameters.h/.cpp + yaml）

```yaml
frontend_detect_grid_rows: 6
frontend_detect_grid_cols: 8
# frontend_min_quality 你已有,复用作空格降阈值
```

### 验证
看 `[FT] empty_cells` 日志：中位空格应从 22/48 明显下降；`frac points on LEFT half` 应趋近 0.5。
若降不下来 → 右半确实无纹理(朝向/曝光),A 已尽力，转去查曝光/安装。

---

## B. 好特征(可观测性)筛选（后端，提精度 + 降延迟）

**文件**：`estimator/estimator.cpp` + `estimator.h`
**操作**：新增 `selectGoodFeatures()`，在 `optimization()` 的视觉残差循环里按入选与否决定是否加因子。

### 原理
不是按角点强度选点，而是按**对位姿信息矩阵的贡献**选：每个已三角化特征给一个世界系视线方向 `b`，
其对平移信息的贡献 ∝ `b·bᵀ`。最大化 `logDet(Σ wⱼ bⱼbⱼᵀ)` 会**奖励视线方向多样的特征**——
几何上等价于"把点铺到不同观测方向"，正好对治"全挤一侧"的退化。NP-hard，但有子模性，贪心近最优。

### 实现（行列式引理 + Sherman-Morrison，3×3 运算，极快）

`estimator.h`：
```cpp
#include <unordered_set>
std::unordered_set<int> selectGoodFeatures(int budget);
```

`estimator.cpp`：
```cpp
std::unordered_set<int> Estimator::selectGoodFeatures(int budget)
{
    struct Cand { int id; Eigen::Vector3d b; double w; };
    std::vector<Cand> cands;
    for (auto &it : f_manager.feature)
    {
        if ((int)it.feature_per_frame.size() < 4 || it.estimated_depth <= 0) continue;
        int li = it.start_frame + (int)it.feature_per_frame.size() - 1;       // 最新观测帧
        const Eigen::Vector3d &pc = it.feature_per_frame.back().point;        // 归一化相机系视线
        Eigen::Vector3d b = (Rs[li] * (ric[0] * pc)).normalized();            // 世界系视线方向
        double q = it.feature_per_frame.back().quality;
        double w = std::max(0.05, q) * std::min(1.0, it.feature_per_frame.size() / 8.0); // 质量×轨迹长
        cands.push_back({it.feature_id, b, w});
    }

    std::unordered_set<int> sel;
    if ((int)cands.size() <= budget) {                 // 不够预算就全留
        for (auto &c : cands) sel.insert(c.id);
        return sel;
    }

    // Max-logDet 贪心：每步选 argmax w·(bᵀ A⁻¹ b)，再用 Sherman-Morrison 更新 A⁻¹
    Eigen::Matrix3d Ainv = (1.0 / 1e-3) * Eigen::Matrix3d::Identity();        // A = 1e-3·I 正则
    std::vector<char> taken(cands.size(), 0);
    for (int k = 0; k < budget; ++k)
    {
        int best = -1; double best_gain = -1.0;
        for (size_t i = 0; i < cands.size(); ++i)
        {
            if (taken[i]) continue;
            double g = cands[i].w * (cands[i].b.transpose() * Ainv * cands[i].b);
            if (g > best_gain) { best_gain = g; best = (int)i; }
        }
        if (best < 0) break;
        taken[best] = 1;
        sel.insert(cands[best].id);
        const Eigen::Vector3d &b = cands[best].b; double w = cands[best].w;
        Eigen::Vector3d Ab = Ainv * b;
        Ainv -= (w * Ab * Ab.transpose()) / (1.0 + w * b.dot(Ab));           // Sherman-Morrison
    }
    return sel;
}
```

### 接入 optimization() 的视觉循环

```cpp
// —— 循环前：算一次入选集合（仅当特征数超预算才筛）——
std::unordered_set<int> good;
const bool use_gf = GF_ENABLE && f_manager.getFeatureCount() > GF_BUDGET;
if (use_gf) good = selectGoodFeatures(GF_BUDGET);

int feature_index = -1;
for (auto &it_per_id : f_manager.feature)
{
    it_per_id.used_num = it_per_id.feature_per_frame.size();
    if (it_per_id.used_num < 4) continue;
    ++feature_index;                                  // ★ 必须始终自增，保持 para_Feature 对齐

    if (use_gf && !good.count(it_per_id.feature_id))
        continue;                                     // 未入选：本次不加视觉残差（feature_index 已自增）

    // …… 原有加 ProjectionXXXFactor 的逻辑保持不变 ……
}
```

### 关键正确性说明（别踩坑）
- **`feature_index` 必须对所有 `used_num>=4` 的特征自增**，无论是否入选——它和
  `vector2double/double2vector` 里遍历 `getFeatureCount()` 的 `para_Feature[i]` 一一对应。
  只跳过"加残差"，不跳过自增，对齐才不乱。
- 未入选特征本次没有视觉残差，其 `para_Feature` 深度本轮不被优化（保持原值，无害）；
  下一帧重新筛选，集合会变。这与 Good-Feature Matching 的"位姿跟踪只用好特征"一致。
- **预算别太激进**：先 `GF_BUDGET≈150`（你现在 ~260），确认 ATE/轨迹不退化再往下压。
  目的是"去冗余 + 改条件数"，不是"砍到最少"。

### 新增参数

```yaml
gf_enable: 1
gf_budget: 150        # 后端每帧最多用多少特征做视觉残差;<getFeatureCount 才启用
```

---

## 落地顺序与验证

1. **先上 A**（网格配额检测）。看 `empty_cells` 中位数下降、左半占比趋近 0.5。
2. 看 `track_image`/原图确认右半 scene vs 曝光（A 救不动的部分）。
3. A 稳定、点铺开后**再上 B**。`gf_budget` 从 150 起，跑同一个包对比 ATE：
   - 不退化甚至更好 + 后端耗时下降 → 成功，可适当再降 budget；
   - 退化 → 调大 budget 或关掉 B（A 才是治分布偏的主力，B 是锦上添花）。
4. A、B 互不依赖，可独立开关（`frontend_detect_grid_*` / `gf_enable`），方便 A/B 测试。

---

### 参考
- Zhang & Vela, *Good Features to Track for Visual SLAM*, CVPR 2015（可观测性评分选点）
- Zhao & Vela, *Good Feature Matching: Toward Accurate, Robust VO/VSLAM with Low Latency*, T-RO（Max-logDet，本文 B 的来源）
- Carlone & Karaman, *Attention and Anticipation in Fast Visual-Inertial Navigation*, ICRA 2017（信息增益选点）
- ORB-SLAM2/3 — 网格化 FAST 提取 + 每格自适应阈值（本文 A 的参照）
