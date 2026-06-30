这是个大活,我先把整份源码的结构、依赖、各模块行数和你加的改动都过一遍,再结合论文给落地建议。先做代码盘点。结构盘点清楚了,再补一个"成熟工程代码长什么样"的参照,然后一起给建议。把整份源码过完了。先给结论的一句话:**你这几轮反复踩坑(初始化失败→飘→闪→重启),根子不全是算法,而是架构——你把一整套"鲁棒性子系统"(blind/degraded/thrust/IDR/健康监测)直接焊进了本就臃肿的 Estimator 上帝类里,改一处必然牵动全局,所以总顾此失彼。** 下面分四块。

## A. 架构盘点

```
模块                          行数      你的改动情况
────────────────────────────────────────────────────────
estimator.cpp                2071  ← God class,血压来源
feature_tracker.cpp           907  ← 从原版 ~545 膨胀 +66%(adaptive/gradient/quality)
feature_manager.cpp           562
visualization.cpp             457
marginalization_factor.cpp    399
parameters.cpp                355  ← 90 个新参数(FRONTEND_/BLIND_/THRUST)全是松散全局
factor/blind_inertial_factor  200  ← 新增
```

量化耦合度:blind/visual/thrust 相关代码在 estimator.cpp 里出现 **122 行、散落 56+ 处**,横切进了 `processImage / optimization / failureDetection / clearState / slideWindow / updateVisualHealth / enterBlind / addBlindFactors / clampBlindBiases` 等十几个函数。这就是"横切关注点(cross-cutting concern)没有内聚"的典型反模式。

## B. C++ 结构问题(合不合理:不合理,但可救)

1. **God class**:`Estimator` 同时干前端编排、IMU 积分、初始化、滑窗优化、边缘化、blind 状态机、thrust、可视化触发、latest 传播——单类 2071 行。难测、难维护,任何改动副作用面巨大(你的 reboot 循环、全局降权污染都属此)。
2. **鲁棒性子系统横切散落**:没有内聚成一个有清晰接口的模块,导致"视差闸门 / failureDetection / IDR"这些改动总是改不全、相互打架。
3. **全局可变 static**:`ProjectionFactor::sqrt_info` 运行时被 mutate 来做降权——非线程安全、易错(之前"全局降权 vs 逐特征"那个坑直接来源于此)。
4. **隐式状态机**:`blind_active / blind_anchor_valid / visual_state / failure_occur / openExEstimation / initFirstPoseFlag` 一堆 bool/enum 标志,状态转移散落各处、没有单一真相源——reboot 循环本质就是隐式状态转移失控。
5. **参数爆炸**:90 个新参数全是松散全局变量,无分组、无默认校验、无文档,调参时根本不知道哪些在生效(你高速漂移那次,`blind_visual_weight_degraded` 被默默设成 0.7 就是例子)。
6. **失败处理硬编码**:`failureDetection` 里一堆注释掉的 `//return true` + 活着的 `return true`,无 grace period、无策略化——而且**这份代码里它仍然是开着的**(没有 `return false;`),就是你现在 RViz 抽搐/重启的直接原因。

## C. 对照成熟工程:OpenVINS 是最该参照的标杆

它正好是你这种快速运动场景的标杆——OpenVINS 在 IROS 2019 FPV 无人机竞速 VIO 竞赛中获得第一。它的工程做法恰恰对治你上面每一条:

- 基于"类型(type-based)"的状态索引系统,把协方差管理抽象掉,自动管理状态及其协方差,减少实现时间、降低因显式操作状态/协方差而出错的概率——对治你的 God class 和 static 乱改。
- v2.5 引入了新的 YAML 配置系统、内部日志系统以降低冗余输出、基于视差的鲁棒静态初始化、动态特征数量支持——对治你的参数爆炸和初始化脆弱。
- 总评:OpenVINS 以清晰文档、模块化设计、强基准测试著称,特别关注一致性与可观测性,而糟糕的估计器设计会产生过自信且不稳定的结果。

不用迁移到 OpenVINS,但它的**模块边界**值得照搬。

## D. 工程化落地建议(渐进式重构,每步独立可验证)

按"风险低→收益结构性"排序:

**0. 先止血(今天就做)**:`failureDetection()` 第一行加 `return false;`(或只在数值非有限时返回 true + 进入 NON_LINEAR 后 10–20 帧 grace period)。RViz 抽搐应立刻消失。这是当前最高优先级。

**1. 抽出 `VisualHealthMonitor`**:把散落的 `updateVisualHealth / shouldSkipVisualFrame / enterBlind / exitBlind` 收进一个独立类,输入=前端质量+后端轨迹统计,输出=一个连续健康分 + 状态枚举。判据从"数特征"升级为可观测性/视差——参照 Zhang-Kaess-Singh 2016 的退化因子(信息矩阵最小特征值/条件数)。接口:`HealthState eval(FrontendQuality, BackendStats)`。

**2. 抽出 `RobustWeighting` 策略**:逐特征协方差,彻底干掉 static mutate,改成 per-residual `ScaledLoss`(我们之前给过)。

**3. 配置结构化**:90 个全局参数收进 `struct FrontendParams / BlindParams / ThrustParams`,YAML 加载、带默认值与范围校验,一处打印当前生效值。

**4. 显式 FSM**:把 `INITIAL/NONLINEAR × HEALTHY/DEGRADED/BLIND` 写成一个状态机类,转移集中、可日志、可单测。reboot/blind 进出都走它,杜绝隐式标志打架。

**5. 架构级 `ResilienceManager`(HeRO 式)**:blind→IDR 切换**不要塞进 Estimator**,做成包在外面的一层——主估计器保持"干净的 VINS",韧性层负责健康监测 + 输出源切换 + 接缝融合。HeRO 并行运行多个里程计估计器,由韧性逻辑监督,且与具体里程计类型无关、易于接入现成方案。你的 VINS 当其中一路即可。

目标模块图:

```
        FrontendQuality ─┐
                         ▼
  Camera/IMU ─▶ VINS Estimator(纯净) ─┐
                         ▲            ▼
        BackendStats ────┘   ResilienceManager
                              ├ VisualHealthMonitor (可观测性判据)
                              ├ RobustWeighting     (逐特征协方差)
                              ├ FSM                 (显式状态机)
                              └ OutputArbiter+IDR   (源切换+接缝融合)
                                        ▼
                                  单一 odom/path/TF 输出
```

## E. 论文/工程参考清单

| 用途                                            | 参考                                                         |
| ----------------------------------------------- | ------------------------------------------------------------ |
| 工程结构标杆(模块化/配置/日志/FPV竞速冠军)      | OpenVINS (Geneva et al., ICRA 2020;github.com/rpng/open_vins) |
| 韧性架构(冗余里程计+仲裁)                       | HeRO (arXiv:2008.09679);NeBula/CoSTAR (arXiv:2504.13461)     |
| 退化的严格定义+判据                             | Zhang, Kaess, Singh, *On Degeneracy...*, ICRA 2016           |
| 逐特征/可靠性自适应加权                         | OTPL-VIO (arXiv:2603.09653);Yoon et al. (arXiv:2311.03722)   |
| 你这条路线的正确实现(IMU预测+多相机+自适应特征) | *Enhancing VIO Robustness...*(ResearchGate 392207717)        |
| 视觉失效时的惯性桥接                            | TLIO;RNIN-VIO;AI-IMU dead-reckoning                          |

------

**一句话总结**:算法层你已经摸到正确方向(逐特征降权、视差闸门、IDR 桥接),但它们被困在一个 God class 里,所以总改不干净。最值钱的一步不是再加算法,而是**把鲁棒性子系统从 Estimator 里剥出来,做成一个有清晰接口的韧性层**——这之后,健康判据、降权、状态机、源切换各自独立,你才能一个一个调试到稳,而不是按下葫芦浮起瓢。

要不要我先把**第 0、1 步**做成可落地的: [A. 架构盘点.md](A. 架构盘点.md) 一份 `failureDetection` 策略化补丁 + 一个 `VisualHealthMonitor` 的类骨架(头文件接口 + 从现有散落代码迁移的对照表)?这两步风险最低、最能立刻让系统稳下来并解耦。