# XYθ 未知环境自主探索｜实时总进度（STATUS）

- **协作总仓**：`https://github.com/CQULzz/explore_goal`（分支 `main`）
- **主源码基线仓**：`https://github.com/CQULzz/HT_Explo`（保护分支 `real/scout-helios32`，基线提交 `b97d0fad5d15c0c7c37cec0499312f74afe6dd1d`）
- **独立开发分支**：`codex/xytheta-exploration`。运行 `python scripts/bootstrap.py` 获取当前机器的工作树路径。源码增量保存在本仓 `code_overlay/`。
- **当前授权范围**：仅限本地开发、编译、静态检查、单元测试、离线地图与既有离线数据分析，以及向 `CQULzz/explore_goal` 同步协作进度与代码增量；**严禁启动仿真器、实车或硬件**。
- **T0～T8 已完成离线交付。** [总交付报告](DELIVERY_REPORT.md)列出已验证、尚未验证、未完成和待授权项目。S1～S11 已逐项通过离线验收，见下列回执。闭环仿真尚未授权。

---

## 一、模块完成清单

- [x] **T0**：现场基线核查、独立工作树建立、6 项源码盲区补齐、模块化任务书制定、M3 两个纯 C++17 核心头文件初稿预置（运行记录：`progress/runs/20261212_T0_baseline_audit/`）
- [x] **T1** 纯 C++17 底座与 M3a 只读缺测诊断。原版基线 15,241 项、诊断 8,301 项通过，4,096 组运动对照和 OpenCV 逐格核对均为零差异。[验收回执](runs/20261212_200607_T1_m3_diagnostics/SUMMARY.md)
- [x] **T2** M3b 稀疏路网、退路朝向与动态复核。96 项通过。A、B 可往返，Q 提取 30 格物理缺测，C 判已知障碍。静态可逆图额外筛除 0 个候选，朝向不兼容反例筛除 1 个。[验收回执](runs/20261212_201935_T2_m3_verified/SUMMARY.md) · [弯道图](runs/20261212_201935_T2_m3_verified/m3_gully_sparse_graph.png)
- [x] **T3** M4a 缺测区 `K` 聚类与只读副本反事实解锁收益 `N`。64 项通过（4.67 s，零警告）。山沟去重并集 `N = 166`（扣 `B` 直视得 `160`）；弯道入口单朝向 NE 阻断时 `N = 0`，八方向最大值消融 `N = 166`，外侧替代转向区 `N = 166`；0.04 m 51×51 感受野恢复 `W=0 -> N=0` / `W=25 -> N=80` 且保留 `uncertain` 禁区；正式路网零假设边残留。[验收回执](runs/20261212_212103_T3_offline/SUMMARY.md)
- [x] **T4** M4b 可往返区内补观测点 `B` 采样、三维遮挡可见率 `r` 与防重复补扫抑制。93 项通过（零警告）。土丘遮挡正面 `r = 0`、侧方 `r = 1.0`；Tier-1 复用并扣直视重叠（`net_N = 160`，点集 `G` 优先一致），Tier-2 无预置点自动采出 3 个通过 M3 往返校验的侧方安全点（支持多跳 `transit_waypoints` 与定向视场）；平地 vs 极端断坎 36 个未测格零真值泄漏完全一致；持续遮挡无新证据自动抑制重复补扫（`SUPPRESSED_REPEAT_NO_NEW_EVIDENCE`）。[验收回执](runs/20261212_214826_T4_offline/SUMMARY.md) · [审查修复回执](runs/20261212_222836_T5_offline/SUMMARY.md)
- [x] **T5** M5 统一评价函数、目标防抖承诺、四组策略模式与两大硬性算例端到端测试。63 项通过（零警告）。10 s 算例精确验证 `A=6.0` vs `B=7.6`（`N=0` 时 `2.0` 改选 `A`）；端到端 M3→M4→M5 在弯道入口单朝向 NE 受阻时自动由 `B(8.294)` 切换至 `A(3.277)`（消融与按面积组均具备对称 Tier-2 采样能力、双缺测坑连通分量分簇不合并、防抖匹配半径参数化一致、6 类非法输入拒止及决策 D6/D7 锚点升级全部验证）。[验收回执](runs/20261212_215754_T5_offline/SUMMARY.md) · [审查修复回执](runs/20261212_222836_T5_offline/SUMMARY.md)
- [x] **T6** TARE 真实调用链与下游保护已接入，默认关闭。6 个上游函数哈希一致，独立集成 33 项通过。Linux ROS 2 Humble 联编成功，所选 CTest 9/9 通过。构造场景中 1.6 m 补观测点保持原位，退路额外筛除 0 个。退路切断、心跳换图或无目标时拒绝下发。[验收回执](runs/20261213_003336_T6_offline/SUMMARY.md)
- [x] **T7** 九类构造序列 19 帧及历史停车快照 1 帧，四组策略和方向消融共 100 次决策全部符合预期。单朝向受阻时方向组由补扫 B 切到 A，消融仍选 B。静态可逆时退路额外筛除 0 个，朝向不兼容时筛除 1 个。困难帧超过 350 ms 参考值，尚未验证实时性。[验收记录](runs/20261212_172832_T7_offline/SUMMARY.md) · [图表和分析](runs/20261212_172832_T7_offline/analysis.md)
- [x] **T8** 交付终审与待授权实验准备。默认关闭，原生组与三种往返策略可分别配置。6/6 契约、8 套 C++17 测试（含 54 项集成检查）、100 次离线决策、12 项配置与轨迹检查、16 项交接测试通过。Humble 联编通过。当前方向组最慢 489.822 ms，未验证实时性。[回执](runs/20261213_025355_T8_offline/SUMMARY.md) · [配置和排程](runs/20261213_025355_T8_offline/t8_plan.json) · [实验指南](../research/T8_SIMULATION.md)

---

### [整改 S1～S11](../tasks/REPAIR_PLAN.md)

- [x] **S1** 地图时序。[验收回执](runs/20261213_101653_S1_offline/SUMMARY.md)
- [x] **S2** 实测退路锚点。[验收回执](runs/20261213_102214_S2_offline/SUMMARY.md)
- [x] **S3** 原地补观测。[验收回执](runs/20261213_102405_S3_offline/SUMMARY.md)
- [x] **S4** 实际姿态复核。[验收回执](runs/20261213_102557_S4_offline/SUMMARY.md)
- [x] **S5** 反事实有效性。[验收回执](runs/20261213_102739_S5_offline/SUMMARY.md)
- [x] **S6** 朝向余量。[验收回执](runs/20261213_102844_S6_offline/SUMMARY.md)
- [x] **S7** 多跳更新。[验收回执](runs/20261213_102952_S7_offline/SUMMARY.md)
- [x] **S8** 评分输入。[验收回执](runs/20261213_103253_S8_offline/SUMMARY.md)
- [x] **S9** TARE 全局与局部衔接。[验收回执](runs/20261213_103748_S9_offline/SUMMARY.md)
- [x] **S10** 实验采集验收。[验收回执](runs/20261213_104100_S10_offline/SUMMARY.md)
- [x] **S11** 回归完整性。[验收回执](runs/20261213_104305_S11_offline/SUMMARY.md)

### [弯道规划耗时优化](../tasks/OPTIMIZATION_PLAN.md)

- [x] **O1** 固定弯道计时和结果对照。[验收回执](runs/20261213_111241_O1_offline/SUMMARY.md)
- [x] **O2** 减少去程和回程的采样开销。[验收回执](runs/20261213_111629_O2_offline/SUMMARY.md)
- [x] **O3** 在单次选点内复用探测计算。[验收回执](runs/20261213_112007_O3_offline/SUMMARY.md)
- [x] **O4** 优先验证可执行往返并复用剩余预算。[验收回执](runs/20261213_112748_O4_offline/SUMMARY.md)

## 二、用户已确认决策与待最终确认项

### 已拍板确认（写入 `DECISIONS.md`，后续 Agent 直接执行）
1. **编译分工（已确认）**：先在 Windows 上编写并跑通脱离 ROS 的纯 C++17 核心与离线测试，后续再同步到 Linux / ROS 2 环境联编。
2. **`G` 与 `N` 收益口径（已确认）**：采用方案 A——集成时统一复用 TARE 原生未覆盖表面点 + 前沿点集合（天然支持多视点求并集去重，量纲一致）。
3. **退路安全锚点认定（已确认）**：退路安全锚点 `P` 只认雷达实测验证过的 `Support::KNOWN` 好路，不把开机前 60 秒 `StartupPrior` 默认放行的未实测区域当永久退路落脚点。
4. **到达补观测点 `B` 后的衔接（已确认）**：车到达 `B` 看清地形后，若 `B` 本身已是实测安全点且从 `B` 可直接安全前往新目标 `Q`，直接将 `B` 升级为新锚点顺路前进，不机械倒回旧 `P`。
5. **仿真基准选型调研（已归档）**：已整理公开论文起伏地形仿真环境清单至 [`research/SIMULATION_BENCHMARKS.md`](../research/SIMULATION_BENCHMARKS.md)（复用 `8dNav` 现有 ROS 2 Gazebo 底座 + 导入 `LRAE` / `Uneven_Planner` 公开起伏地形 `.dae` 网格 + 参数化成对山沟弯道地形；离线阶段 T7 先用程序生成的 9 类多帧地形序列 + 仓库既有快照验收）。

### 仍可调整的观测时间
- **选点打分公式分母里的 `观测时间 t_obs`**：公式 `(G + λ·r·N) / (去程时间 + 预计回程时间 + 观测时间)` 中，分母里的 `观测时间` 默认作为可配置参数（初值 `1.5 s`，单元测试也可按算例设为 `0 s` 以匹配 `10 s` 整算例），普通点 `A` 与补观测点 `B` 按任务书同一公式计算（或支持分别为直通点/需停驻刷新点配置 `t_obs`）。

---

## 三、下一次会话

在协作仓先检查 `git status -sb`，干净的 `main` 可执行 `git pull --rebase origin main`。阅读 [AGENTS.md](../AGENTS.md)、本页、[决策](DECISIONS.md)、[任务书](../tasks/TASK_BREAKDOWN.md)和[总交付报告](DELIVERY_REPORT.md)。复现离线结果可运行以下命令。

```bash
python3 scripts/bootstrap.py
```

打印 `Next task: none` 表示现有模块全部勾选。脚本按清单校验增量文件，报告位于 `build/handoff/`。已有未导出的修改时用 `python3 scripts/bootstrap.py --verify`。默认不会启动仿真或硬件。

- [整改计划](../tasks/REPAIR_PLAN.md)已完成。[规划耗时优化](../tasks/OPTIMIZATION_PLAN.md)最近通过 [O4](runs/20261213_112748_O4_offline/SUMMARY.md)。完整 T7 弯道困难帧 100 轮中位数 135.66 ms，P95 164.82 ms，最大 194.751 ms，超过 350 ms 共 0 轮。O1～O4 已完成离线验收。保持 0.35 s 周期、0.5 门槛和实际车头朝向约束。
- 用户另行明确授权仿真后，按[实验指南](../research/T8_SIMULATION.md)检查独立 Jazzy/CMU/CuPy 环境、可用容量、隔离域和授权的场景、轮次范围。T8 的 80 轮和 32 对同坡试验均为计划。CMU 运动学轨迹不能直接给出物理倒车通过率。
- T6 的 [Humble 测试回执](runs/20261213_003336_T6_offline/SUMMARY.md)含所选 9 个 CTest 目标和跳过的 4 个可选历史快照。T8 重新联编，未运行 ROS 节点或会发布运动指令的跟踪器测试。
