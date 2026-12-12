# XYθ 未知环境自主探索｜实时总进度（STATUS）

- **协作总仓**：`https://github.com/CQULzz/explore_goal`（分支 `main`）
- **主源码基线仓**：`https://github.com/CQULzz/HT_Explo`（保护分支 `real/scout-helios32`，基线提交 `b97d0fad5d15c0c7c37cec0499312f74afe6dd1d`）
- **独立开发分支**：`codex/xytheta-exploration`。运行 `python scripts/bootstrap.py` 获取当前机器的工作树路径。源码增量保存在本仓 `code_overlay/`。
- **当前授权范围**：仅限本地开发、编译、静态检查、单元测试、离线地图与既有离线数据分析，以及向 `CQULzz/explore_goal` 同步协作进度与代码增量；**严禁启动仿真器、实车或硬件**。
- **当前进度指针**：T0、T1、T2 已完成离线验收，下一步执行 **T3（M4a 缺测区聚类与反事实解锁收益）**。

---

## 一、模块完成清单

- [x] **T0**：现场基线核查、独立工作树建立、6 项源码盲区补齐、模块化任务书制定、M3 两个纯 C++17 核心头文件初稿预置（运行记录：`progress/runs/20261212_T0_baseline_audit/`）
- [x] **T1** 纯 C++17 底座与 M3a 只读缺测诊断。原版基线 15,241 项、诊断 8,301 项通过，4,096 组运动对照和 OpenCV 逐格核对均为零差异。[验收回执](runs/20261212_200607_T1_m3_diagnostics/SUMMARY.md)
- [x] **T2** M3b 稀疏路网、退路朝向与动态复核。96 项通过。A、B 可往返，Q 提取 30 格物理缺测，C 判已知障碍。静态可逆图额外筛除 0 个候选，朝向不兼容反例筛除 1 个。[验收回执](runs/20261212_201935_T2_m3_verified/SUMMARY.md) · [弯道图](runs/20261212_201935_T2_m3_verified/m3_gully_sparse_graph.png)
- [ ] **T3**：M4a 缺测区 `K` 聚类与只读副本反事实解锁收益 `N` 评估（含单朝向受阻归零测试与八方向最大值消融开关）
- [ ] **T4**：M4b 可往返区内补观测点 `B` 采样、三维遮挡可见率 `r` 与防重复补扫抑制
- [ ] **T5**：M5 统一评价函数、目标防抖承诺、四组策略模式与两大硬性算例端到端测试
- [ ] **T6**：TARE 真实调用链默认关闭开关集成与下游防覆盖保护
- [ ] **T7**：九大场景多帧序列 + 实测快照离线四组对照与消融分析报告
- [ ] **T8**：总交付状态终审与待授权闭环仿真实验配置包（不启动仿真）

---

## 二、用户已确认决策与待最终确认项

### 已拍板确认（写入 `DECISIONS.md`，后续 Agent 直接执行）
1. **编译分工（已确认）**：先在 Windows 上编写并跑通脱离 ROS 的纯 C++17 核心与离线测试，后续再同步到 Linux / ROS 2 环境联编。
2. **`G` 与 `N` 收益口径（已确认）**：采用方案 A——集成时统一复用 TARE 原生未覆盖表面点 + 前沿点集合（天然支持多视点求并集去重，量纲一致）。
3. **退路安全锚点认定（已确认）**：退路安全锚点 `P` 只认雷达实测验证过的 `Support::KNOWN` 好路，不把开机前 60 秒 `StartupPrior` 默认放行的未实测区域当永久退路落脚点。
4. **到达补观测点 `B` 后的衔接（已确认）**：车到达 `B` 看清地形后，若 `B` 本身已是实测安全点且从 `B` 可直接安全前往新目标 `Q`，直接将 `B` 升级为新锚点顺路前进，不机械倒回旧 `P`。
5. **仿真基准选型调研（已归档）**：已整理公开论文起伏地形仿真环境清单至 [`research/SIMULATION_BENCHMARKS.md`](../research/SIMULATION_BENCHMARKS.md)（复用 `8dNav` 现有 ROS 2 Gazebo 底座 + 导入 `LRAE` / `Uneven_Planner` 公开起伏地形 `.dae` 网格 + 参数化成对山沟弯道地形；离线阶段 T7 先用程序生成的 9 类多帧地形序列 + 仓库既有快照验收）。

### 待顺手确认的最后 1 个小参数（不阻塞 T3～T4 开发）
- **选点打分公式分母里的 `观测时间 t_obs`**：公式 `(G + λ·r·N) / (去程时间 + 预计回程时间 + 观测时间)` 中，分母里的 `观测时间` 默认作为可配置参数（初值 `1.5 s`，单元测试也可按算例设为 `0 s` 以匹配 `10 s` 整算例），普通点 `A` 与补观测点 `B` 按任务书同一公式计算（或支持分别为直通点/需停驻刷新点配置 `t_obs`）。

---

## 三、下一位 Agent 接手执行指令（T3）

新电脑先克隆本仓。已有本仓时改用 `git pull --rebase origin main`。阅读 [协作协议](../AGENTS.md)、[决策](DECISIONS.md) 和[任务书](../tasks/TASK_BREAKDOWN.md) 后，在协作仓根目录初始化。

```bash
git clone --branch main https://github.com/CQULzz/explore_goal.git
cd explore_goal
python scripts/bootstrap.py
```

脚本会准备固定基线和编译器、同步增量、检查 6 个 TARE 函数并复跑离线套件。按输出的 `Worktree` 路径开发，当前首个未完成项为 T3。已有代码正在修改时用 `--verify`，完成 T3 时用 `--finish T3` 复测并导出。缺少 T3 单测时不会导出。详见[新机验收记录](runs/20261212_205050_T0_handoff/SUMMARY.md)。

可选的 OpenCV 足迹复算与路网图使用 NumPy、opencv-python-headless 和 Matplotlib。

```bash
python scripts/check_m3_footprints.py build/handoff/m3_footprints.json
python scripts/plot_m3_gully_case.py --input-json build/handoff/m3_gully_case.json --output-png build/handoff/m3_gully_sparse_graph.png
```

下一步按 [T3 任务书](../tasks/TASK_BREAKDOWN.md) 和决策 D3、D5，在独立工作树实现并验证 `xytheta_active_observation.h` 与 `tests/xytheta_m4_unlock_test.cpp`。只在副本中按单个 K 估计收益，验证单朝向阻断、替代路线、覆盖去重、消融和正式路网无假设边。新用例会自动加入以上离线回归。完成后按 AGENTS.md 导出增量、留档并推送。

Linux / ROS 2 联编与跟踪器测试尚未通过验证。本机 Windows 缺少 ROS 2 头文件，[此前误选跟踪器的编译失败已留档](runs/20261212_201719_T2_m3_graph/SUMMARY.md)。未启动仿真、实车或硬件。
