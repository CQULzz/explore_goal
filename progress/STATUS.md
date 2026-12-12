# XYθ 未知环境自主探索｜实时总进度（STATUS）

- **协作总仓**：`https://github.com/CQULzz/explore_goal`（分支 `main`）
- **主源码基线仓**：`https://github.com/CQULzz/HT_Explo`（保护分支 `real/scout-helios32`，基线提交 `b97d0fad5d15c0c7c37cec0499312f74afe6dd1d`）
- **独立开发分支**：`codex/xytheta-exploration`。运行 `python scripts/bootstrap.py` 获取当前机器的工作树路径。源码增量保存在本仓 `code_overlay/`。
- **当前授权范围**：仅限本地开发、编译、静态检查、单元测试、离线地图与既有离线数据分析，以及向 `CQULzz/explore_goal` 同步协作进度与代码增量；**严禁启动仿真器、实车或硬件**。
- **当前进度指针**：T0、T1、T2、T3、T4 已完成离线验收（M3 + M4 全部完成），下一步执行 **T5（M5 统一评价函数、目标防抖保持、四组对照策略与两大硬性算例验收）**。

---

## 一、模块完成清单

- [x] **T0**：现场基线核查、独立工作树建立、6 项源码盲区补齐、模块化任务书制定、M3 两个纯 C++17 核心头文件初稿预置（运行记录：`progress/runs/20261212_T0_baseline_audit/`）
- [x] **T1** 纯 C++17 底座与 M3a 只读缺测诊断。原版基线 15,241 项、诊断 8,301 项通过，4,096 组运动对照和 OpenCV 逐格核对均为零差异。[验收回执](runs/20261212_200607_T1_m3_diagnostics/SUMMARY.md)
- [x] **T2** M3b 稀疏路网、退路朝向与动态复核。96 项通过。A、B 可往返，Q 提取 30 格物理缺测，C 判已知障碍。静态可逆图额外筛除 0 个候选，朝向不兼容反例筛除 1 个。[验收回执](runs/20261212_201935_T2_m3_verified/SUMMARY.md) · [弯道图](runs/20261212_201935_T2_m3_verified/m3_gully_sparse_graph.png)
- [x] **T3** M4a 缺测区 `K` 聚类与只读副本反事实解锁收益 `N`。64 项通过（4.67 s，零警告）。山沟去重并集 `N = 166`（扣 `B` 直视得 `160`）；弯道入口单朝向 NE 阻断时 `N = 0`，八方向最大值消融 `N = 166`，外侧替代转向区 `N = 166`；0.04 m 51×51 感受野恢复 `W=0 -> N=0` / `W=25 -> N=80` 且保留 `uncertain` 禁区；正式路网零假设边残留。[验收回执](runs/20261212_212103_T3_offline/SUMMARY.md)
- [x] **T4** M4b 可往返区内补观测点 `B` 采样、三维遮挡可见率 `r` 与防重复补扫抑制。82 项通过（3.71 s，零警告）。土丘遮挡正面 `r = 0`、侧方 `r = 1.0`；Tier-1 复用并扣直视重叠（`net_N = 160`），Tier-2 无预置点自动采出 3 个通过 M3 往返校验的侧方安全点；平地 vs 极端断坎 36 个未测格零真值泄漏完全一致；持续遮挡无新证据自动抑制重复补扫（`SUPPRESSED_REPEAT_NO_NEW_EVIDENCE`）。[验收回执](runs/20261212_214826_T4_offline/SUMMARY.md)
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

## 三、下一位 Agent 接手执行指令（T5）

新电脑先克隆本仓。已有本仓时改用 `git pull --rebase origin main`。阅读 [协作协议](../AGENTS.md)、[决策](DECISIONS.md) 和[任务书](../tasks/TASK_BREAKDOWN.md) 后，在协作仓根目录初始化。

```bash
git clone --branch main https://github.com/CQULzz/explore_goal.git
cd explore_goal
python scripts/bootstrap.py
```

脚本会准备固定基线和编译器、同步 7 个增量文件、检查 6 个 TARE 函数并复跑 5 套离线套件。按输出的 `Worktree` 路径开发，当前首个未完成项为 **T5**。已有代码正在修改时用 `--verify`，完成 T5 时用 `--finish T5` 复测并导出。缺少 `xytheta_m5_decision_test` 时不会导出。

下一步按 [T5 任务书](../tasks/TASK_BREAKDOWN.md) 和决策 D3、D6、D7，在独立工作树实现 `src/tare_planner/include/ht_cost/xytheta_next_station.h` 并编写 `tests/xytheta_m5_decision_test.cpp`：
1. 对 M3 已验证可往返的普通点 `A` 与 M4 生成的补观测点 `B` 采用统一评价公式 `(G + λ * r * N) / (t_go + t_return + t_obs)`（`λ` 可配置默认 `0.5`、`t_obs` 可配置；拒绝 `NaN`/`Inf`、越界 `r` 及非正分母；无合法候选时不输出路径并给出原因）；
2. 实现目标保持防抖（Hysteresis）、完整分项得分与拒止原因表，并内置四组策略模式（`BASELINE_OUTBOUND_ONLY` / `ROUND_TRIP_ONLY` / `AREA_SUPPLEMENT` / `DIRECTIONAL_XYTHETA`）；
3. 通过两类硬性测试：① 总用时 10 s 算例（`A=6.0` vs `B=7.6` 选 `B`，令 `N=0` 得 `2.0` 改选 `A`）；② 固定地图不写死 `N` 或目标 ID，由 M3→M4→M5 在弯道入口单朝向改 `< 0.5` 时自动从 `B` 切换至 `A`，存在替代路径时保留可达目标。
完成后用 `python scripts/bootstrap.py --finish T5` 留档、更新进度并推送。

Linux / ROS 2 联编与跟踪器测试尚未通过验证。本机 Windows 缺少 ROS 2 头文件，[此前误选跟踪器的编译失败已留档](runs/20261212_201719_T2_m3_graph/SUMMARY.md)。未启动仿真、实车或硬件。
