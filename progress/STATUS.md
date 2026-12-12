# XYθ 未知环境自主探索｜实时总进度（STATUS）

- **协作总仓**：`https://github.com/CQULzz/explore_goal`（分支 `main`）
- **主源码基线仓**：`https://github.com/CQULzz/HT_Explo`（保护分支 `real/scout-helios32`，基线提交 `b97d0fad5d15c0c7c37cec0499312f74afe6dd1d`）
- **独立开发分支**：`codex/xytheta-exploration`（本机工作树位于 `work/xytheta-exploration`，增量源码镜像保存在本仓 `code_overlay/`）
- **当前授权范围**：仅限本地开发、编译、静态检查、单元测试、离线地图与既有离线数据分析，以及向 `CQULzz/explore_goal` 同步协作进度与代码增量；**严禁启动仿真器、实车或硬件**。
- **当前进度指针**：`T0` 已完成 → 下一步执行 **`T1`（纯 C++17 独立编译底座与 M3a 只读缺测足迹诊断）**

---

## 一、模块完成清单

- [x] **T0**：现场基线核查、独立工作树建立、6 项源码盲区补齐、模块化任务书制定、M3 两个纯 C++17 核心头文件初稿预置（运行记录：`progress/runs/20261212_T0_baseline_audit/`）
- [ ] **T1**：纯 C++17 独立编译底座与 M3a 只读缺测足迹诊断（`ht_core_test` 原样回归 + `ht_motion_diagnostics.h` 7 类状态单测）
- [ ] **T2**：M3b XYθ 稀疏路网、退路朝向衔接检查、短段/地图更新动态复核与弯道固定图可视化验收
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

### 待顺手确认的最后 1 个小参数（不阻塞 T1～T4 开发）
- **选点打分公式分母里的 `观测时间 t_obs`**：公式 `(G + λ·r·N) / (去程时间 + 预计回程时间 + 观测时间)` 中，分母里的 `观测时间` 默认作为可配置参数（初值 `1.5 s`，单元测试也可按算例设为 `0 s` 以匹配 `10 s` 整算例），普通点 `A` 与补观测点 `B` 按任务书同一公式计算（或支持分别为直通点/需停驻刷新点配置 `t_obs`）。

---

## 三、下一位 Agent 接手执行指令（T1）

1. 拉取本仓最新状态并把 `code_overlay/` 同步到 `HT_Explo` 的 `codex/xytheta-exploration` 独立工作树：
   ```bash
   git pull --rebase origin main
   python scripts/sync_overlay.py --to-worktree <path/to/xytheta-exploration>
   ```
2. 按 `tasks/TASK_BREAKDOWN.md` 中 **T1** 的验收清单：
   - 配置便携 C++17 编译器并原样编译通过 `src/tare_planner/tests/ht_core_test.cpp`；
   - 编写并跑通 `src/tare_planner/tests/xytheta_m3_diagnostics_test.cpp`；
   - 将日志写入 `progress/runs/<run_id>_T1_m3_diagnostics/`，运行 `python scripts/sync_overlay.py --from-worktree <path/to/xytheta-exploration>`，更新本文件并 `git push`。
