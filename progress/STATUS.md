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

### 待用户顺手确认的 3 个小细节（不影响 T1/T2 立即开工，已在默认配置中留好可调参数）
1. **看清地形的停留时间与看完后怎么走**（主要影响 T5/T6 参数默认值）：
   - 车开到侧面观察点 `B` 后，给雷达扫地形留的预计反应时间 `t_obs` 默认设为 `1.5 秒`（可配置）；
   - 看清弯道 `K` 能走以后，如果从 `B` 直接就能安全拐进目标 `Q`，默认允许车直接从 `B` 顺路往前开（把已实测安全的 `B` 当作新的退路锚点），不必机械地先倒车退回旧路口 `P`。
2. **退路落脚点的安全认定**（影响 T1/T2 默认门禁）：
   - `HT_Explo` 实车配置里有一个“刚开机前 60 秒默认车周围 1.5 米都是好路”的临时放行圈（`StartupPrior`）。默认规定：**退路安全锚点 `P` 只认雷达真正扫清楚的好路（`KNOWN`）**，不把还没扫过、仅靠开机默认猜成好路的地方当永久退路落脚点。
3. **离线测试录像文件**（影响 T7 数据源）：
   - 若本机没有几 GB 的实车录包（`.mcap`），T7 先用程序生成的 9 类多帧测试地形序列 + 仓库内已有的实测审计快照完成离线对比；后续若有录包路径可随时追加回放。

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
