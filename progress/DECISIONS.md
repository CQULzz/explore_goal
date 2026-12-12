# XYθ 未知环境自主探索｜关键设计决策与取舍（DECISIONS）

## D1. 双仓协作与实车分支保护
- **背景**：主源码仓 `CQULzz/HT_Explo`（本地 `8dNav`）位于实车分支 `real/scout-helios32 @ b97d0fa`，且本地检出启用了 `partialclonefilter=blob:none` 与 `sparse-checkout`。
- **决策**：
  1. 原 `8dNav` 实车分支保持完全只读不改；源码开发固定在独立工作树 `codex/xytheta-exploration` 分支进行。
  2. 所有任务规划、运行记录、决策日志及增量源码镜像（`code_overlay/`）统一推送至多 Agent 协作仓 `https://github.com/CQULzz/explore_goal`，供不同 Agent 跨会话接力。
  3. 严禁修改 `tare_original.cpp` 中 6 个上游恢复函数的函数体，严禁篡改 `scripts/check_tare_waypoint_contract.py` 的断言来掩盖部分克隆未检出 `docs/` 的事实。

## D2. 跨平台编译策略：Windows 先跑纯 C++17 核心与离线测试（2026-12-12 用户已确认）
- **背景**：当前 Windows 主机无本地 ROS 2 / PCL / GridMap 二进制环境，但 `ht_cost_core.h`、`execution_policy.h`、`xytheta_planner.h`、`directed_graph.h`、`heading_reserve.h` 已是零 ROS 依赖的纯标准库 C++17。
- **决策**：用户明确确认**先在 Windows 上完成脱离 ROS 的纯 C++17 核心模块（M3 / M4 / M5）开发与离线单元测试**，同时提供保持 CMake 兼容的 ROS 2 集成胶水层，后续再到 Linux / ROS 2 环境联编验收。

## D3. `G` 与 `N` 的统一收益口径：复用 TARE 原生未覆盖表面点+前沿点集合（2026-12-12 用户已确认）
- **背景**：评分公式 `(G + λ · r · N) / (t_go + t_return + t_obs)` 要求直接收益 `G` 与潜在解锁收益 `N` 量纲严格一致。
- **决策**：用户确认先采用**方案 A**——在 TARE 集成中统一复用 `PlanningEnv` / `ViewPointManager` 的未覆盖表面点与前沿点索引集合（天然支持多视点求并集去重，与 TARE 原生覆盖语义一致）；离线独立栅格测试中也强制 `G` 与 `N` 采用同一分辨率栅格计数。

## D4. 拦截 TARE `tare_waypoint` 下游三处覆盖隐患
- **发现的源码隐患**：在 `tare_waypoint` 模式下，`SolveLocalCoverageProblem()` 之后：
  1. `ConcatenateTarePath()` 在 `global_path < 3 m` 且 `local_path < 5 m` 时会直接清空路径（会吞掉 `1.5～4 m` 的近距离侧方补观测点 `B`）；
  2. `GetTareLookAheadPoint()` + `PublishWaypoint()` 会将近处航点向外强行延伸 `3～8 m`；
  3. `RouteTareWaypoint()` 开头即调用 `ClearHTPath()` 并改向原生分支做 `PlanHTReturn()`。
- **决策**：在 T6 集成时，当 `ht_xytheta_exploration_enabled == true`（默认 `false`）且处于探索阶段时，同步为上述三处增加旁路保护，确保 M5 所选目标不被下游截空或覆盖，并在下发前对短段与退路做最新地图复核。

## D5. `51×51` 感受野 `ht_valid` 与 `0.6 m` 物理足迹联动恢复（仅限 M4 反事实副本）
- **发现的源码隐患**：`ht_support.py` 中 `ht_valid` 要求 `51×51` 邻域至少 90% 已观测，弯道缺测区 `K` 会令其外围约 `1.0 m` 已观测地面同样 `ht_valid = 0`。
- **决策**：T3 在只读副本中假设 `K` 可通时，同步重算仅因 `K` 缺测导致低于 90% 支撑阈值的邻域 `ht_valid`，但 100% 保留所有已知障碍、已观测栅格八方向分数及真实 `uncertain` 拒绝；正式路网与执行门禁绝不使用任何假设数据。

## D6. 往返检查诚实性与退路锚点安全准则（2026-12-12 用户已确认）
- **决策**：
  1. 静态地形且 `configuration` 语义下，原路倒车与前进查同一串车身朝向通道，若可逆场景下退路检查筛除候选数为 `0`，必须如实记录并报告 `0`，严禁为制造实验优势禁用倒车、硬造单向边或改动 `0.5` 概率阈值；
  2. 退路必须从去程**实际到达位姿**出发，并校验回到 `P` 时的车头朝向能与旧路兼容衔接（拒绝仅位置靠近但朝向无法转回兼容态的目标）；
  3. **用户已确认**：安全退路锚点 `P` 只认雷达实测验证过的 `Support::KNOWN` 地面，绝不把仅靠开机 60 秒 `StartupPrior` 默认放行、尚未实测的区域固化为永久安全锚点。

## D7. 到达补观测点 `B` 后的顺路推进策略（2026-12-12 用户已确认）
- **决策**：回程耗时 `t_return` 参与 M5 选点打分公式分母比较（确保有安全退路且计入往返风险成本），但在实际执行中，当车到达 `B` 看清弯道 `K` 可通行后，若 `B` 自身已是全实测 `KNOWN` 安全点且从 `B` 当前位姿就能直接规划出安全往返新目标 `Q` 的路线，**直接将 `B` 升级为新安全锚点 `P'` 顺路前往 `Q`**，不机械倒车退回旧 `P`。

## D8. 后续仿真环境选型方向（见 `research/SIMULATION_BENCHMARKS.md`）
- **决策**：后续获批进入闭环仿真阶段时，不重复折腾移植 ROS 1 老工程，统一复用 `8dNav` 现成 ROS 2 + Gazebo 下视雷达仿真底座，采用 **“CMU `forest/campus` + 提取 `LRAE` (RA-L 2024) / `Uneven_Planner` (`hill`/`volcano`) 公开论文三维起伏地形 `.dae` 网格 + 参数化生成的三组成对山沟弯道与标准斜坡网格”** 的组合方案。

## D9. T1 只读诊断与足迹验收（2026-12-12）

- 在独立工作树上按 `HtCostMap::receive` 的圆盘核构建物理缺测和障碍掩码。窗口外缺测填 1，障碍填 0。缺层、掩码不完整或地图失效时返回故障，禁止用中心格替代车体足迹。
- 保留原始 `Support` 和执行许可两个结果。混合轨迹一旦含已知阻断，之前提取的缺测格仅供诊断。点分数模式按足迹内实际低分格记录阻断分数。
- 纯 C++17 回归使用固定种子和独立逐格参考实现。另用 OpenCV 实测 54 个掩码，详见 [T1 回执](runs/20261212_200607_T1_m3_diagnostics/SUMMARY.md)。正式 `motionSupport`、旧测试及契约脚本保持原样。
