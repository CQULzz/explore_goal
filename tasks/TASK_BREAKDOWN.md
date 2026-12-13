# 基于 XYθ 地图的未知环境自主探索｜模块化开发任务书与逐项验收清单（T0～T8）

> **跨 Agent 使用方式**：每个子任务均按“单次会话额度内可稳妥完成并独立验收”的粒度切分。任何 Agent 接手时，只需按 `progress/STATUS.md` 中排在第一位的未完成任务（`T1`、`T2`……）执行，验收通过后调用 `python scripts/sync_overlay.py --from-worktree <worktree_path>` 更新 `code_overlay/`、写入 `progress/runs/` 并推送到本仓库。

---

## 一、源码审查补齐的 6 项工程盲区（必读）

基于对主源码仓 `HT_Explo`（`real/scout-helios32 @ b97d0fa`）的逐文件核对，原方案以下 6 处未显式写透的隐患已补入各模块实现要求与验收条件中：

1. **宿主机跨平台编译隔离（Windows 先跑纯 C++17 核心 + 后续 Linux ROS 2 联编，用户已确认）**
   - Windows 开发机无本地 ROS 2（`rclcpp` / `grid_map` / `PCL` / `OR-Tools`），且本地 `8dNav` 为 `partialclonefilter=blob:none` + `sparse-checkout`（未检出 `docs/`，导致直接跑 `scripts/check_tare_waypoint_contract.py` 缺参考文件，但本地 Git 对象库缓存的 `upstream_functions.json` 与 `tare_original.cpp` 全部 6 函数 SHA-256 完全一致）。
   - **设计要求**：M3 / M4 / M5 核心算法全部写成**纯标准库 C++17 头文件**（放在 `src/tare_planner/include/ht_cost/`），零 ROS 依赖，在 Windows 上直接独立编译运行确定性单测；ROS 2 集成层放在 T6，绝不改动 `tare_original.cpp` 原函数体与契约脚本断言。
2. **拦截 `tare_waypoint` 模式下 TARE 下游三处“吞路径/改目标”逻辑**
   - 实车默认 `ht_exploration_mode: tare_waypoint` 下，`SolveLocalCoverageProblem()` 之后会依次经过：
     1. `ConcatenateTarePath()`：当 `global_path < 3 m` 且 `local_path < 5 m` 时直接返回空路径，会把近处侧方补观测点 `B`（常为 `1.5～4 m`）截空；
     2. `GetTareLookAheadPoint()` + `PublishWaypoint()`：按 `kExtendWayPointDistance` 把近处目标强行向外延伸 `3～8 m`；
     3. `RouteTareWaypoint()`：开头调用 `ClearHTPath()` 清空路径，并重新向原生分支前缀调用 `PlanHTReturn()`。
   - **设计要求**：在 **T6** 中，当新策略开关 `ht_xytheta_exploration_enabled == true` 时，上述三处必须同步进入新策略旁路保护。
3. **`51×51` 神经网络感受野（`ht_valid`）与 `0.6 m` 物理足迹（`ht_observation_valid`）双层缺测联动**
   - `tools/ht_cupy_bridge/ht_support.py` 中 `ht_valid` 要求周围 `51×51` 格（`2.04 m × 2.04 m`）至少 90% 已观测且无 `uncertain` 拒绝。弯道缺测区 `K` 会令其外围约 `1.0 m` 的已观测地面同样 `ht_valid == 0`。
   - **设计要求**：在 **T3** 的只读副本中假设 `K` 可通行时，需按 `51×51` 覆盖率规则联动重算仅因 `K` 缺测而失效的邻域 `ht_valid`，同时严格保留已知障碍、八方向低分与真实 `uncertain` 拒绝，防止反事实评估在 `K` 外围被误拦导致 `N` 失真。
4. **`G` 与 `N` 的统一覆盖统计口径（复用 TARE 原生未覆盖表面点+前沿点集合，用户已确认）**
   - **设计要求**：在集成到 TARE 时，`G`（直接收益）与 `N`（解锁新视点带来的潜在收益）统一使用 TARE `PlanningEnv` / `ViewPointManager` 的未覆盖表面点与前沿点索引集合（天然支持多视点求并集去重，量纲严格一致）；独立离线栅格单测中亦强制 `G` 与 `N` 使用同一网格分辨率。
5. **`StartupPrior`（起点 `1.5 m / 60 s` 默认放行圈）与安全退路锚点 `P` 解耦**
   - `ht_real.yaml` 中开启了开机前 60 秒起点周围 `1.5 m` 默认可通行假设。
   - **设计要求**：M3 诊断必须保留原始 `Support` 枚举，不能只看 `permits()` 布尔值；安全退路锚点 `P` 的固化升级只认雷达真实扫过的 `Support::KNOWN` 区域，不把尚未实测的先验圈当作永久安全退路落脚点。
6. **360° 激光雷达（Helios-32）下两级受限 `B` 采样与三维高程遮挡模型**
   - 雷达水平 360° 扫描，在 `B` 点能否看见 `K` 取决于**雷达安装高度 + 已知地形高程/障碍的三维射线遮挡**；但能否往返 `B` 强依赖车头朝向 `θ`，且单周期搜索预算仅 `0.35 s`。
   - **设计要求**：在 **T4** 中采用“第一级复用已过 M3 的 TARE 候选视点（零额外路径搜索）+ 第二级围绕 `K` 受限极坐标采样（严格限制每周期最大新增 XYθ 搜索次数）”的两级方案，并用当前已知高程与占据层做三维视线投射求 `r`。

---

## 二、分模块开发任务与验收标准

### T0：现场基线核查、独立工作树与协作基建（已完成）
- **状态**：已完成（详见 `progress/runs/20261212_T0_baseline_audit/SUMMARY.md`）。
- **交付产物**：
  - 独立开发工作树 `codex/xytheta-exploration`（基线 `b97d0fa`），原 `8dNav`（`real/scout-helios32`）零改动；
  - `tare_original.cpp` 全部 6 个上游函数体 SHA-256 核验通过回执；
  - 预置 M3 核心初稿 `code_overlay/src/tare_planner/include/ht_cost/ht_motion_diagnostics.h` 与 `xytheta_sparse_graph.h`。

---

### T1：纯 C++17 独立编译底座与 M3a 只读缺测足迹诊断
- **输入**：`ht_cost_core.h`、`execution_policy.h`、`xytheta_planner.h`、`code_overlay` 中已有的 `ht_motion_diagnostics.h` 初稿。
- **改动/新增文件**：
  - `src/tare_planner/include/ht_cost/ht_motion_diagnostics.h`
  - `src/tare_planner/tests/xytheta_m3_diagnostics_test.cpp`
  - `scripts/run_offline_cpp_tests.py`（跨平台一键编译运行纯 C++17 单测脚本）
- **核心任务**：
  1. 在 Windows 本机配置可复现的便携 C++17 编译入口（如 `zig c++` / MinGW `g++`），原样编译运行 `src/tare_planner/tests/ht_core_test.cpp` 基线测试（不改一行断言）。
  2. 打磨并验证 `prepareMapFootprints`（圆盘膨胀核与 `HtCostMap::receive` 中 `cv::dilate` 逐格一致）。
  3. 打磨并验证只读 `diagnoseMotionSupport` 与 `diagnoseTrajectorySupport`：
     - 保留完整原始 `Support` 状态，不改动原 `motionSupport` 判定；
     - 精确提取轨迹车体扫掠足迹内缺失物理观测的地面格 `(row, col, x, y)`；
     - 严格区分 `TRUE_OCCLUSION`（真实遮挡）、`OUTSIDE_WINDOW`（窗口外）、`STARTUP_PRIOR`（启动先验）、`CONTEXT_INVALID`（足迹已观测但模型上下文无效）、`KNOWN_BLOCKED`（硬障碍 vs. 车头/转向中间朝向低分）、`MAP_FAULT`（地图过期/缺失/未标定）。
- **验收标准**：
  - [x] `ht_core_test.cpp` 原样编译运行通过（退出码 `0`）；
  - [x] 随机及边界测试（含正负 yaw 偏移、`configuration` 与 `point` 语义、跨 8 方向扇区边界转向）中，`diagnoseMotionSupport(...).raw_support == evaluateMotionSupport(...)` 100% 成立；
  - [x] 7 类状态确定性单测全部通过，断言仅无已知阻断且窗口内缺测的 `TRUE_OCCLUSION` 返回 `resolvableByObservation() == true`。

---

### T2：M3b XYθ 稀疏路网构建、退路朝向衔接检查与动态复核
- **输入**：T1 通过的 `ht_motion_diagnostics.h`、`code_overlay` 中已有的 `xytheta_sparse_graph.h` 初稿。
- **改动/新增文件**：
  - `src/tare_planner/include/ht_cost/xytheta_sparse_graph.h`
  - `src/tare_planner/tests/xytheta_m3_graph_test.cpp`
  - Python 可视化辅助脚本（输出稀疏路网状态与缺测栅格图到 `progress/runs/`）
- **核心任务**：
  1. 节点 `(x, y, θ)` 与实际轨迹边构建（保存起止位姿、前进/倒车/原地转向方向、真实轨迹耗时、途经地面格、缺测格、5 类边状态与地图版本戳，禁用直线距离替代路径）。
  2. 两阶段路由诊断：先搜索严格已知可行路径（自动优先采用已验证替代绕行路线）；严格搜索穷尽时，通过保持全部已知障碍和朝向约束的只读探测区分 `KNOWN_BLOCKED`、`INSUFFICIENT_OBSERVATION`（提取 `K`）与 `SEARCH_TIMEOUT`。
  3. **从去程实际到达位姿出发的退路规划与朝向衔接校验**：
     - 验证回到 `P` 时不仅位置达标，**车头朝向也必须与 `P` 的旧路衔接朝向兼容**（或可在 `P` 经全合法中间朝向原地转至兼容朝向）；支持原路倒车、转向后返回、绕行回路三类退路分类；
     - 诚实统计并输出 `filtered_by_return_check_count`（静态可逆条件下若为 `0` 如实报告；同时用非对称朝向衔接/执行失败记忆用例验证真实筛除能力）。
  4. 执行前短段轨迹+退路双复核、地图更新受影响边增量重检、局部退回 `P` 与沿历史链 `P → ... → S` 退回起点分开报告。
- **验收标准**：
  - [x] 固定山沟弯道地图上确定性验证：`A`、`B` 可往返，`Q` 因缺测区 `K` 暂缓并准确标出 `K` 栅格，`KNOWN_BLOCKED` 与 `SEARCH_TIMEOUT` 原因码严格不同；
  - [x] “位置能回 `P` 但到达朝向与旧路相反且 `P` 处受横坡方向限制无法转回”的反例被准确拦截（`REJECTED_RETURN_HEADING_INCOMPATIBLE`）；
  - [x] 地图更新使原退路失效时，复核逻辑准确重算替代退路或在无退路时拒止；
  - [x] 生成 M3 离线稀疏路网可视化图（显示可达节点、可退节点、不可通行边、缺测边与缺测格 `K`）存入 `progress/runs/`。

---

### T3：M4a 缺测区 `K` 聚类与只读副本反事实解锁收益 `N` 评估
- **输入**：T2 的 `XYThetaSparseGraph` 及其提取的 `TRUE_OCCLUSION` 缺测栅格。
- **改动/新增文件**：
  - `src/tare_planner/include/ht_cost/xytheta_active_observation.h`（上半部：`K` 聚类去重与反事实解锁收益 `N`）
  - `src/tare_planner/tests/xytheta_m4_unlock_test.cpp`
- **核心任务**：
  1. 将暂缓候选提取的真实缺测格聚类去重为缺测区 `{K_1, K_2, ...}`（先支持单 `K`，再支持多 `K` 去重与 `top-M` 开销截断）。
  2. 在**只读地图/路网副本**中一次只假设单个 `K_i` 满足通行条件（联动恢复仅因 `K_i` 缺测引起的 `51×51` 邻域 `ht_valid`，**完整保留其余全部已知障碍、车身朝向分数与转弯中间朝向约束**），假设边绝不写入正式路网。
  3. 对比放开 `K_i` 前后的可往返视点集合，计算新增可往返视点预计覆盖的未覆盖点并集（扣除多视点重复点及本次观测已直接计入的点），得到潜在新增收益 `N`（无新增可往返视点时 `N = 0`）。
  4. 内置仅作用于该副本收益估计的 `max_direction_score_ablation` 开关（八方向取最大值消融）。
- **验收标准**：
  - [x] 弯道连通时 `N > 0` 且多解锁视点重叠区域不重复计数；
  - [x] **单朝向阻断归零测试**：固定地图其余部分不变，只把弯道入口**已观测区域**转弯必经的一个朝向设为 `< 0.5` 且无替代路径，M4 自动算出 `N = 0`（开启八方向最大值消融时则会算出 `N > 0`，形成清晰对比）；存在替代路线时则保持可达；
  - [x] 调用前后正式路网对象零假设边残留。

---

### T4：M4b 可往返区内补观测点 `B` 自动采样、三维遮挡可见率 `r` 与防重复补扫
- **输入**：T3 的有效缺测区 `K`（`N > 0`）、当前已知高程/障碍地图与雷达视场外参。
- **改动/新增文件**：
  - `src/tare_planner/include/ht_cost/xytheta_active_observation.h`（下半部：`B` 采样、三维视线遮挡与重复补扫冷却）
  - `src/tare_planner/tests/xytheta_m4_visibility_test.cpp`
- **核心任务**：
  1. 两级 `B` 采样：优先评估已通过 M3 往返检查的现有候选视点，再在围绕 `K` 的扇形环带内做受预算限制的稀疏采样；**所有 `B` 自身必须通过 M3 往返检查**。
  2. 基于当前已知高程/占据层与雷达外参高度、最大测距、俯仰角做三维射线遮挡投射，计算能看清 `K` 内缺测格的比例 `r ∈ [0, 1]`（**严禁读取尚未揭露的真值地形**）。
  3. 实现防无效重复补扫记忆：`N == 0`、`r < r_min`、或刚在同一位置补扫完但 `K` 未获得实质新观测证据时自动抑制重复补扫。
- **验收标准**：
  - [x] 土丘遮挡场景下，正面被挡点 `r = 0`，侧方安全点 `B` 算出合理 `r > 0` 且通过 M3；
  - [x] **零真值泄漏断言**：未揭露区域真值分别为“平地”和“断坎”、但当前已知观测完全相同的两份输入，M4 输出的 `B`、`r`、`N` 完全一致；
  - [x] 模拟补扫后 `K` 仍被矮障持续遮挡无新增证据，下一周期自动触发抑制，不反复原地补扫。

---

### T5：M5 统一选择下一站、目标防抖保持与两大硬性算例验收
- **输入**：已通过 M3 往返验证的普通探索点 `A` 与 M4 生成的补观测点 `B`。
- **改动/新增文件**：
  - `src/tare_planner/include/ht_cost/xytheta_next_station.h`
  - `src/tare_planner/tests/xytheta_m5_decision_test.cpp`
- **核心任务**：
  1. 实现统一评价函数 `(G + λ * r * N) / (t_go + t_return + t_obs)`（`λ` 可配置、默认初值 `0.5`；量纲统一校验；拒绝 `NaN`/`Inf`、越界 `r` 及非正分母；无合法候选时不输出路径并给出具体原因）。
  2. 实现可配置的目标保持防抖（Hysteresis）避免相邻周期临界分值来回跳变，并输出每个候选的完整分项得分与落选/拒止原因表。
  3. 内置四组对照策略模式（原系统基线 / 只加往返检查 / 按缺测面积补扫 / 按方向连通性补扫）。
- **验收标准**：
  - [x] **硬性测试 1**：总用时均为 `10 s`，`λ = 0.5`。`A(G=60, r=0)` 得 `6.0`，`B(G=20, r=0.8, N=140)` 得 `7.6` → 选 `B`；令 `N = 0` → `B` 得 `2.0` → 改选 `A`。
  - [x] **硬性测试 2**：固定地图、起点与遮挡，不写死 `N` 或目标 ID，只把已观测弯道入口处转弯必经的一个朝向改为不可通且无替代路径，由 M3→M4 自动算出连通性变化驱动 M5 从选 `B` 切换为选 `A`；另测存在替代路径时仍保留可达目标。

---

### T6：TARE 真实调用链集成与下游防覆盖开关
- **输入**：T1～T5 全部通过单测的纯 C++17 头文件与 `tare_planner` 现有源码。
- **改动/新增文件**：
  - `src/tare_planner/include/ht_cost/ht_cost_map.h`、`src/ht_cost/ht_cost_map.cpp`
  - `src/tare_planner/include/local_coverage_planner/local_coverage_planner.h`、`src/local_coverage_planner/local_coverage_planner.cpp`
  - `src/tare_planner/src/sensor_coverage_planner/sensor_coverage_planner_ground.cpp`、`src/sensor_coverage_planner/tare_waypoint_router.cpp`
  - `src/tare_planner/CMakeLists.txt`、`src/tare_planner/tests/xytheta_integration_test.cpp`
- **核心任务**：
  1. 增加默认关闭的独立策略参数 `ht_xytheta_exploration_enabled`（默认 `false`），保护实车默认配置不变。
  2. 在 `LocalCoveragePlanner::SolveLocalCoverageProblem` 选点排序前接入 M3→M4→M5，使用 M1 真实 `HtCostMap` 快照与 M2 `ViewPointManager` 真实候选池及未覆盖表面/前沿点集，将正式验证轨迹输出至 M6（`/ht_xytheta_path`）。
  3. 在 `ConcatenateGlobalLocalPath`、`GetLookAheadPoint`、`PublishWaypoint`、`RouteTareWaypoint` 做好旁路保护，确保短距离补观测点 `B` 不被 `< 5 m` 规则清空、不被 `ClearHTPath()` 覆盖；下发前基于最新地图执行短段与退路复核。
- **验收标准**：
  - [x] `tare_original.cpp` 全部 6 个上游函数体 SHA-256 保持 100% 不变；
  - [x] 开关关闭时完全恢复原行为；开关开启时集成测试验证真实调用链生效、下游不覆盖 M5 目标、无合法候选时安全置 `publishPermission(false)`；
  - [x] 本机无 ROS 桩调用链集成单测通过（Linux ROS 2 环境下 `colcon build` 与 `ctest` 状态按实情标注，绝不虚报）。

[T6 验收记录](../progress/runs/20261213_003336_T6_offline/SUMMARY.md) 包含独立测试、ROS 2 联编、所选 CTest 和未运行项目。

---

### T7：九大场景离线回归、四组方案对照与消融分析报告
- **输入**：T1～T6 全部模块、9 类多帧场景生成器与仓库既有实测审计快照。
- **核心任务**：
  1. 构建一条一键可复现离线评测命令，依次覆盖：**弯道后证实可通、断坎阻断、持续遮挡、转向中间姿态受阻、原路倒车、替代回路、旧退路失效、无候选、搜索超时** 9 大场景 + 可用实测快照（构造数据显式标记 `SYNTHETIC_CONSTRUCTED`）。
  2. 同输入运行四组方案（原系统 / 只加往返检查 / 按缺测面积补扫 / 按方向连通性补扫）+ 八方向取最大值消融，记录每项预期、实际、是否通过、往返筛除数、候选数与单次决策耗时，生成对比图表与中文分析报告存入 `progress/runs/`。
- **验收标准**：
  - [x] 一键离线复现命令退出码为 `0`，全量输入输出、图表与统计表落盘可查。
  - [x] 区分离线选点、拦截、耗时结论与未执行的闭环覆盖率、实车返航率结论。

[T7 验收记录](../progress/runs/20261212_172832_T7_offline/SUMMARY.md) · [四组对照、消融与局限](../progress/runs/20261212_172832_T7_offline/analysis.md)。执行 `python scripts/bootstrap.py` 复现，默认查看 `build/handoff/analysis.md`。

---

### T8：总交付状态终审与待授权闭环仿真实验准备包（不启动仿真）
- **输入**：T0～T7 全部代码、测试、运行记录与报告。
- **核心任务**：
  1. 产出待用户明确授权仿真后可一键运行的 600s 四组闭环对照配置、三组弯道地形实验矩阵与同一坡面前进/倒车独立验证脚本（**未获明确授权前绝不启动仿真器或实车**）。
  2. 输出中文总交付报告 `progress/DELIVERY_REPORT.md`，逐项按「已实现且验证」「已实现但未验证」「未完成」「待授权」四档如实标注。
- **验收标准**：
  - [x] 交付源码、默认关闭开关、基线回归、模块与集成测试、一键离线检查命令、输入输出对照案例、中文说明报告全部齐备且路径可定位。

[T8 离线验收](../progress/runs/20261213_025355_T8_offline/SUMMARY.md) · [总交付报告](../progress/DELIVERY_REPORT.md) · [仿真准备包与独立同坡验证](../research/T8_SIMULATION.md)。完成范围为离线终审、配置与脚本。实际仿真仍须另行授权。

## 三、T8 后的整改

[按 S1～S11 逐项验收](REPAIR_PLAN.md)。保留原验收记录，S9 沿用 TARE 全局与局部规划，不增设独立中继层。

## 弯道规划耗时优化

[O1～O4 离线计时和复现命令](OPTIMIZATION_PLAN.md) · [O5～O8 逐步优化与 CMU AEDE 专项验收](OPTIMIZATION_PLAN.md#cmu-aede)。
