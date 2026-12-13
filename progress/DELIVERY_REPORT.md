# XYθ 未知环境自主探索总交付报告

2026-12-13 · [T8 验收回执](runs/20261213_025355_T8_offline/SUMMARY.md) · [闭环准备与复核方法](../research/T8_SIMULATION.md)

**[O5 首次平移专项](runs/20261213_194257_O5_cmu_aede/SUMMARY.md)** 已在独立 Humble / CMU AEDE Tunnel 中验证。首次平移 5.66 ms，完整记录 600 秒。第 469.23 秒后持续阻塞。T8 的 Jazzy 配对矩阵和同坡动力学仍未验证。

**S1～S11 已逐项通过离线验收。** 参见[整改计划](../tasks/REPAIR_PLAN.md)、[逐项回执](STATUS.md)及[最终回归](runs/20261213_104305_S11_offline/SUMMARY.md)。S9 复用 TARE 全局路线和边界视点，不新增 M7。最终验收包括 6 个上游函数、8 套 C++17 测试、100 次离线决策、20 项交接测试、15 项实验脚本测试和 ROS 离线夹具。

**[O1～O4 弯道优化](runs/20261213_112748_O4_offline/SUMMARY.md)**。S11 方向组上次单帧 `turn/low_ne` 耗时 576.533 ms。新旧版同机各 100 轮完整判定，中位数从 548.036 ms 降至 135.660 ms，优化后 P95 为 164.820 ms，最大 194.751 ms。局部默认参数组保持 8,000 次上限，两个 Q 在困难帧仍因扩展次数受限而暂缓，旁路恢复后 100/100 选中并复核 Q。

静态可逆场景的退路检查额外筛除 0 个候选，`reverse/opposite_yaw` 筛除 1 个。闭环覆盖率、实车可行性和实时性尚无验证结论。S10 的输入频率和断流阈值须在独立调试批次复核。

下文保留 T8 完成时的交付记录，数值对应当时的回执。

**T0～T8 已完成约定的离线交付。新策略默认关闭。** 在给定地图上，转向所需的一个朝向被阻断后，方向组放弃了已经无法解锁后续路线的补扫点。最大值消融和面积组仍去补扫。闭环中能否提高覆盖率、减少受困或改善返航尚无测量结果。

## 一、如何复现

在 `CQULzz/explore_goal` 根目录执行一条命令。需 Git、Python 3.9+、固定源码读取权限和 C++17 编译器。缺少编译器时脚本可安装用户缓存版 Zig。已有未导出的开发改动时改用 `--verify`。

```bash
python3 scripts/bootstrap.py
```

脚本输出独立工作树路径，核验增量和上游函数，编译运行 8 套测试，生成 `build/handoff/analysis.md`、`decisions.csv`、图表、`t8_plan.json` 和 `t8_checks.log`。T8 专项测试在 Python 解释器内运行，替换了运行时依赖与进程接口。该命令不准备 Jazzy 仿真环境，也不会运行仿真。

[主源码基线 b97d0fa](https://github.com/CQULzz/HT_Explo/tree/b97d0fad5d15c0c7c37cec0499312f74afe6dd1d) 保持不变。按[清单](../code_overlay/MANIFEST.json)导入 28 个增量文件。可用[补丁](../code_overlay/tracked_changes.patch)审阅 10 个已跟踪文件的变化，另 18 个新增文件以完整副本交付。[哈希及补丁还原核查](runs/20261213_025355_T8_offline/delivery_audit.json)通过。

## 二、逐项终审

| 范围 | 交付状态 | 可定位的实现、证据和边界 |
|---|---|---|
| T0 基线与交接 | 已实现且验证 | [初始审计](runs/20261212_T0_baseline_audit/SUMMARY.md)、[当前 6/6 上游函数契约](runs/20261213_025355_T8_offline/tare_contract.json)、[16 项交接测试](runs/20261213_025355_T8_offline/handoff_tests.log)。保护分支、模型、外参及原检查断言保持不变。 |
| T1 M3a 只读诊断 | 已实现且验证 | [足迹及缺测分类](../code_overlay/src/tare_planner/include/ht_cost/ht_motion_diagnostics.h)。当前基线 15,241 项、诊断 8,301 项，4,096 个运动样本无差异。T1 的 [OpenCV 逐格比对](runs/20261212_200607_T1_m3_diagnostics/opencv.json)覆盖 117,342 格。 |
| T2 M3b 稀疏路网 | 已实现且验证 | [路网、退路与复核](../code_overlay/src/tare_planner/include/ht_cost/xytheta_sparse_graph.h) 96 项通过。[弯道图](runs/20261212_201935_T2_m3_verified/m3_gully_sparse_graph.png)中 A、B 可往返，Q 缺 30 格。静态可逆时退路额外筛除 **0** 个，衔接朝向不兼容反例筛除 **1** 个。 |
| T3 M4a 反事实收益 | 已实现且验证 | [K 聚类与只读副本](../code_overlay/src/tare_planner/include/ht_cost/xytheta_active_observation.h) 64 项通过。[山沟案例](runs/20261212_212103_T3_offline/SUMMARY.md)去重得 166，扣除直接收益后为 160，单朝向封锁后为 0。假设边未进入执行路网。 |
| T4 M4b 补观测 | 已实现且验证 | [可见率、采样及冷却测试](../code_overlay/src/tare_planner/tests/xytheta_m4_visibility_test.cpp) 93 项通过。正面可见率 0，侧面 1，改变 36 个未测格真值不改变输出。[审查修正](runs/20261212_222836_T5_offline/SUMMARY.md)包括多缺口与采样对称性。 |
| T5 M5 选点 | 已实现且验证 | [统一评分、锚点和防抖](../code_overlay/src/tare_planner/include/ht_cost/xytheta_next_station.h) 63 项通过。[硬性算例](../code_overlay/src/tare_planner/tests/xytheta_m5_decision_test.cpp)及[复测输出](runs/20261213_025355_T8_offline/stdout.log)可查。 |
| T6 集成及默认开关 | 已实现且验证 | [地图开关](../code_overlay/src/tare_planner/src/ht_cost/ht_cost_map.cpp)中 `ht_xytheta_exploration_enabled=false`。[选点与短段复核](../code_overlay/src/tare_planner/include/ht_cost/xytheta_integration.h)、[下游保护](../code_overlay/src/tare_planner/src/sensor_coverage_planner/tare_waypoint_router.cpp)维持 1.6 m 目标，退路切断则撤销。T6 [Humble 联编和所选 CTest 9/9](runs/20261213_003336_T6_offline/SUMMARY.md)。T8 重新联编并将[独立集成测试](../code_overlay/src/tare_planner/tests/xytheta_integration_test.cpp)扩展至 54 项。 |
| T7 同帧对照 | 已实现且验证 | [九类多帧构造输入与一张历史快照](../code_overlay/src/tare_planner/tests/xytheta_offline_regression_test.cpp)，20 帧 × 5 种决策，100 项预期全匹配。[当前分析](runs/20261213_025355_T8_offline/analysis.md)与[原始 T7 记录](runs/20261212_172832_T7_offline/SUMMARY.md)均保留。 |
| T8 配置、地形和独立验证器 | 已实现且验证 | [四组参数及 80 轮排程](runs/20261213_025355_T8_offline/t8_plan.json)、[三个弯道及四种标准坡面](../code_overlay/tools/xytheta_experiments/terrain.py)、[独立同坡轨迹判定](../code_overlay/tools/xytheta_experiments/slope_check.py)。[12 项进程内测试](runs/20261213_025355_T8_offline/t8_checks.log)覆盖配置、几何、拒止、配对、清理和故障留痕。 |
| T8 实际闭环调用 | 已实现但未验证 | [运行入口](../code_overlay/tools/xytheta_experiments/experiment.py)、[录包和退出检查](../code_overlay/tools/xytheta_experiments/simulation.py)、[场景注入](../code_overlay/tools/ht_cupy_bridge/gz_sim_direct.launch.py)与[策略分发](../code_overlay/src/tare_planner/src/local_coverage_planner/local_coverage_planner.cpp)仅经静态、构建或替身验证。未在 Jazzy 上验证启动、渲染、实际话题、数据完整性与策略表现。 |
| 性能、额外地形和动力学输入 | 未完成 | T8 当时的困难帧未满足 350 ms 参考值，后续离线优化见页首。LRAE、hill 和 volcano 外部网格尚未引入。独立轮地动力学采集、真实闭环覆盖真值与事件标注尚缺。以上均无实测结论。 |
| 执行实验 | 分项记录 | O5 起按用户要求逐步做隔离 CMU AEDE 专项验收。T8 矩阵另列，实车、硬件和原始数据对外发布不在本次范围。 |

## 三、输入如何改变选点

直接收益 G 和潜在新增收益 N 使用同一帧 TARE 未覆盖表面点与前沿点的独立编号，分别求并集去重。候选按 `(G + λ·r·N) / (t_go + t_return + t_obs)` 比较。M4 只在副本假设缺口可通。所有新执行组均按实际车头方向检查去程和退路，含倒车及转弯中间姿态。安全锚点只认实测支撑。到达 B 后若能建立新锚点且 Q 可往返，可以直接前往 Q。

| 输入 | 离线观察 |
|---|---|
| T5 算术例，A、B 总用时均 10 s，λ=0.5。A 的 G=60，B 的 G=20、r=0.8、N=140 | A 得 6.0，B 得 7.6，选 B。仅令 N=0 后 B 得 2.0，改选 A。 |
| T7 弯前遮挡，入口东北向分数 0.92 | 方向组在环带选 B，r≈0.972，N=235，得分 8.294。 |
| 同一弯道只把必经朝向降到 0.15 | 方向组改选 A，得分 3.277。最大值消融仍以 235 估计新增收益，面积组给出 288 个代理单位，均继续补扫。 |
| T8 独立集成狭道，B 在 1.6 m，Q 在 3.9 m | 只检查往返、面积、方向三组的补扫项输入依次为 0、224 个面积代理单位、100 个新增点。加入阻断后均撤销路径。 |

[逐帧输入和轨迹](runs/20261213_025355_T8_offline/offline_regression_results.json) · [100 行逐项对照](runs/20261213_025355_T8_offline/decisions.csv) · [选点图](runs/20261213_025355_T8_offline/choices.svg) · [耗时图](runs/20261213_025355_T8_offline/latency.svg)

## 四、结论边界与后续决策

- [复测统计](runs/20261213_025355_T8_offline/strategy_summary.csv)显示方向组 20 次决策的中位数为 13.487 ms，P95 为 57.030 ms，单朝向阻断帧为 **489.822 ms**。原 T7 同帧为 701.98 ms。两次的机器、编译器与负载不同，不能据此推断加速。离线弯道允许 30,000 次扩展，线上仍限制周期、候选和补扫查询，可能漏选或超时拒止。
- 构造帧按预设顺序变化，不随车辆选择更新。T7 “仅去程”是离线代理，也计算共享的路网诊断。T8 原生组关闭新开关。两者的耗时不能直接比较。
- 历史 `mixed_turn_stop.txt` 有 241 × 241 格。原始占据、高程、视点和覆盖编号缺失。以八方向全零估出 385 个占据格，补入平地与评分标记，只核对单个出口。历史帧无法证明补扫增益。
- T6 的 4 个可选历史快照用例因缺输入跳过，可能发布运动指令的跟踪器测试仅编译。T8 未重跑 ROS 通信测试。CMU 积分位姿也不能作为实际同坡前进、倒车通过率的证据。[独立测量要求和对照口径](../research/T8_SIMULATION.md)已单列。后续的困难帧剖析与复测均在离线环境进行。
