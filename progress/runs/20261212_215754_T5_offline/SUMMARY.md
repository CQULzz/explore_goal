# T5 M5 统一选择下一站、目标防抖与两大硬性算例验收

2026-12-12 在 Windows x64 独立工作树 `codex/xytheta-exploration` 上通过全部 6 套 C++17 离线测试与 6 个上游 TARE 契约检查。基线为 `HT_Explo@b97d0fa`，编译器为 Zig 0.13.0（clang 18.1.6，`-std=c++17 -O2 -Wall -Wextra` 零警告）。本轮测试地图与算例输入全部标记为 `SYNTHETIC_CONSTRUCTED`。

| 验收项 | 实测结果 | 退出码 |
|---|---|---|
| 原版 TARE 契约检查 | 6 个上游函数体 SHA-256 全部匹配 | 0 |
| 原版 `ht_core_test` | 15,241 项通过 | 0 |
| M3a `xytheta_m3_diagnostics_test` | 8,301 项通过，4,096 组运动对照与 117,342 格足迹零差异 | 0 |
| M3b `xytheta_m3_graph_test` | 96 项通过，静态筛除 0、朝向不兼容筛除 1 | 0 |
| M4a `xytheta_m4_unlock_test` | 64 项通过 | 0 |
| M4b `xytheta_m4_visibility_test` | 82 项通过（3.44 s） | 0 |
| M5 `xytheta_m5_decision_test` | 51 项通过（2.53 s） | 0 |

## 新增实现文件

- `src/tare_planner/include/ht_cost/xytheta_next_station.h`（M5 统一评价与选点核心：`ExplorationStrategyMode`、`M5DecisionConfig`、`M5CandidateInput`、`M5CandidateScoreRecord`、`NextStationDecision`、`NextStationCommitmentMemory`、`evaluateAnchorPromotionAtPose`、`selectNextStation`、`decideNextStationEndToEnd`）
- `src/tare_planner/tests/xytheta_m5_decision_test.cpp`（51 项断言覆盖硬性算例 1、端到端 M3→M4→M5 硬性算例 2、四组策略与八方向最大值消融对照、替代路线保留、非法输入/非正分母/分辨率失配拒止、无合法候选空轨安全停止、目标保持防抖与决策 D6/D7 锚点升级）

## 关键数值对照（`SYNTHETIC_CONSTRUCTED`）

| 测试类别 | 实测输入与输出 | 结论 |
|---|---|---|
| **硬性测试 1**（10 s 算例，`λ = 0.5`） | `A(G=60, r=0)` 得分 **`6.0`**；`B(G=20, r=0.8, N=140)` 得分 **`7.6`** → 选 **`B`**；令 `N = 0` 后 `B` 得分 **`2.0`** → 改选 **`A`**；同时核验 `t_obs = 1.5 s` + `t_go + t_return = 8.5 s`（总分母 `10.0 s`）数值完全一致 | 统一公式与分项记录精确吻合 |
| **硬性测试 2**（端到端 M3→M4→M5，零写死 `N`/ID） | ① 正常山沟弯道：`DIRECTIONAL_XYTHETA` 自主选中 **`B`（`SUPPLEMENT_VIEWPOINT`, `8.294`）**，轨迹均过独立 `Support::KNOWN` 校验；② 仅将已观测弯道入口 NE 通道 1 改为 `0.15 < 0.5` 且无替代路：`DIRECTIONAL_XYTHETA` 自动算出 `N=0` 并切换至开阔地 **`A`（`ORDINARY_VIEWPOINT`, `3.277`）**；③ 同阻断图下，M4 八方向最大值消融与 `AREA_SUPPLEMENT` 均误选 **`B`**，`ROUND_TRIP_ONLY` 在正常图即错失 `B`；④ 保持单朝向受阻但开放外侧转向区仍保留 **`B`**，开放已验证绕行则直接选中弯后高收益 **`Q`（`y = 2.3`）** | 上游连通性变化真实驱动选点切换，四组策略与消融差异清晰 |
| 输入校验、空候选与目标防抖 | 依次准确拒止 `NaN` 增益、越界 `r = 1.2`、零分母、分辨率失配（`0.25 vs 0.10`）、退路朝向不兼容与缺轨迹 6 类非法输入；无合法候选时 `has_target = false` 且轨迹为空；防抖记忆在微弱领先（`6.3 < 6.77`）时保持原目标，显著提升（`7.6 ≥ 6.77`）或原目标失效时立即切换 | 边界防护完备、不来回跳变 |
| 决策 D6/D7 补扫后锚点升级 | `StartupPrior` 仅先验放行位姿被拒绝升级（`KEEP_OLD_ANCHOR_NOT_MEASURED_KNOWN`）；实测 `Support::KNOWN` 侧方点 `B` 看清 `K` 后升级为新锚点 `P' = B`，直接从 `B` 规划往返前往弯后 `Q` 而不机械倒回旧 `P` | D6 安全底线与 D7 顺路衔接均已落地 |

## 复现与证据

在协作仓根目录执行：

```bash
python scripts/bootstrap.py --finish T5 --no-bootstrap
```

[编译命令、源码哈希与退出码](test_report.json) · [标准输出](stdout.log) · [契约回执](tare_contract.json) · [足迹数据](m3_footprints.json) · [弯道路网](m3_gully_case.json)

## 验证边界

- **已实现且验证**：第一～三阶段核心算法（M3 `T1/T2` + M4 `T3/T4` + M5 `T5`）全部纯 C++17 离线逻辑与 6 套回归测试。
- **未完成**：`T6`（TARE 真实调用链默认关闭开关集成与下游防覆盖保护）、`T7`（九大场景多帧离线回归与四组对照报告）、`T8`（总交付终审与待授权闭环仿真准备包）。
- **已实现但未验证 / 待授权**：Linux / ROS 2 `colcon build` 联编与跟踪器测试尚未在本地 Windows 验证；未启动仿真器、实车或任何硬件。
