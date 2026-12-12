# T3 M4a 缺测聚类与只读副本反事实解锁收益 N 验收

2026-12-12 在 Windows x64 独立工作树 `codex/xytheta-exploration` 上通过全部 4 套 C++17 离线测试与 6 个上游 TARE 契约检查。基线为 `HT_Explo@b97d0fa`，编译器为 Zig 0.13.0（clang 18.1.6，`-std=c++17 -O2 -Wall -Wextra` 零警告）。本轮测试地图与视点集合全部标记为 `SYNTHETIC_CONSTRUCTED`。

| 验收项 | 实测结果 | 退出码 |
|---|---|---|
| 原版 TARE 契约检查 | 6 个上游函数体 SHA-256 全部匹配 | 0 |
| 原版 `ht_core_test` | 15,241 项通过（0.66 s） | 0 |
| M3a `xytheta_m3_diagnostics_test` | 8,301 项通过，4,096 组运动对照与 117,342 格足迹零差异 | 0 |
| M3b `xytheta_m3_graph_test` | 96 项通过，静态筛除 0、朝向不兼容筛除 1 | 0 |
| M4a `xytheta_m4_unlock_test` | 64 项通过（4.67 s） | 0 |
| 跨机交接自测 `test_bootstrap.py` | 14 项通过（0.84 s） | 0 |

## 新增实现文件

- `src/tare_planner/include/ht_cost/xytheta_active_observation.h`（M4a 上半部：`clusterMissingRegions`、`buildCounterfactualMapForCluster`、`evaluateClusterUnlockBenefit`、`unlockedGainDeductingTokens`、`unlockedGainDeductingDirectView`、`evaluateMissingRegionUnlockBenefits`）
- `src/tare_planner/tests/xytheta_m4_unlock_test.cpp`（64 项断言覆盖单/多 `K` 聚类与截断、去重并集与直视扣除、单朝向受阻归零与消融对照、替代路线、51×51 感受野恢复与 `uncertain` 保留、仅去程可达不计入 `N`、点分数模式及非法输入）

## 关键数值对照（`SYNTHETIC_CONSTRUCTED`）

| 测试场景 | 关键实测结果 | 结论 |
|---|---|---|
| 山沟弯道正常解锁与去重 | `Q1(106) + Q2(90)` 重叠 30 格，去重并集 **`N = 166`**；扣除 `B` 自身直接覆盖 6 格得 **`net_for_B = 160`**；传 `already_counted(6+5)` 得 `155`；调用前后 `base_graph` 快照 100% 字节/结构一致 | 零重复计数、零假设边泄漏 |
| 弯道入口单朝向（NE，通道 1）改为 `0.15 < 0.5`、无替代路径 | M3 将 `Q1/Q2` 判为 `REJECTED_OUTBOUND_KNOWN_HEADING_BLOCKED`；M4a 正常方向模式 **`N_normal = 0`**（`SUPPRESSED_ZERO_UNLOCK_GAIN`）；同图开启八方向最大值消融 **`N_maxdir_ablation = 166`** | 方向约束直接驱动 `N` 归零，与消融组形成清晰对比 |
| 保持上述单朝向受阻、放开替代转向区 / 已知绕行 | 外侧转向区仍过 `K` 时 M4a 正常模式 **`N_alt_apron = 166`**；已知绕行避开 `K` 时 M3 直接 `ROUND_TRIP_VERIFIED` | 存在替代路径时保持可达 |
| 多缺测区与串联缺测（4 簇 + `top-2` 截断） | 放开 `K_east` 仅解锁 `Q_east1/Q_east2 (N = 120)`，串联缺测后的 `Q_serial` 以及 `Q_north/Q_south` 均保持锁定；单放 `K_east_deep` 得 `N = 0`；`max_clusters_to_evaluate = 2` 报告 `truncated_cluster_count = 2` | 严格满足单次仅放开单个 `K_i` |
| 0.04 m 分辨率 51×51 感受野恢复（决策 D5） | 障碍墙计入 `known = observed \| occupied`，成功恢复 `546` 个受 `K` 拖累的邻域 `ht_valid` 格，同时 `uncertain_rejected` 51×51 禁区与已观测八方向分数 100% 保持原样；端到端走廊测试 **`W=0 -> N=0`、`W=25 -> N=80`** | 联动恢复生效且不破坏障碍与拒绝掩码 |
| 仅去程可达、退路朝向不兼容与非可解缺测 | 单向槽道中 `Q_oneway` 进入 `outbound_only_unlocked_viewpoint_ids`，**`N = 0`**；`OUTSIDE_WINDOW` 与纯 `CONTEXT_INVALID` 产出 `0` 簇；非正配置/`NaN` 收益/未就绪地图安全返回错误码或 `N = 0` | 严格只统计可安全往返的新增机会 |

## 复现与证据

在协作仓根目录执行：

```bash
python scripts/bootstrap.py --finish T3 --no-bootstrap
```

[编译命令、源码哈希与退出码](test_report.json) · [标准输出](stdout.log) · [契约回执](tare_contract.json) · [足迹数据](m3_footprints.json) · [弯道路网](m3_gully_case.json)

## 验证边界

- **已实现且验证**：M4a 纯 C++17 缺测聚类、单 `K` 只读副本构建（含 51×51 邻域恢复与点分数模式）、去重解锁收益 `N`、单朝向阻断归零、八方向最大值消融开关与 64 项离线单元测试。
- **未完成**：T4（M4b `B` 采样、三维高程遮挡可见率 `r` 与重复补扫冷却）、T5（M5 统一选点决策）、T6～T8。
- **已实现但未验证 / 待授权**：Linux / ROS 2 `colcon build` 联编与跟踪器测试尚未在本地 Windows 验证；未启动仿真器、实车或任何硬件。
