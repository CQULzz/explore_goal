# T4 M4b 补观测点 B 采样、三维遮挡可见率 r 与防重复补扫验收

2026-12-12 在 Windows x64 独立工作树 `codex/xytheta-exploration` 上通过全部 5 套 C++17 离线测试与 6 个上游 TARE 契约检查。基线为 `HT_Explo@b97d0fa`，编译器为 Zig 0.13.0（clang 18.1.6，`-std=c++17 -O2 -Wall -Wextra` 零警告）。本轮测试地图、土丘遮挡模型与视点输入全部标记为 `SYNTHETIC_CONSTRUCTED`。

| 验收项 | 实测结果 | 退出码 |
|---|---|---|
| 原版 TARE 契约检查 | 6 个上游函数体 SHA-256 全部匹配 | 0 |
| 原版 `ht_core_test` | 15,241 项通过 | 0 |
| M3a `xytheta_m3_diagnostics_test` | 8,301 项通过，4,096 组运动对照与 117,342 格足迹零差异 | 0 |
| M3b `xytheta_m3_graph_test` | 96 项通过，静态筛除 0、朝向不兼容筛除 1 | 0 |
| M4a `xytheta_m4_unlock_test` | 64 项通过（3.47 s） | 0 |
| M4b `xytheta_m4_visibility_test` | 82 项通过（3.71 s） | 0 |

## 新增实现文件

- `src/tare_planner/include/ht_cost/xytheta_active_observation.h`（补齐下半部 M4b：`KnownVisibilityMap`、`M4VisibilityConfig`、`SupplementCandidate`、`M4ActiveObservationResult`、`SupplementScanMemory`、`computeVisibleMissingRatio`、`evaluateActiveSupplementObservations`）
- `src/tare_planner/tests/xytheta_m4_visibility_test.cpp`（82 项断言覆盖土丘三维遮挡对比、Tier-1 复用与 Tier-2 无预置点自动环带采样、零真值泄漏对比、无新证据抑制重复补扫与新证据/冷却解除、单朝向受阻零额外采样、全向遮挡抑制、侧方退路陷阱拒止、旋转地图单格薄墙超覆盖防穿墙、水平/俯仰视场与量程限制、消融门禁误入拦截）

## 关键数值对照（`SYNTHETIC_CONSTRUCTED`）

| 测试场景 | 关键实测结果 | 结论 |
|---|---|---|
| 土丘三维遮挡 + 两级 `B` 采样 | 正面被 `+1.35 m` 土丘挡住的 `F` 与南崖后开阔点 `A` 均为 **`r = 0`**；绕开土丘的侧方点 `B` 为 **`r = 1.0`**；Tier-1 零开销复用 `B` 且自动扣除直视重叠得 `net_N = 160`；移除预置 `B` 后 Tier-2 自动在环带采出 3 个通过正式 M3 往返校验的侧方安全点（最优 `r ≥ 0.8`），全部轨迹经独立 `diagnoseTrajectorySupport == Support::KNOWN` 与 `P` 朝向衔接校验，`can_promote_to_anchor_p == true` | 正面被挡 `r = 0`、侧方安全点 `r > 0` 且 100% 过 M3 |
| **零真值泄漏断言** | 构造两份当前已知观测 100% 相同、但全部 36 个未观测栅格隐藏真值分别为“平地（`z = 0 m, p = 0.99`）”与“极端断坎/深坑（`z = ±45 m, obs_top = +99 m, p = 0.01`）”的输入，M4 输出的 3 个 `B` 候选坐标、到达姿态、`r`、可见格数与 `N` 误差 `< 1e-12` 完全一致 | 严格零未揭露真值泄漏 |
| 持续遮挡无新证据防重复补扫 | 在 `B` 补扫完后若 `K` 缺测格未减少（或减少 `< 2`），下一周期自动抑制 `B`（`suppressed_poses = 2`，`SUPPRESSED_REPEAT_NO_NEW_EVIDENCE`）；另一侧视角（距 `B > 0.65 m`）仍保留可选；当 `K` 缺测格实测减少 4 格或超过冷却时间 `25 s` 后抑制自动解除 | 阻止原地死循环重扫，保留换角与新证据恢复能力 |
| 零解锁 / 全遮挡 / 退路陷阱抑制 | 弯道入口单朝向受阻（`N = 0`）时 Tier-2 触发 `0` 次 M3 采样；360° 矮墙全遮挡 `K` 时输出 `SUPPRESSED_NO_VISIBLE_ROUNDTRIP_VIEWPOINT`；侧方去程可达但退路受阻的陷阱点被 M3 往返门禁拦截；旋转地图（`yaw = 0.42 rad`）单格薄墙经超覆盖 DDA 准确截断（`r = 0`） | 杜绝无效补扫与不可退补观测点 |

## 复现与证据

在协作仓根目录执行：

```bash
python scripts/bootstrap.py --finish T4 --no-bootstrap
```

[编译命令、源码哈希与退出码](test_report.json) · [标准输出](stdout.log) · [契约回执](tare_contract.json) · [足迹数据](m3_footprints.json) · [弯道路网](m3_gully_case.json)

## 验证边界

- **已实现且验证**：第二阶段 M4 全部纯 C++17 离线逻辑（M4a `T3` + M4b `T4`）与 5 套 C++17 离线回归测试。
- **未完成**：`T5`（M5 统一评价函数、目标防抖与两大硬性算例验收）至 `T8`。
- **已实现但未验证 / 待授权**：Linux / ROS 2 `colcon build` 联编与跟踪器测试尚未在本地 Windows 验证；未启动仿真器、实车或任何硬件。
