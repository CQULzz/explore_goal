# T2 稀疏路网与退路复核验收

2026-12-12 在 Windows x64 独立工作树 `codex/xytheta-exploration` 上通过 3 套 C++17 离线测试。基线为 `HT_Explo@b97d0fa`，编译器为 Zig 0.13.0。新增地图全部标记为 `SYNTHETIC_CONSTRUCTED`。

| 验收项 | 实测结果 | 退出码 |
|---|---|---|
| 原版 HT 核心 | 15,241 项通过 | 0 |
| M3a 诊断 | 8,301 项通过，4,096 组运动一致 | 0 |
| M3b 稀疏路网 | 96 项通过 | 0 |
| OpenCV 掩码交叉验证 | 54 层、117,342 格，差异 0 | 0 |
| 原版 TARE 契约检查 | 6 个函数体 SHA-256 全部匹配 | 0 |
| 生成下图 | 从本次 C++ 导出的 JSON 绘制 | 0 |

## 山沟弯道

![固定弯道的去程、退路与 30 个缺测格](m3_gully_sparse_graph.png)

固定图为 140×140，分辨率 0.1 m，足迹半径 0.5 m，八个车身朝向的默认概率均为 0.92，通过阈值为 0.5。搜索半径 6.5 m，最多 10,000 次扩展。固定图的单次搜索时限设为 2 s，另用 2 次扩展的紧预算算例检查超时。没有修改生产门禁或关闭倒车。

| 目标 | 去程 | 退路 | 结论 |
|---|---:|---:|---|
| A | 5.29 s | 7.50 s | 可往返，绕行返回 |
| B | 4.79 s | 8.29 s | 可往返，原路倒车 |
| Q | 暂缓 | 未搜索 | K 的 30 格全部命中，无多报。只读探测不产生可执行轨迹 |
| C | 拒止 | 未搜索 | 已知物理障碍封闭 |

以上时长是采样轨迹的运动时间估计。A、B 图示位置为实际到达点，Q、C 显示输入目标。JSON 中 `return_edge_id=-1` 表示未做回程搜索，此时 `return_status` 为未赋值的默认枚举。静态图去程可达 2 个，往返通过 2 个，额外筛除 **0** 个。放开已观测绕行通道时 Q 通过。在另一帧实测补齐 K 的构造用例中，重新验证 Q 的去程和退路后才更新候选计数。

## 反例与边界

- 原草稿中 Q、C 均达到扩展上限。增加必要条件检查后，缺测、物理封闭和超时分开报告，详见 [D10](../../DECISIONS.md) 与[失败记录](../20261212_201719_T2_m3_graph/SUMMARY.md)。
- 朝向槽道的搜索半径设为 3.5 m，确保从 x=1.6 m 出发时足迹仍在 ±6 m 窗口内，避免探测路线绕去窗口外转向。位置可达但无法转回衔接朝向时，返回 `REJECTED_RETURN_HEADING_INCOMPATIBLE`，筛除 **1** 个候选。三类退路及中继点衔接均通过。
- 局部障碍截断原退路时，找到并验证了绕行退路。长墙场景耗尽预算，按 `SEARCH_TIMEOUT` 拒止。另设封闭小区域，短段和目标自身仍可通，搜索穷尽后报告 `KNOWN_BLOCKED` 并拒止。两者均不下发新路径。
- 测试还覆盖过期地图、启动先验不能升级为锚点、短段和完整目标各自的退路，以及局部回 P 与沿历史锚点回起点分别报告。

## 复现与证据

本轮执行以下命令，复跑时为 `d` 选用新的空目录。绘图使用缓存的 Python 3.13 和 Matplotlib 3.11.2，其余脚本使用 Python 3.12.14。仅交叉验证需要 NumPy 和 OpenCV。

```bash
d=progress/runs/20261212_201935_T2_m3_verified
python ../work/xytheta-exploration/scripts/check_tare_waypoint_contract.py
python scripts/run_offline_cpp_tests.py --no-bootstrap --tare-dir ../work/xytheta-exploration/src/tare_planner --out-dir "$d"
python scripts/check_m3_footprints.py "$d/m3_footprints.json"
uv run --offline --no-project --python 3.13 --with matplotlib python scripts/plot_m3_gully_case.py --input-json "$d/m3_gully_case.json" --output-png "$d/m3_gully_sparse_graph.png"
python scripts/sync_overlay.py --from-worktree ../work/xytheta-exploration
```

[编译命令、源码哈希和退出码](test_report.json) · [标准输出](stdout.log) · [固定图栅格与实际轨迹](m3_gully_case.json) · [绘图日志](plot.log) · [足迹输入输出](m3_footprints.json) · [OpenCV 复核](opencv.json) · [契约回执](tare_contract.json)

本轮仅验证离线逻辑。ROS 2 跟踪器因缺少头文件尚未联编通过，未验证在线周期预算、闭环覆盖率或实车返航率。未启动仿真器、硬件和车辆。
