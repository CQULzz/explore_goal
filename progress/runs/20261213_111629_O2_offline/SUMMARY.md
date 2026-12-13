# O2 减少去程和回程的采样开销 · 离线验收

去程和指定返回朝向的查询共用扩展逻辑。缓存精确起始角的单步增量，按原顺序逐点积分和验证。只为通过的边保留轨迹。常用范围按原离散键直接索引代价，大范围仍用散列表。

完整 T7 弯道困难帧 12 轮中位数 306.848 ms，P95 403.799 ms，最大 403.799 ms，超过 350 ms 共 1 轮。O1 的中位数为 532.684 ms，本批下降约 42%。仍有一次超标，继续 O3。只改去程时先做了[三轮对照](outbound_only.csv)，中位数 310.093 ms，旁路中位数 57.044 ms。共用实现后旁路为 40.786 ms。两次改动的 T7 预热轮逐查询对照 O1，去掉耗时后起终点、顺序、终止原因、扩展与检查次数完全相同。两组受限接入均 12/12 通过旁路复核。新增 20 项检查覆盖回程、正负零、π 边界、稀疏与稠密索引的采样位模式和回调顺序。

[计时汇总](timing.log) · [逐帧记录](turn.csv) · [预热轮明细](queries.csv) · [测量范围和限制](../../../tasks/OPTIMIZATION_PLAN.md)

## 验收与复现

[交接检查](handoff_tests.log) 20 项、上游契约 6/6、[C++17](test_report.json) 8/8 套和 [T8](t8_checks.log) 15 项通过。OpenCV 117342 格差异 0。已核对 31 个文件与工作树一致。全量[五策略](strategy_summary.csv) 20 帧 100 次决策全部通过，去除 decision_ms 后 JSON 与 S11 相同，包括缺测、解锁、评分及选中往返轨迹。方向组最大 286.553 ms，超过 350 ms 共 0 帧。静态可逆场景退路额外筛除 0 个，reverse/opposite_yaw 额外筛除 1 个。

本机 i5-1135G7，CXX 为 ccache 封装的 g++ 11.4。协作仓执行以下命令，退出码均为 0。WORKTREE 为独立工作树，RUN 使用新目录，BIN 位于工作树 build 目录。

~~~bash
python3 scripts/test_bootstrap.py
python3 scripts/bootstrap.py --finish O2 --out-dir "$RUN"
python3 scripts/check_m3_footprints.py "$RUN/m3_footprints.json"
git -C "$WORKTREE" apply --cached --check "$HUB/code_overlay/tracked_changes.patch"
(cd "$WORKTREE/src/tare_planner" && "$CXX" -std=c++17 -O2 -Wall -Wextra -Iinclude tests/xytheta_offline_regression_test.cpp -o "$BIN")
"$BIN" --turn-benchmark 12 > "$RUN/turn.csv" 2> "$RUN/queries.csv"
python3 scripts/benchmark_turn.py "$RUN"
~~~
