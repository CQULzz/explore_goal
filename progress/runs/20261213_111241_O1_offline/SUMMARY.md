# O1 固定弯道计时和结果对照 · 离线验收

固定 hidden、low_ne、bypass 顺序，对完整 T7、同参数受限接入和局部默认参数三组轮换计时。分段和逐查询记录仅在预热轮开启。每步完整回放与 S11 逐字段比较。

完整 T7 弯道困难帧 12 轮中位数 532.684 ms，P95 646.169 ms，最大 646.169 ms，超过 350 ms 共 12 轮。本步建立基准，尚未达到耗时目标。四次只读探测共 59,491 次扩展、517,928 次验证，均搜索耗尽。受限两组每轮都因两个 Q 超时而选已核验的 A，旁路本批均 12/12 选到 Q，不能据此排除原先短时限导致的偶发超时。

[计时汇总](timing.log) · [逐帧记录](turn.csv) · [预热轮明细](queries.csv) · [测量范围和限制](../../../tasks/OPTIMIZATION_PLAN.md)

## 验收与复现

[交接检查](handoff_tests.log) 20 项、上游契约 6/6、[C++17](test_report.json) 8/8 套和 [T8](t8_checks.log) 15 项通过。OpenCV 117342 格差异 0。已核对 30 个文件与工作树一致。全量[五策略](strategy_summary.csv) 20 帧 100 次决策全部通过，去除 decision_ms 后 JSON 与 S11 相同，包括缺测、解锁、评分及选中往返轨迹。方向组最大 604.776 ms，超过 350 ms 共 1 帧。静态可逆场景退路额外筛除 0 个，reverse/opposite_yaw 额外筛除 1 个。

本机 i5-1135G7，CXX 为 ccache 封装的 g++ 11.4。协作仓执行以下命令，退出码均为 0。WORKTREE 为独立工作树，RUN 使用新目录，BIN 位于工作树 build 目录。

~~~bash
python3 scripts/test_bootstrap.py
python3 scripts/bootstrap.py --finish O1 --out-dir "$RUN"
python3 scripts/check_m3_footprints.py "$RUN/m3_footprints.json"
git -C "$WORKTREE" apply --cached --check "$HUB/code_overlay/tracked_changes.patch"
(cd "$WORKTREE/src/tare_planner" && "$CXX" -std=c++17 -O2 -Wall -Wextra -Iinclude tests/xytheta_offline_regression_test.cpp -o "$BIN")
"$BIN" --turn-benchmark 12 > "$RUN/turn.csv" 2> "$RUN/queries.csv"
python3 scripts/benchmark_turn.py "$RUN"
~~~
