# O3 在单次选点内复用探测计算 · 离线验收

缓存只存在于一次同图、同门禁、同控制表的只读探测中。精确展开位姿的三个 double 位模式和控制表采样序号唯一确定连续起终点与带符号速度。每批最多 24,576 个起点、每行 96 个样本，超限回退。缓存原始支撑和越窗标志，实时碰撞、失败记忆、执行门禁及成功轨迹的完整证据独立计算。

完整 T7 弯道困难帧 12 轮中位数 133.554 ms，P95 138.0 ms，最大 138.0 ms，超过 350 ms 共 0 轮。四次探测仍有 59,491 次扩展及 517,928 次回调，预热轮缓存命中 359,974 次。新增 4,096 组精简诊断与完整诊断的支撑及越窗对照，覆盖启动先验、旋转和朝向边界，零差异。另测相邻浮点数、换图、越窗、不同采样序号、超长控制表及直连回退。两组受限旁路均 12/12 复核 Q。困难帧的同参数受限组仍有 12 次候选超时，局部默认参数组 24 次，均选已验证的 A。

[计时汇总](timing.log) · [逐帧记录](turn.csv) · [预热轮明细](queries.csv) · [测量范围和限制](../../../tasks/OPTIMIZATION_PLAN.md)

## 验收与复现

[交接检查](handoff_tests.log) 20 项、上游契约 6/6、[C++17](test_report.json) 8/8 套和 [T8](t8_checks.log) 15 项通过。OpenCV 117342 格差异 0。已核对 31 个文件与工作树一致。全量[五策略](strategy_summary.csv) 20 帧 100 次决策全部通过，去除 decision_ms 后 JSON 与 S11 相同，包括缺测、解锁、评分及选中往返轨迹。方向组最大 135.066 ms，超过 350 ms 共 0 帧。静态可逆场景退路额外筛除 0 个，reverse/opposite_yaw 额外筛除 1 个。

本机 i5-1135G7，CXX 为 ccache 封装的 g++ 11.4。协作仓执行以下命令，退出码均为 0。WORKTREE 为独立工作树，RUN 使用新目录，BIN 位于工作树 build 目录。

~~~bash
python3 scripts/test_bootstrap.py
python3 scripts/bootstrap.py --finish O3 --out-dir "$RUN"
python3 scripts/check_m3_footprints.py "$RUN/m3_footprints.json"
git -C "$WORKTREE" apply --cached --check "$HUB/code_overlay/tracked_changes.patch"
(cd "$WORKTREE/src/tare_planner" && "$CXX" -std=c++17 -O2 -Wall -Wextra -Iinclude tests/xytheta_offline_regression_test.cpp -o "$BIN")
"$BIN" --turn-benchmark 12 > "$RUN/turn.csv" 2> "$RUN/queries.csv"
python3 scripts/benchmark_turn.py "$RUN"
~~~

仅[同目标复用](O3one.csv)的 6 轮中位数 200.291 ms，[跨目标复用](O3shared.csv)的 6 轮为 174.513 ms。对应[同目标明细](O3one-trace.csv)和[跨目标明细](O3shared-trace.csv)。最终再将缺测单元的收集推迟到成功轨迹。无活动先验时用到最近地图外格子的轴向距离与原圆盘模板比较，有活动先验时保留逐格检查。中间版本和最终版本逐条对照 O1 预热轮，T7 的查询顺序、终止、扩展与验证次数均一致。
