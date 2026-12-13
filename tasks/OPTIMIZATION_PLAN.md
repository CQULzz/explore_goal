# 弯道规划耗时优化 O1～O4

S11 的方向策略有一帧超过 350 ms。以同一构造地图、相同候选、相互独立的历史记忆按 hidden → low_ne → bypass 回放。先冻结对照，再逐项修改、验收并同步。每步以对应编号执行全量验证与导出，例如 `python3 scripts/bootstrap.py --finish O4`，证据附在[进度表](../progress/STATUS.md)。

1. **O1** 固定计时基线。记录每条查询的方向、探测范围、扩展、调用验证次数和终止原因。单独测候选收集、执行前 1.5 m 复核及无局部候选时的构造 TARE 引导。计时明细默认关闭。
2. **O2** 降低扩展成本。复用控制参数和采样空间，保留积分次序、实际车头角、队列和碰撞检查。分别核对去程、带终点朝向的回程。
3. **O3** 在一次同图选点内复用完全相同的探测计算。分别验证同目标、跨目标，隔离正式图、假设图和消融图。禁止复用搜索结论，越窗规则、实时否决和最终复核独立。
4. **O4** 受限接入优先处理严格往返，回收未用预算。保留单次上限、350 ms 周期和 8,000 次扩展上限。预算耗尽按超时处理，整周期到期停发。终验重建 ROS 目标、运行无运动指令夹具。

## 重现

用独立开发树的编译器，RUN 指向本次全量报告目录。重新分析已提交结果只需最后一行。中间步骤按 12 轮筛查，去掉 `--accept`。终验至少 100 轮。

~~~bash
cd "$HUB"
g++ -std=c++17 -O2 -Wall -Wextra -I"$WORKTREE/src/tare_planner/include" \
  "$WORKTREE/src/tare_planner/tests/xytheta_offline_regression_test.cpp" -o "$WORKTREE/build/turn"
"$WORKTREE/build/turn" --turn-benchmark 100 > "$RUN/turn.csv" 2> "$RUN/queries.csv"
python3 scripts/benchmark_turn.py "$RUN" --accept
~~~

- 每组第 0 轮预热并采集分段明细，后续轮次关闭明细并轮换顺序。T7 用 16 朝向、0.35 m 格、6.5 m 半径和 30,000 次扩展，budget_only 走受限接入，runtime_params 改用 32 朝向、0.30 m 格、7 m 半径、8,000 次、单次 150 ms。均保留夹具的 0.5 m 足迹与 8 通道 HT，阈值 0.5。三组均不含 ROS 真实几何回调、传感器处理、通信或控制。
- 计时单位 ms。ms 为选点墙钟时间，cpu 为进程时间。候选收集、复核和独立引导用例单列。verified、navigated 为 -1 表示不适用。m3_ms、m4_ms、m5_ms 仅预热轮有效。queries.csv 的 -1 是锚点或无视点编号，strict 为严格查询，window 和 relaxed 分别为窗内和允许越窗的只读探测。超时统计为候选次数。O4 起单列 time_limits 和 expansion_limits，分别表示时间上限和扩展上限。O3 起 cache_hits 是命中的采样数，包含在原有 checks 中。
- O4 的主路网阶段最迟在本次选点开始后的 60% 周期结束，补观测可用此前剩余时间，最迟到 85%。到达阶段截止时间只保留已经完成验证的往返。碰撞回调等同步操作无法抢占，完成后再检查是否超期。全周期耗尽时撤销本次结果。
- 同机对照可在 RUN 下创建 `O1` 子目录，放入提交 `9682722` 生成的同轮数 turn.csv 和 queries.csv。脚本自动比较完整 T7 预热轮的所有查询，并单列旧版结果。旧版未满足终验指标的记录只用于对照。两版数据齐备时可在最后一条命令加 `--plot "$RUN/turn.svg"` 重画困难帧逐轮对照。
- 完整 T7 困难帧以 P95 ≤ 300 ms、最大 ≤ 350 ms 为目标。两个 Q 均需原有朝向阻断证据，不能超时。20 帧五策略与 S11 的 JSON 仅允许 decision_ms 变化。受限组困难帧允许诚实超时并选有退路的 A，旁路应每轮选到并复核 Q。保留八方向 HT、现有门禁和 TARE 分工，无 M7，不启动实车或仿真。
