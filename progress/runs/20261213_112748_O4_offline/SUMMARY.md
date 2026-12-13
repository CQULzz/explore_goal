# O4 优先验证可执行往返并复用剩余预算 · 离线验收

受限模式先核验各普通候选的严格去程及真实到达姿态的回程，再补齐只读缺测诊断。剩余时间按待处理数量重新分配。候选获取到的时间包括其去程与回程，探测进入下一阶段时再核算。主路网和补观测分别截止于周期的 60% 与 85%。保留单次查询上限、整体 350 ms 时限及局部默认 8,000 次扩展上限。

完整 T7 弯道困难帧 100 轮中位数 135.66 ms，P95 164.82 ms，最大 194.751 ms，超过 350 ms 共 0 轮。与 O1 同机等轮数比较，中位数下降 **75.2%**。每轮均确认两个 Q 受已知朝向限制，解锁收益为零，并选择有已核验退路的 A。两种受限接入在旁路开放后均 100/100 选到并复核 Q。

![新旧版本逐轮困难帧选点耗时](turn.svg)

## 三组对照

同一台机器先跑 O4，再用保留的 [O1 计时程序](https://github.com/CQULzz/explore_goal/commit/9682722af029e5443ac19550267780c0681ee03c) 补跑等轮数对照。两版各预热 1 轮，再分别测 100 轮。测试期间没有同时安排编译。时间均为毫秒。P95 用第 95 个顺序统计量。O1 的[原测量](O1/turn.csv)及[查询明细](O1/queries.csv)单独存放，保留早期 12 轮报告。

| 组别及帧 | O1 中位数 | O4 中位数 | O4 P95 | O4 最大值 | 结果变化 |
|---|---:|---:|---:|---:|---|
| 完整 T7 缺测 | 35.601 | 24.692 | 32.884 | 44.989 | 均选择有效补扫点 |
| 完整 T7 朝向受阻 | 548.036 | 135.660 | 164.820 | 194.751 | 超过 350 ms 从 100 次降至 0 次 |
| 完整 T7 旁路 | 57.207 | 37.793 | 44.424 | 67.498 | 均选择 Q |
| 16 朝向受限组朝向受阻 | 109.337 | 152.298 | 173.727 | 195.811 | 两个 Q 的超时共从 200 次降至 0 次 |
| 32 朝向默认参数组朝向受阻 | 117.237 | 59.812 | 75.872 | 87.517 | 仍有 200 次候选超限，均因扩展上限 |
| 32 朝向默认参数组旁路 | 137.274 | 87.387 | 108.985 | 129.831 | 选到 Q 从 86 次增至 100 次 |

- 完整 T7 预热轮所有查询的顺序、起终点编号、终止原因、扩展和验证次数与 O1 相同。困难帧共 59,491 次探测扩展，517,928 次验证，359,974 次命中原始支撑缓存。每轮均由原 T7 判定器独立核验。完整搜索结论限于本组离散配置。
- 16 朝向受限组用时增加。O1 每轮中止两个 Q 的搜索，O4 使用剩余预算完成两条诊断。32 朝向默认参数组每轮两个 Q 均达到 8,000 次上限，按 SEARCH_TIMEOUT 处理，未把超限计作已知阻断。两组每轮均复核 A。
- 默认参数组旧版旁路有 14 次选择 A，其中 11 次伴随查询超时，3 次报告 SELECTED_BY_HYSTERESIS_COMMITMENT 且未记录超时。O4 保留目标保持规则和评分。缺测、朝向受阻、旁路三帧的执行前复核及独立构造的无局部候选引导，两个受限组均每轮成功。
- 本次修正了 TARE 引导中跨单位时长直接取 count 的问题，显式换算为秒。新增集成用例覆盖时限归还、先回程再诊断、回调期间到期、过期和扩展上限分类。113 项集成检查全部通过。专项计时只含离线选点，未计真实几何碰撞、扫描和通信。同步回调无法抢占，超期后拒绝此次结果，不能据此保证整车实时性。

[计时汇总](timing.log) · [逐帧记录](turn.csv) · [预热轮明细](queries.csv) · [测量范围和限制](../../../tasks/OPTIMIZATION_PLAN.md)

## 验收与复现

[交接检查](handoff_tests.log) 20 项、上游契约 6/6、[C++17](test_report.json) 8/8 套和 [T8](t8_checks.log) 15 项通过。OpenCV 117342 格差异 0。已核对 31 个文件与工作树一致。全量[五策略](strategy_summary.csv) 20 帧 100 次决策全部通过，去除 decision_ms 后 JSON 与 S11 相同，包括缺测、解锁、评分及选中往返轨迹。方向组最大 139.622 ms，超过 350 ms 共 0 帧。静态可逆场景退路额外筛除 0 个，reverse/opposite_yaw 额外筛除 1 个。

本机 i5-1135G7，CXX 为 ccache 封装的 g++ 11.4。协作仓执行以下命令，退出码均为 0。WORKTREE 为独立工作树，RUN 使用新目录，BIN 位于工作树 build 目录。

~~~bash
python3 scripts/test_bootstrap.py
python3 scripts/bootstrap.py --finish O4 --out-dir "$RUN"
python3 scripts/check_m3_footprints.py "$RUN/m3_footprints.json"
git -C "$WORKTREE" apply --cached --check "$HUB/code_overlay/tracked_changes.patch"
(cd "$WORKTREE/src/tare_planner" && "$CXX" -std=c++17 -O2 -Wall -Wextra -Iinclude tests/xytheta_offline_regression_test.cpp -o "$BIN")
"$BIN" --turn-benchmark 100 > "$RUN/turn.csv" 2> "$RUN/queries.csv"
python3 scripts/benchmark_turn.py "$RUN" --accept
~~~

## 补充检查

- [早期分配实验](first_allocation.csv)把同一目标的两个探测阶段合用一次固定分配，5 轮中有 1 轮 16 朝向受限组仍有候选超时。[预热明细](first_allocation_queries.csv)显示第二阶段在约 17 ms 时到期。改为每次探测前重新按实际剩余时间分配，仍服从同一主路网截止时间。
- [缓存和容量检查](cache_check.md)共 24,611 项，AddressSanitizer 及 UndefinedBehaviorSanitizer 无报错。对验收脚本单独构造缺轮、阻断探测未完成、慢帧、无分类超时和决策变化五个反例，均退出 1。
- 用 O1 原二进制执行 `--turn-benchmark 100`，保存两路输出至 O1 子目录。按下方命令复核两版数据并重画对照图。ROS 2 Humble 沿用 T6 依赖和隔离本机域，联编及[不发布运动指令的夹具](ros_checks.log)均退出 0。ROS 构建仍有符号比较、初始化顺序等警告，未发现来自本轮修改的规划头文件的警告。未启动仿真、实车或驱动。

~~~bash
python3 scripts/benchmark_turn.py "$RUN" --accept --plot "$RUN/turn.svg"
cd "$WORKTREE"
cmake --build build/tare_planner --target tare_planner_node xytheta_tare_ros_test -j1
ctest --test-dir build/tare_planner -R "^xytheta_tare_ros_test$" --output-on-failure --no-tests=error
~~~
