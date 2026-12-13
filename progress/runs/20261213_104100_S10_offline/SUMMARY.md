# S10 实验采集验收 · 离线验收

采集验收核对单调时钟、采样记录、四路输入的首尾覆盖与最大断流、八个进程的退出和实际 MCAP 消息。静止但输入正常的实验保留。初始采集阈值与依赖见[实验指南](../../../research/T8_SIMULATION.md)。

旧版允许单条输入和一字节假包。修复后，短时、断流、异常退出、缺卷和损坏录包全部拒绝，静止样本通过。

修复前在开发树 `tools/xytheta_experiments` 中运行 `python3 -m unittest test_experiment.PackageTests.test_single_message_and_one_byte_bag_rejected` 退出 1。 [失败记录](before.log)保留，修复后同一用例纳入全量回归。

## 复核

协作仓运行以下命令，退出码均为 0。CXX 在本机由 ccache 4.5.1 封装 g++ 11.4，按原参数编译和链接，所有测试每轮重新运行。在其他机器上可直接使用 g++。WORKTREE 为专用开发树，HUB 为协作仓。

~~~bash
python3 scripts/test_bootstrap.py
python3 scripts/bootstrap.py --finish S10 --out-dir progress/runs/20261213_104100_S10_offline
python3 scripts/check_m3_footprints.py progress/runs/20261213_104100_S10_offline/m3_footprints.json
git -C "$WORKTREE" apply --cached --check "$HUB/code_overlay/tracked_changes.patch"
~~~

[交接测试](handoff_tests.log) 17 项，契约 6/6，[C++17](test_report.json) 8/8 套，[策略回放](strategy_summary.csv) 20 帧 100 次决策，[T8](t8_checks.log) 15 项全部通过。OpenCV 117342 格差异为 0。方向组退路额外筛除 1 个（静态可逆场景 0），最慢 523.862 ms，不能据此证明在线实时性。已核对 30 个镜像文件。

在回执目录用 Python mcap 1.7.0 与 PyYAML 运行 `python3 check_evidence.py "$WORKTREE"`。探针回调使用中间件替身，真实写读两个 Zstandard 压缩分卷共 16350 条合成小消息，截断、单字节和破坏压缩块均拒绝。[额外检查记录](evidence.log)。未用实录数据，未验证 ROS 载荷语义。

未启动仿真器、驱动或实车，未发布运动指令。
