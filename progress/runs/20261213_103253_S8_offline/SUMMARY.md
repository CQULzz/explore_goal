# S8 评分输入 · 离线验收

M5 对直接和解锁收益分辨率、观测时长覆盖值先检查有限性，再按原约定处理继承。

三项分别注入 NaN、正无穷和负无穷，九种输入全部拒绝，有限的继承标志仍通过。

修复前运行 `python3 scripts/run_offline_cpp_tests.py --tare-dir "$WORKTREE/src/tare_planner" --suite xytheta_integration_test --out-dir build/repairs/S8-before` 退出 1。 [失败记录](before.log)保留，修复后同一用例纳入全量回归。

## 复核

协作仓运行以下命令，退出码均为 0。CXX 在本机由 ccache 4.5.1 封装 g++ 11.4，按原参数编译和链接，所有测试每轮重新运行。在其他机器上可直接使用 g++。WORKTREE 为专用开发树，HUB 为协作仓。

~~~bash
python3 scripts/test_bootstrap.py
python3 scripts/bootstrap.py --finish S8 --out-dir progress/runs/20261213_103253_S8_offline
python3 scripts/check_m3_footprints.py progress/runs/20261213_103253_S8_offline/m3_footprints.json
git -C "$WORKTREE" apply --cached --check "$HUB/code_overlay/tracked_changes.patch"
~~~

[交接测试](handoff_tests.log) 17 项，契约 6/6，[C++17](test_report.json) 8/8 套，[策略回放](strategy_summary.csv) 20 帧 100 次决策，[T8](t8_checks.log) 12 项全部通过。OpenCV 117342 格差异为 0。方向组退路额外筛除 1 个（静态可逆场景 0），最慢 476.145 ms，不能据此证明在线实时性。已核对 29 个镜像文件。

第一次全量运行在生成报告前被中断，已在本机保留其部分输出。此回执仅使用从头重跑的完整结果。

未启动仿真器、驱动或实车，未发布运动指令。
