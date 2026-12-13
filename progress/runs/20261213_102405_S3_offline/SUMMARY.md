# S3 原地补观测 · 离线验收

全向观测环采样跳过已在到达容差内的位置。需要实际轨迹时，M5 排除单点和重复位姿，允许有真实偏航变化的动作。

前方 2.2 m 缺测连续三帧均可选出并复核非零位移视点。独立测试覆盖仅单点、重复位姿和原地转向。

修复前用新增断言运行 `python3 scripts/run_offline_cpp_tests.py --tare-dir "$WORKTREE/src/tare_planner" --suite xytheta_integration_test --out-dir build/repairs/S3-before`，退出码 1。[失败记录](before.log)保留，修复后同一用例纳入全量回归。

## 复核

协作仓运行以下命令，退出码均为 0。CXX 在本机由 ccache 4.5.1 封装 g++ 11.4，按原参数编译和链接，所有测试每轮重新运行。在其他机器上可直接使用 g++。WORKTREE 为专用开发树，HUB 为协作仓。

~~~bash
python3 scripts/test_bootstrap.py
python3 scripts/bootstrap.py --finish S3 --out-dir progress/runs/20261213_102405_S3_offline
python3 scripts/check_m3_footprints.py progress/runs/20261213_102405_S3_offline/m3_footprints.json
git -C "$WORKTREE" apply --cached --check "$HUB/code_overlay/tracked_changes.patch"
~~~

[交接测试](handoff_tests.log) 17 项，契约 6/6，[C++17](test_report.json) 8/8 套，[策略回放](strategy_summary.csv) 20 帧 100 次决策，[T8](t8_checks.log) 12 项全部通过。OpenCV 117342 格差异为 0。方向组退路额外筛除 1 个（静态可逆场景 0），最慢 559.562 ms，不能据此证明在线实时性。已核对 29 个镜像文件。

未启动仿真器、驱动或实车，未发布运动指令。
