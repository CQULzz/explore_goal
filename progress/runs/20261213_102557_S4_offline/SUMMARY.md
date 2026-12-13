# S4 实际姿态复核 · 离线验收

记录已通过的连续采样点，依照当前 XY 和实际车头加密复核接入段、剩余前缀和退路。心跳不能令前缀越过首次签发终点。抵达后撤销旧许可。

复现朝北姿态接回东向路径跨越被拒绝的东北方向。新增横向偏移接入碰撞、两次在途裁剪以及回跳检查。原有退路断开、故障记忆和 ROS 签发时间戳断言仍通过。

修复前用新增断言运行 `python3 scripts/run_offline_cpp_tests.py --tare-dir "$WORKTREE/src/tare_planner" --suite xytheta_integration_test --out-dir build/repairs/S4-before`，退出码 1。[失败记录](before.log)保留，修复后同一用例纳入全量回归。

## 复核

协作仓运行以下命令，退出码均为 0。CXX 在本机由 ccache 4.5.1 封装 g++ 11.4，按原参数编译和链接，所有测试每轮重新运行。在其他机器上可直接使用 g++。WORKTREE 为专用开发树，HUB 为协作仓。

~~~bash
python3 scripts/test_bootstrap.py
python3 scripts/bootstrap.py --finish S4 --out-dir progress/runs/20261213_102557_S4_offline
python3 scripts/check_m3_footprints.py progress/runs/20261213_102557_S4_offline/m3_footprints.json
git -C "$WORKTREE" apply --cached --check "$HUB/code_overlay/tracked_changes.patch"
~~~

[交接测试](handoff_tests.log) 17 项，契约 6/6，[C++17](test_report.json) 8/8 套，[策略回放](strategy_summary.csv) 20 帧 100 次决策，[T8](t8_checks.log) 12 项全部通过。OpenCV 117342 格差异为 0。方向组退路额外筛除 1 个（静态可逆场景 0），最慢 676.153 ms，不能据此证明在线实时性。已核对 29 个镜像文件。

沿用 T6 的 Humble 依赖、隔离本机域与已有构建目录。[联编及不发布运动指令的夹具](ros_checks.log)退出码均为 0。

~~~bash
cd "$WORKTREE"
cmake --build build/tare_planner --target tare_planner_node xytheta_tare_ros_test -j1
ctest --test-dir build/tare_planner -R "^xytheta_tare_ros_test$" --output-on-failure --no-tests=error
~~~

未启动仿真器、驱动或实车，未发布运动指令。
