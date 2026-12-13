# S1 地图时序 · 离线验收

在解码提交与规划复核两处保留最大源时间，延迟、重复到达和版本回退不能覆盖较新的否决。停车不重置时间。真正的时钟重置须重新初始化任务和地图消费者。

构造通路、障碍、迟到旧通路及更新通路，确认停发后旧规划不能恢复，更新的实测帧可以重新选点。独立测试场景在重新开始时间线时重建规划器，既有断言保留。ROS 夹具同时验证旧帧不替换缓存。

修复前用新增断言运行 `python3 scripts/run_offline_cpp_tests.py --tare-dir "$WORKTREE/src/tare_planner" --suite xytheta_integration_test --out-dir build/repairs/before`，退出码 1。[失败记录](before.log)保留，修复后同一用例纳入全量回归。

## 复核

协作仓运行以下命令，退出码均为 0。CXX 在本机由 ccache 4.5.1 封装 g++ 11.4，按原参数编译和链接，所有测试每轮重新运行。在其他机器上可直接使用 g++。WORKTREE 为专用开发树，HUB 为协作仓。

~~~bash
python3 scripts/test_bootstrap.py
python3 scripts/bootstrap.py --finish S1 --out-dir progress/runs/20261213_101653_S1_offline
python3 scripts/check_m3_footprints.py progress/runs/20261213_101653_S1_offline/m3_footprints.json
git -C "$WORKTREE" apply --cached --check "$HUB/code_overlay/tracked_changes.patch"
~~~

[交接测试](handoff_tests.log) 17 项，契约 6/6，[C++17](test_report.json) 8/8 套，[策略回放](strategy_summary.csv) 20 帧 100 次决策，[T8](t8_checks.log) 12 项全部通过。OpenCV 117342 格差异为 0。方向组退路额外筛除 1 个（静态可逆场景 0），最慢 511.772 ms，不能据此证明在线实时性。已核对 28 个镜像文件。

沿用 T6 的 Humble 依赖、隔离本机域与已有构建目录。[联编及不发布运动指令的夹具](ros_checks.log)退出码均为 0。

~~~bash
cd "$WORKTREE"
cmake --build build/tare_planner --target tare_planner_node xytheta_tare_ros_test -j1
ctest --test-dir build/tare_planner -R "^xytheta_tare_ros_test$" --output-on-failure --no-tests=error
~~~

未启动仿真器、驱动或实车，未发布运动指令。
