# S11 回归完整性 · 离线验收

默认要求八套已交付 C++17 测试，显式指定套件标为 partial。联检与导出同时核对完整范围、各项退出码、源码和 HT 头文件摘要，阻止缺项、重复项或沿用修改前的通过报告。

八次逐一缺少应测源码时均在编译前以 2 退出。仅余三套时默认运行退出 2，显式运行 ht_core_test 通过且 full_passed=false。交接检查另覆盖重复套件、修改过的头文件、编译和运行异常。

修复前将 tests 目录缩减为 ht_core_test、xytheta_m3_diagnostics_test 和 xytheta_m3_graph_test，保留 include。用 `python3 scripts/run_offline_cpp_tests.py --tare-dir "$REDUCED" --out-dir build/repairs/S11-before` 复现旧脚本错误退出 0。 [失败记录](before.log)保留，修复后同一用例纳入全量回归。

## 复核

协作仓运行以下命令，退出码均为 0。CXX 在本机由 ccache 4.5.1 封装 g++ 11.4，按原参数编译和链接，所有测试每轮重新运行。在其他机器上可直接使用 g++。WORKTREE 为专用开发树，HUB 为协作仓。

~~~bash
python3 scripts/test_bootstrap.py
python3 scripts/bootstrap.py --finish S11 --out-dir progress/runs/20261213_104305_S11_offline
python3 scripts/check_m3_footprints.py progress/runs/20261213_104305_S11_offline/m3_footprints.json
git -C "$WORKTREE" apply --cached --check "$HUB/code_overlay/tracked_changes.patch"
~~~

[交接测试](handoff_tests.log) 20 项，契约 6/6，[C++17](test_report.json) 8/8 套，[策略回放](strategy_summary.csv) 20 帧 100 次决策，[T8](t8_checks.log) 15 项全部通过。OpenCV 117342 格差异为 0。方向组退路额外筛除 1 个（静态可逆场景 0），最慢 576.533 ms，不能据此证明在线实时性。已核对 30 个镜像文件。

沿用 T6 的 Humble 依赖、隔离本机域与已有构建目录。[联编及不发布运动指令的夹具](ros_checks.log)退出码均为 0。

~~~bash
cd "$WORKTREE"
cmake --build build/tare_planner --target tare_planner_node xytheta_tare_ros_test -j1
ctest --test-dir build/tare_planner -R "^xytheta_tare_ros_test$" --output-on-failure --no-tests=error
~~~

参见[专项实测](suite_scope.log)。最后一轮方向组的 `turn/low_ne` 单帧 576.533 ms 超出在线参考值。`reverse/opposite_yaw` 额外筛除 1 个候选，静态可逆场景为 0。新策略默认关闭。

未启动仿真器、驱动或实车，未发布运动指令。
