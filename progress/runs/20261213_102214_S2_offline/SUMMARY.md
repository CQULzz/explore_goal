# S2 实测退路锚点 · 离线验收

桥接在关闭补洞时也发布 ht_measured_valid，ROS 解码仅将实测且无插值和质量拒绝的有限地面用于锚点，沿用整车膨胀核。旧桥缺少来源证据时禁用锚点升级。离线原始地面可按相同范围逐格核查。

复现邻域支撑掩盖中心缺测，覆盖边缘缺测、非有限高程、启动先验、插值、质量拒绝、旧输入与完整实测。

修复前用新增断言运行 `python3 scripts/run_offline_cpp_tests.py --tare-dir "$WORKTREE/src/tare_planner" --suite xytheta_integration_test --out-dir build/repairs/S2-before`，退出码 1。[失败记录](before.log)保留，修复后同一用例纳入全量回归。

## 复核

协作仓运行以下命令，退出码均为 0。CXX 在本机由 ccache 4.5.1 封装 g++ 11.4，按原参数编译和链接，所有测试每轮重新运行。在其他机器上可直接使用 g++。WORKTREE 为专用开发树，HUB 为协作仓。

~~~bash
python3 scripts/test_bootstrap.py
python3 scripts/bootstrap.py --finish S2 --out-dir progress/runs/20261213_102214_S2_offline
python3 scripts/check_m3_footprints.py progress/runs/20261213_102214_S2_offline/m3_footprints.json
git -C "$WORKTREE" apply --cached --check "$HUB/code_overlay/tracked_changes.patch"
~~~

[交接测试](handoff_tests.log) 17 项，契约 6/6，[C++17](test_report.json) 8/8 套，[策略回放](strategy_summary.csv) 20 帧 100 次决策，[T8](t8_checks.log) 12 项全部通过。OpenCV 117342 格差异为 0。方向组退路额外筛除 1 个（静态可逆场景 0），最慢 475.112 ms，不能据此证明在线实时性。已核对 29 个镜像文件。

沿用 T6 的 Humble 依赖、隔离本机域与已有构建目录。[联编及不发布运动指令的夹具](ros_checks.log)退出码均为 0。

~~~bash
cd "$WORKTREE"
cmake --build build/tare_planner --target tare_planner_node xytheta_tare_ros_test -j1
ctest --test-dir build/tare_planner -R "^xytheta_tare_ros_test$" --output-on-failure --no-tests=error
~~~

另用 `python3 check_bridge.py "$WORKTREE"` 在回执目录核对四种配置的实际打包代码，4/4 通过。未运行 GPU 推理。
未启动仿真器、驱动或实车，未发布运动指令。
