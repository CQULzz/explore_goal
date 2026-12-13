# S9 TARE 全局与局部衔接 · 离线验收

保留 TARE 全局和局部两层，不加 M7。局部 A、B 优先。局部耗尽时，按现有视点图、边界视点及全局路径提出窗口内的零收益导航目标，经 M3 独立验证往返及执行前复核。地图异常、超时或退路失败时停发。HOME 和原生组保留原入口，仍有 EXPLORING 区域不能判完。

通过双房间、长廊、山沟退回、窗口外委托、封路、短补观点优先、零收益、无连通路径及返航分流检查。ROS 夹具用 12 m 远端目标复现并修复了误报局部完成，验证 1.6 m 补观点优先和新障碍撤销。

修复前联编新增 ROS 用例，运行下方 CTest 退出 8。 [失败记录](before.log)保留，修复后同一用例纳入全量回归。

## 复核

协作仓运行以下命令，退出码均为 0。CXX 在本机由 ccache 4.5.1 封装 g++ 11.4，按原参数编译和链接，所有测试每轮重新运行。在其他机器上可直接使用 g++。WORKTREE 为专用开发树，HUB 为协作仓。

~~~bash
python3 scripts/test_bootstrap.py
python3 scripts/bootstrap.py --finish S9 --out-dir progress/runs/20261213_103748_S9_offline
python3 scripts/check_m3_footprints.py progress/runs/20261213_103748_S9_offline/m3_footprints.json
git -C "$WORKTREE" apply --cached --check "$HUB/code_overlay/tracked_changes.patch"
~~~

[交接测试](handoff_tests.log) 17 项，契约 6/6，[C++17](test_report.json) 8/8 套，[策略回放](strategy_summary.csv) 20 帧 100 次决策，[T8](t8_checks.log) 12 项全部通过。OpenCV 117342 格差异为 0。方向组退路额外筛除 1 个（静态可逆场景 0），最慢 697.635 ms，不能据此证明在线实时性。已核对 29 个镜像文件。

沿用 T6 的 Humble 依赖、隔离本机域与已有构建目录。[联编及不发布运动指令的夹具](ros_checks.log)退出码均为 0。

~~~bash
cd "$WORKTREE"
cmake --build build/tare_planner --target tare_planner_node xytheta_tare_ros_test -j1
ctest --test-dir build/tare_planner -R "^xytheta_tare_ros_test$" --output-on-failure --no-tests=error
~~~

导航只在本轮使用当前候选和路线，最多尝试四个最近的窗口外委托视点，每条路线最多提出两个窗口内位置，没有引入跨轮评分或独立中继层。未验证长期覆盖率、闭环返航和在线实时性。

未启动仿真器、驱动或实车，未发布运动指令。
