# T6 离线验收回执

本次在 Linux x86_64、ROS 2 Humble、GCC 11.4 上，以协作仓 `269c989` 和主源码 `b97d0fad5d15c0c7c37cec0499312f74afe6dd1d` 为起点。源码与构建目录均在独立工作树 `codex/xytheta-exploration`。仅协作仓接收提交。实车分支、模型、标定、原始函数体、既有测试断言和 `motionSupport` 均未修改。

## 结果与可核对的证据

| 验收项 | 实际结果 | 证据 |
|---|---|---|
| 上游函数 | 6 个函数 SHA-256 均与契约一致 | [契约结果](tare_contract.json) |
| 独立 C++17 | 7 套全部通过，原有 15,241 / 8,301 / 96 / 64 / 93 / 63 项及新增 33 项均通过，独立编译零警告 | [命令、退出码与源码哈希](test_report.json) · [输出](stdout.log) |
| 默认关闭 | 未传新参数时，原生短路径规则照常生效。开启后仅探索阶段走新策略，返航阶段退出旁路 | [ROS 调用链](xytheta_tare_ros_test.log) |
| 真实工程调用 | ROS 测试使用真实 GridMap 解码、ViewPointManager、LocalCoveragePlanner 和 SensorCoveragePlanner3D。M5 选出补观测点，空全局路径下仍保留 1.6 m 目标，未延伸。重复路由与心跳保持路径时间戳 | [ROS 调用链](xytheta_tare_ros_test.log) |
| 下发前双复核 | 新障碍切断短段后心跳撤销路径。另测短段安全但远端退路被切断，拒绝原因为 `OLD_RETURN_INVALIDATED_NO_REPLACEMENT`。空池、执行失败记忆、几何否决、地图时间倒退和超时均拒绝放行 | [C++17 集成测试](../../../code_overlay/src/tare_planner/tests/xytheta_integration_test.cpp) · [ROS 测试](../../../code_overlay/src/tare_planner/tests/xytheta_tare_ros_test.cpp) |
| ROS 2 联编 | `colcon build` 成功，保留上游已有的有符号比较、未使用变量、成员初始化顺序等警告。所选 CTest 目标 9/9 通过，其中 GoogleTest 共 83 项通过、4 项跳过 | [CTest 输出](ctest.log) · [用例统计、依赖和构建摘要](ros_results.json) |

**输入与计数口径。** 新增的两套测试均为 `SYNTHETIC_CONSTRUCTED`。无 ROS 用例在 0.1 m 分辨率的狭道上提供两类独立索引，B 可见 2 个表面点和 2 个前沿点。去重并扣除直接重叠后 `G=4`、`N=100`，B 为 1.6 m，Q 为 3.9 m。图中去程可达 1 个、可往返 1 个，退路检查额外筛除 **0** 个。看清缺口后从 B 前往 Q，退路衔接到 B。基线 M3 朝向不兼容反例仍筛除 1 个。在 ROS 用例中分别向 B 和 Q 写入 100 个表面索引和 50 个前沿索引，实际选择 B，退路额外筛除 **0** 个。两组用例均未将假设边写入 M6。

**验证边界。** ROS 测试只发送本机离线地图输入，未初始化任务或调用运动发布器。测试检查 `PrepareWaypoint` 的布尔结果和待发布路径。生产代码将该结果直接传给 `publishPermission`，无候选时为 `false`。未发送运动指令，未测实际话题收发与跟踪闭环。跟踪器测试会发布 `/offline_test/cmd_vel`，本次只编译并在 CTest 排除。原有 `ht_ros_test` 读入了 `mixed_turn_stop.txt` 并通过。缺少 `HT_TUNNEL_FIXTURE`、`HT_STUCK_FIXTURE`、`HT_FINE_ESCAPE_FIXTURE`、`HT_BOUNDARY_FIXTURE` 对应历史输入，4 个可选用例按原断言跳过。未在 Windows 复跑，未启动仿真、硬件或实车。本次结果不能推断闭环覆盖率、实车返航率或实时性能。

## 复现步骤及执行记录

在协作仓根目录执行。下列命令最终退出码均为 0。首次初始化和联编失败详情见下文。

```bash
python3 scripts/bootstrap.py
python3 scripts/test_bootstrap.py
python3 scripts/run_offline_cpp_tests.py --tare-dir "$WORKTREE/src/tare_planner" --suite xytheta_integration_test --out-dir build/t6test
python3 scripts/bootstrap.py --verify
python3 scripts/bootstrap.py --finish T6
```

`WORKTREE` 取初始化输出的工作树路径。独立脚本负责契约和 C++17 测试，ROS 联编另行执行。仅复验已有工作树时使用 `--verify`，收尾才运行 `--finish T6`。

本机使用同基线、相同 Git 子树 `3ff63c9bd49ffbe17687fe50a0a0caf0a410e01a` 的现有 OR-Tools 9.8 安装作为只读依赖。可将 `ORTOOLS_ROOT` 指向相同版本的本机安装。其余缺少的 Humble 依赖使用 `apt-get download` 和 `dpkg-deb --extract` 解包到工作树内，不安装系统软件。下列命令在工作树根目录执行，只构建和离线测试 TARE 包。

```bash
git sparse-checkout add /tools/ht_cupy_bridge/cupy_to_ht.py \
  /docs/fixes/fixtures/mixed_turn_stop.txt \
  /docs/fixes/evidence/2026-10-20_successor_pruning/baseline_search.h \
  /docs/results/ht_latency_diagnosis_10min_2026-10-18/geometry_capture/collision_points.csv
mkdir -p build_deps/debs
(
  cd build_deps/debs
  apt-get -o Acquire::Retries=1 download ros-humble-{filters,grid-map-core,grid-map-cv,grid-map-msgs,nav2-msgs,grid-map-ros,pcl-ros}
  for pkg in *.deb; do dpkg-deb --extract "$pkg" ../prefix; done
)
source /opt/ros/humble/setup.bash
dep="$PWD/build_deps/prefix/opt/ros/humble"
export AMENT_PREFIX_PATH="$dep:$AMENT_PREFIX_PATH" CMAKE_PREFIX_PATH="$dep:$CMAKE_PREFIX_PATH"
export LD_LIBRARY_PATH="$dep/lib:$LD_LIBRARY_PATH" ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=176
export CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS="-j1"
colcon build --base-paths src/tare_planner --packages-select tare_planner \
  --cmake-args -DBUILD_TESTING=ON -DTARE_ORTOOLS_ROOT="$ORTOOLS_ROOT" -DCMAKE_CXX_FLAGS="-O1 -g0"
source install/local_setup.bash
export HT_CONFIGURATION_FIXTURE="$PWD/docs/fixes/fixtures/mixed_turn_stop.txt"
ctest --test-dir build/tare_planner --output-on-failure -E '^xytheta_follower_test$'
```

## 失败与修复

- Git 2.34.1 首次初始化时，稀疏检出继承了私有裸仓的 `core.bare=true`。`read-tree` 和重试的 `sparse-checkout set` 分别失败，初始化两次均退出 1。现仅对空的受管工作树预先启用按工作树配置，并将该工作树设为非裸。重新初始化成功，新增临时裸仓回归通过，交接测试共 15 项通过。
- 首次 `colcon build` 退出 2，`geometry_pose_test.cpp` 缺少稀疏检出范围外的 `baseline_search.h`。按固定提交补取头文件与历史碰撞点 CSV 后联编成功。稀疏树未检出模型权重，联编通过只说明本次包和测试可构建。
- 初次独立集成测试 28 项通过，但 GCC 提示构造地图的坐标可能未初始化。显式初始化后消除警告，补入延迟地图、心跳偏离、B 到达后升级锚点等检查，最终为 33 项。
- 额外的补丁重放检查首次从空索引执行 `git read-tree HEAD`，触发稀疏范围外的对象下载，已中止。随后复制经 `git diff --cached --exit-code HEAD` 确认为基线的稀疏索引，在临时索引中执行 `git apply --cached`，8 个修改文件均重建成功，逐文件 SHA-256 与清单一致。重新执行 `python3 scripts/bootstrap.py --prepare-only` 退出 0，20 个文件均已匹配，复制 0 个，下一项为 T7。
