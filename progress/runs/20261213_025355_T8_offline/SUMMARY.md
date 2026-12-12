# T8 离线验收回执

2026-12-13，Linux x86_64，GCC 11.4 和 ROS 2 Humble。协作仓从 `095c79b` 接手。源代码在独立分支 `codex/xytheta-exploration` 的固定基线 `b97d0fad5d15c0c7c37cec0499312f74afe6dd1d` 上开发。只提交协作仓的增量、脚本、文档与轻量回执。

[总交付报告](../../DELIVERY_REPORT.md) · [实验复核指南](../../../research/T8_SIMULATION.md) · [配置和排程](t8_plan.json)

## 验收结果

| 输入与检查 | 实际结果 | 证据 |
|---|---|---|
| 6 个上游 TARE 参考函数 | 6/6 匹配。原契约、基础测试和原运动门禁保持不变 | [契约](tare_contract.json) · [文件核对](delivery_audit.json) |
| 8 套纯 C++17 测试 | 编译、运行均退出 0，独立编译零警告。基线 15,241，M3a 8,301，M3b 96，M4a 64，M4b 93，M5 63，集成 54，离线回归 20 帧 × 5 组 | [命令和源文件哈希](test_report.json) · [程序输出](stdout.log) |
| 集成狭道，1.6 m 侧方点和 3.9 m 遮挡后点 | 三种执行组均要求验证退路。只做往返得 0，面积代理 224，方向新增点 100。阻断后均拒绝。仅去程代理、消融与非法输入禁止执行 | [集成源码及断言](../../../code_overlay/src/tare_planner/tests/xytheta_integration_test.cpp) |
| 九类构造输入及旧停车地图 | 100/100 符合预期。与 Windows T7 及本轮 Linux `--verify` 比对，CSV 除 `decision_ms` 外全部列相同。静态可逆筛除 0 个，朝向不兼容筛除 1 个 | [逐帧输入输出](offline_regression_results.json) · [逐项对照](decisions.csv) · [统计](strategy_summary.csv) · [分析与图](analysis.md) |
| 四组配置及弯道、坡面验证 | 12 项进程内测试通过。生成 3 个弯道、4 种倾角地形，验证 XML、网格索引和入口几何。测试初始化拒止、命令参数、配对与失败记录。拦截子进程及 shell 调用，未启动外部仿真、ROS 或硬件进程 | [专项测试](t8_checks.log) · [测试代码](../../../code_overlay/tools/xytheta_experiments/test_experiment.py) |
| 交接和覆盖保护 | 16 项通过，包含缺任意套件或缺 T8 回执拒绝导出。核验 28 个增量文件及 8 个测试源文件哈希。用临时索引应用补丁，10 个已跟踪文件还原后与完整副本逐字节匹配 | [交接测试](handoff_tests.log) · [导出审查](delivery_audit.json) |
| ROS 2 Humble 增量联编 | 退出 0。保留编译器 33 条警告，涉及类型比较、成员顺序、缩进、弃用声明和未用变量，另有本地依赖前缀提示。未运行 ROS 测试节点 | [构建摘录](ros_build_excerpt.log) · [T6 依赖与历史测试](../20261213_003336_T6_offline/SUMMARY.md) |

**限制**。方向组 20 帧有 1 帧超过 350 ms，最慢 489.822 ms。历史快照用全零通道推定占据并假设平地，无法还原实际候选收益。此次 80 轮闭环、32 对独立同坡试验全是计划，动力学轨迹测试用 `SYNTHETIC_CONSTRUCTED` 人工构造。未采集覆盖率、受困率、实际倒车或返航成功率，未验证仿真依赖和真实渲染。未启动仿真器、实车、传感器、驱动或运动发布器。

## 命令与失败记录

协作仓根目录执行，`WORKTREE` 取初始化打印值，`HUB` 为本仓绝对路径。除下述失败回合外均退出 0。开发前核验 21 个文件、补入 T7 回归程序，识别 T8。收尾使用 `--finish` 新建本目录，更新进度后 `--prepare-only` 验证 28 个文件、复制 0 个、下一任务为 none。

```bash
git pull --rebase origin main
python3 scripts/bootstrap.py
python3 scripts/run_offline_cpp_tests.py --tare-dir "$WORKTREE/src/tare_planner" --suite xytheta_integration_test --out-dir build/t8test
python3 scripts/bootstrap.py --verify
python3 scripts/test_bootstrap.py -v
python3 scripts/bootstrap.py --finish T8
git -C "$WORKTREE" apply --cached --check "$HUB/code_overlay/tracked_changes.patch"
python3 scripts/bootstrap.py --prepare-only
```

在工作树根目录使用 T6 已解包的本地依赖和只读 OR-Tools 9.8。仅运行构建。专项脚本的输入分数来自[已核对权重的离线表](../../../research/slope_scores.csv)。

```bash
source /opt/ros/humble/setup.bash
dep="$PWD/build_deps/prefix/opt/ros/humble"
export AMENT_PREFIX_PATH="$dep:$AMENT_PREFIX_PATH" CMAKE_PREFIX_PATH="$dep:$CMAKE_PREFIX_PATH"
export LD_LIBRARY_PATH="$dep/lib:$LD_LIBRARY_PATH" ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=176
export CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS="-j1"
colcon build --base-paths src/tare_planner --packages-select tare_planner \
  --cmake-args -DBUILD_TESTING=ON -DTARE_ORTOOLS_ROOT="$ORTOOLS_ROOT" -DCMAKE_CXX_FLAGS="-O1 -g0"
python3 tools/xytheta_experiments/test_experiment.py "$HUB/research/slope_scores.csv" build/t8_final
```

- 把上述专项输出目录依次设为 `build/t8_first`、`build/t8_second`、`build/t8_third`、`build/t8_final`，分别退出 0、1、0、0。第一次通过 10 项。第二次添加朝向环绕用例时误将原有非法角反例放到以 −π 为初始角的输入中。+π 与 −π 等价，该反例未抛错，[保留失败输出](slope_test_first_failure.log)。将反例恢复在 0 与 π 不匹配的输入中，单独检查 ±π 等价、碰撞与横移后 11 项通过。再补录包参数与异常清理检查，最终 12 项通过。
- 用 Python 标准库核对 `MANIFEST.json` 的尺寸和 SHA-256，复制基线 Git 索引到临时目录，用独立 `GIT_INDEX_FILE` 执行 `git apply --cached` 并比较 `git show :<path>` 的字节哈希。主工作树索引未暂存。按行比对本次、开发验证及 [T7 原记录](../20261212_172832_T7_offline/decisions.csv)的决策列，结果见[核对记录](delivery_audit.json)。
- 暂存审查首次用普通 `git ls-files` 比较链接，因 Git 对非 ASCII 路径加引号，错误报告 README 的两张已有中文图缺失，检查退出 1。用 `git ls-files -z` 读取原始文件名后，138 个相对链接全部可定位，28 个暂存增量哈希均匹配。另检查 38 个变更文件均为文本，JSON、SVG 与 Python 语法检查通过。
