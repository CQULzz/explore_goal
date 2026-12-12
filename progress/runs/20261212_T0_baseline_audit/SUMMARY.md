# T0 运行与核查记录｜基线审计、独立工作树与初始 M3 头文件预置

- **运行编号**：`20261212_T0_baseline_audit`
- **日期**：`2026-12-12`
- **执行环境**：Windows PowerShell 5.1 + Python 3.13（`uv` 本地缓存科学计算环境，含 `numpy` / `scipy` / `matplotlib`）
- **基线仓库状态**：
  - 主仓 `8dNav`（`https://github.com/CQULzz/HT_Explo.git`），分支 `real/scout-helios32`，HEAD `b97d0fad5d15c0c7c37cec0499312f74afe6dd1d`，工作树干净未修改；
  - 新建独立开发工作树 `work/xytheta-exploration`，分支 `codex/xytheta-exploration`（自 `b97d0fa` 检出，复用原仓 `sparse-checkout`）。

## 一、执行的基线检查与结果

1. **上游 TARE 函数体契约校验（退出码 `0`）**
   - 说明：直接运行原仓 `scripts/check_tare_waypoint_contract.py` 在本机部分克隆环境下退出码为 `1`（原因：本机启用了 `partialclonefilter=blob:none` 与 `.git/info/sparse-checkout`，未检出 `/docs/` 目录，且 `*.cpp.txt` 参考文本未下载到本地对象库）。
   - 无侵入核验：通过 `git --no-lazy-fetch show HEAD:docs/fixes/evidence/2026-10-20_tare_waypoint/upstream_functions.json` 提取本地已缓存的官方基准 SHA-256 清单，对 `work/xytheta-exploration/src/tare_planner/src/*/tare_original.cpp` 中全部 6 个上游函数体逐一计算 SHA-256，**6/6 全部精确匹配**（详细哈希回执保存在同目录 [`upstream_tare_contract.json`](upstream_tare_contract.json)）。
   - 同时确认 `SolveTareCoverageProblem` 保留 `parameters_.kLocalPathOptimizationItrMax` 且未混入 `ht_last_cost_` 或 `SolveHTTSP`。

2. **八方向权重与坡面方向分数离线复算（退出码 `0`）**
   - 命令：`python research/check_headings.py <worktree_path>`
   - 结果：校验 `tools/ht_cupy_bridge/student_best_epoch_weights.pth` 的 SHA-256（`0a79b865d012aa633fbb9913fc4031908dfe188ec9e161ef5a3fbb34a3f8c4d4`）一致，纯 NumPy 复算 `-35° ~ +35°` 坡度八方向输出正常（与 `research/slope_scores.csv` 一致）。

3. **既有纯 Python 模块单测基线扫描**
   - 在 Windows 无 ROS 2（无 `rclpy` / `cupy` / POSIX `resource`）条件下：
     - 纯标准库/NumPy 测试模块 `test_history_resources.py`（1 项）、`test_ht_reasons.py`（2 项）、`test_latest_input.py`（3 项）全部通过；
     - 24 个依赖 `rclpy` / `cupy` / `torch` / `pytest` 的模块及 1 个依赖 Linux `resource` 模块的测试（`test_runtime_probe.py`）因 Windows 宿主环境缺失跳过，已如实记录，不修改原测试掩盖环境差异。

## 二、本轮已产出的代码与文档

1. 完整梳理 `tare_planner` 调用链并识别出 6 项工程盲区，整理成 `T1`～`T8` 模块化任务书（`tasks/TASK_BREAKDOWN.md`）。
2. 在开发工作树及 `code_overlay/src/tare_planner/include/ht_cost/` 中预置了阶段 1（M3）两个纯 C++17 核心头文件初稿（**当前状态：已编写初稿，待 T1/T2 编译与单元测试验证**）：
   - `ht_motion_diagnostics.h`：脱离 OpenCV/ROS 的圆盘足迹膨胀、与 `HtCostMap::motionSupport` 对齐的运动支持核、只读轨迹缺测栅格提取与 6 类非实测原因分类；
   - `xytheta_sparse_graph.h`：支持终点兼容朝向校验的 `planXYThetaToPose`、两阶段只读缺测探测、退路模式分类（原路倒车/转向返回/绕行回路）、短段执行+退路复核、地图更新增量重检与局部/全局返航双报告。
