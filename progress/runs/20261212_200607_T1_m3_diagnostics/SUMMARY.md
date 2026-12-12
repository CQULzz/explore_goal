# T1 离线验收

2026-12-12 在 Windows x64 的 `codex/xytheta-exploration` 独立工作树运行。源码基线为 `b97d0fad5d15c0c7c37cec0499312f74afe6dd1d`，环境为 Python 3.12.14、Zig 0.13.0、C++17。新增输入均为 `SYNTHETIC_CONSTRUCTED`。

| 验收项 | 实测 | 退出码 |
|---|---|---|
| 原版 ht_core_test | 15,241 项通过，Git blob 与基线一致 | 0 |
| xytheta_m3_diagnostics_test | 8,301 项通过，含下列随机及边界检查 | 0 |
| OpenCV 4.12.0 独立复算 | 54 个掩码共 117,342 格，差异 0 | 0 |
| 原版 TARE 契约检查 | 6 个上游函数体全部匹配 | 0 |

固定种子 20261212 的 4,096 组运动覆盖正负地图旋转与朝向偏移、通道置换、倒车、双向点分数、跨扇区转向、启动先验和回退策略。逐次比较 `diagnoseMotionSupport.raw_support` 与 `evaluateMotionSupport`，差异 0。确定性用例覆盖物理缺测、越窗、启动先验、模型上下文失效、物理障碍、方向低分和地图故障。构造的 3×4 缺测块精确提取 12 格，已知阻断会否决混合轨迹的补观测资格。

足迹输入为 41×53 栅格，分辨率 0.04、0.1、0.25 m，半径 0.6 m，概率阈值 0.5。两种语义各检查一层缺测和八层阻断。[逐格输入输出](m3_footprints.json) 中的字符串按行展开，layer 为 -1 时表示缺测。运行时的[编译参数、源码哈希和退出码](test_report.json)、[标准输出](stdout.log)、[OpenCV 对照](opencv.json)和[契约结果](tare_contract.json)均已保留。临时路径已匿名化。

## 复现

在协作仓根目录运行以下命令，输出到新的目录。首次同步前先检查开发工作树是否有需要保留的草稿。

```bash
python scripts/sync_overlay.py --to-worktree ../work/xytheta-exploration
python ../work/xytheta-exploration/scripts/check_tare_waypoint_contract.py
python scripts/run_offline_cpp_tests.py --no-bootstrap --tare-dir ../work/xytheta-exploration/src/tare_planner --suite ht_core_test --suite xytheta_m3_diagnostics_test --out-dir build/t1
python scripts/check_m3_footprints.py build/t1/m3_footprints.json
```

本轮 `--out-dir` 实际为 `progress/runs/20261212_200607_T1_m3_diagnostics`。本机稀疏检出缺少契约参考目录，从本地已有副本补齐 `docs/fixes/evidence/2026-10-20_tare_waypoint/` 下的 7 份文本，逐一核对 Git blob 与基线相同。OpenCV 交叉检查另需 NumPy 和 opencv-python-headless，C++ 测试本身无此依赖。没有运行 ROS 2 联编、仿真或实车。
